#include "flop/craft/plugins/engine.hpp"

#include <algorithm>
#include <cmath>

#include "flop/craft/control.hpp"
#include "flop/craft/craft_context.hpp"
#include "flop/craft/newtonian.hpp"
#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/resource_registry.hpp"
#include "flop/craft/resources.hpp"
#include "flop/utils/noise.hpp"

namespace flop::craft::plugin {
namespace {

// standard gravity used to turn specific impulse (seconds) into exhaust
// velocity for the mass-flow rate, matching the value the engine model is tuned
// against
constexpr double standard_gravity_m_per_s2 = 9.8;

} // namespace

EnginePlugin::EnginePlugin(EngineConfig config, const ResourceRegistry &registry, bool enabled) :
    PartPlugin(enabled), config_(std::move(config)) {
  for (const auto &id : config_.particle_emitters)
    if (!id.empty()) particle_emitters_.emplace_back(id);
  propellants_.reserve(config_.propellant_ratio.size());
  for (const auto &[resource_id, ratio] : config_.propellant_ratio) {
    propellants_.push_back({resource_id, ratio});
    mixture_mass_kg_ += ratio * registry.at(resource_id).kg_per_unit;
  }
}

bool EnginePlugin::drives_particle(const PluginId &id) const noexcept {
  return std::ranges::find(particle_emitters_, id) != particle_emitters_.end();
}

std::optional<ParticleEmitterRole> EnginePlugin::particle_role(const PluginId &id) const noexcept {
  const auto &bindings = config_.particle_emitters;
  if (!bindings.empty() && bindings[0] == id.value()) return ParticleEmitterRole::core;
  if (bindings.size() > 1 && bindings[1] == id.value()) return ParticleEmitterRole::trail;
  return std::nullopt;
}

bool EnginePlugin::needs_nozzle_frame() const {
  // An initialized frame can still be held by particles or callers during coast.
  if (nozzle_frame_ || (enabled() && output_fraction_ > 0.0)) return true;
  if (!has_part()) return false;
  return std::ranges::any_of(particle_emitters_, [&](const auto &id) {
    const auto *emitter = dynamic_cast<const ParticlePlugin *>(part().find_plugin(id));
    return emitter && emitter->enabled() && emitter->emission_strength() > 0.0;
  });
}

void EnginePlugin::update_nozzle_frame(const world::CoordFrameSnapshot &part_frame) {
  const auto nozzle = world::FixedFrame{nozzle_pose()}.snapshot(part_frame);
  if (!nozzle_frame_) {
    nozzle_frame_ = std::make_shared<world::FixedCoordFrame>(nozzle);
  } else if (nozzle.origin.epoch > nozzle_frame_->snapshot().origin.epoch) {
    nozzle_frame_->commit(nozzle);
  }
  // an update at the already-committed epoch is a retry of the same
  // interval; the frame already holds that state
}

void EnginePlugin::clear_effect_strengths() noexcept {
  output_fraction_ = 0.0;
  if (!has_part()) return;
  if (auto *light = part().get_plugin<LightPlugin>()) light->set_strength(0.0);
  for (const auto id : particle_emitters_)
    if (auto *emitter = dynamic_cast<ParticlePlugin *>(part().find_plugin(id)))
      emitter->set_emission_strength(0.0);
}

void EnginePlugin::on_enabled() noexcept {
  clear_effect_strengths();
}
void EnginePlugin::on_disabled() noexcept {
  clear_effect_strengths();
}

bool EnginePlugin::has_usable_mixture() const noexcept {
  return config_.isp_sec > 0.0 && mixture_mass_kg_ > 0.0;
}

double EnginePlugin::available_propellant_fraction(
    const CraftContext &ctx, double mixture_scale
) const {
  double prop_factor = 1.0;
  for (const auto &propellant : propellants_) {
    const double required_units = mixture_scale * propellant.ratio;
    if (!(required_units > 0.0)) {
      continue;
    }
    const double available_units = ctx.resources().read(ctx, part_index(), propellant.resource_id);
    prop_factor = std::min(prop_factor, available_units / required_units);
  }
  return std::max(prop_factor, 0.0);
}

bool EnginePlugin::has_usable_propellant(const CraftContext &ctx) const {
  return has_usable_mixture() && available_propellant_fraction(ctx, 1.0) > 0.0;
}

ActuationCapability EnginePlugin::available_actuation(const CraftContext &ctx) const {
  return {
      .can_actuate_throttle = config_.thrust_newtons > 0.0 && config_.thrust_direction != Vec2d{} &&
                             has_usable_propellant(ctx)
  };
}

void EnginePlugin::shutdown_if_starved(const CraftContext &ctx) {
  if (enabled() && !has_usable_propellant(ctx)) set_enabled(false);
}

void EnginePlugin::tick(CraftContext &ctx, const StepState &step) {
  const double throttle = ctx.control().throttle();
  if (step.pilot_locked || !(throttle > 0.0)) return;

  if (!has_usable_mixture()) {
    set_enabled(false);
    return;
  }

  Part &part = ctx.mutable_parts()[part_index()];
  double thrust_newtons = config_.thrust_newtons * throttle;
  const double propellant_mass_kg =
      step.dt_sec * thrust_newtons / (config_.isp_sec * standard_gravity_m_per_s2);
  double mixture_scale = propellant_mass_kg / mixture_mass_kg_;

  // The most limiting propellant caps the whole burn.
  const double prop_factor = available_propellant_fraction(ctx, mixture_scale);
  thrust_newtons *= prop_factor;
  mixture_scale *= prop_factor;

  const double output =
      config_.thrust_newtons > 0.0 ? thrust_newtons / config_.thrust_newtons : 0.0;
  output_fraction_ = output;
  for (const auto id : particle_emitters_)
    if (auto *emitter = dynamic_cast<ParticlePlugin *>(part.find_plugin(id));
        emitter && emitter->enabled())
      emitter->set_emission_strength(output);

  if (auto *light = part.get_plugin<LightPlugin>(); light && light->enabled()) {
    auto seed = noise_seed(14695981039346656037ULL ^ ctx.runtime_id(), part.id);
    seed = detail::noise_mix(seed ^ static_cast<std::uint64_t>(part.id.size()));
    seed = noise_seed(seed, light->id().value());
    const double phase = std::ldexp(static_cast<double>(seed >> 11), -37);
    const double noise = perlin_noise(step.ut_sec * config_.flicker_speed + phase, seed);
    const double flicker =
        config_.flicker_min + (config_.flicker_max - config_.flicker_min) * noise;
    light->set_strength(output * flicker);
  }

  if (!(prop_factor > 0.0)) {
    // no propellant left to draw: shut the engine down
    set_enabled(false);
    return;
  }

  // record the consumption rate; settlement drains it for the duration that
  // actually commits
  prepared_mixture_scale_per_sec_ = step.dt_sec > 0.0 ? mixture_scale / step.dt_sec : 0.0;
  prepared_duration_sec_ = step.dt_sec;
  ctx.newtonian().apply_force_at_part(part_index(), {}, thrust_newtons * config_.thrust_direction);
}

void EnginePlugin::settle_prepared(CraftContext &ctx, double committed_dt_sec) {
  const double duration = std::clamp(committed_dt_sec, 0.0, prepared_duration_sec_);
  if (!(duration > 0.0)) return;
  prepared_duration_sec_ -= duration;
  const double mixture_scale = prepared_mixture_scale_per_sec_ * duration;
  for (const auto &propellant : propellants_) {
    const double units = mixture_scale * propellant.ratio;
    ctx.resources().drain(ctx, part_index(), propellant.resource_id, units, duration);
  }
}

} // namespace flop::craft::plugin
