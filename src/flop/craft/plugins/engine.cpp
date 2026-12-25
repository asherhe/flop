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
#include "flop/math/utils.hpp"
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

void EnginePlugin::drive_nozzle_sprite() noexcept {
  if (!config_.gimbal || config_.gimbal->nozzle_sprite_id.empty() || !has_part()) return;
  auto *sprite = dynamic_cast<SpritePlugin *>(
      part().find_plugin(PluginId{config_.gimbal->nozzle_sprite_id})
  );
  if (!sprite) return;
  SpriteQuad quad = sprite->config().quad;
  quad.center_meters =
      quad.center_meters.rotate_around(config_.gimbal->pivot_meters, gimbal_angle_rad_);
  quad.angle_rad += gimbal_angle_rad_;
  sprite->set_quad(quad);
}

Vec2d EnginePlugin::thrust_direction_part() const noexcept {
  return thrust_direction_part(gimbal_angle_rad_);
}

Vec2d EnginePlugin::thrust_direction_part(double gimbal_angle_rad) const noexcept {
  // the nozzle's local +y is the exhaust direction; thrust pushes the opposite
  // way. fold in the animated gimbal so thrust, particles, and sprite agree.
  const double exhaust_angle = config_.nozzle_angle_rad + gimbal_angle_rad;
  return Vec2d{0.0, -1.0}.rotate(exhaust_angle);
}

// the light bound by flicker.light, or none when unbound. the authored
// binding is authoritative, never the first light on the part
LightPlugin *flicker_light(Part &part, const EngineConfig &config) {
  if (config.flicker_light_id.empty()) return nullptr;
  return dynamic_cast<LightPlugin *>(part.find_plugin(PluginId{config.flicker_light_id}));
}

GimbalMotion advance_gimbal_motion(
    const GimbalConfig &config, GimbalMotion motion, double target_rad, double dt_sec
) noexcept {
  if (!(dt_sec > 0.0)) return motion;
  const double max_rate = config.max_rate_rad_per_s;
  const double accel =
      config.max_rate_time_sec > 0.0 ? max_rate / config.max_rate_time_sec : 0.0;
  if (!(accel > 0.0) || !(max_rate > 0.0)) {
    // degenerate authoring: snap to the target
    return {target_rad, 0.0};
  }
  // acceleration-limited move toward the target with a zero-velocity endpoint.
  // choose the velocity that still allows stopping within the remaining error,
  // so the gimbal eases out and reverses correctly when the target changes.
  if (!std::isfinite(accel)) return {target_rad, 0.0};
  // substep so a large dt cannot overshoot the trapezoidal profile, with the
  // substep count bounded so arbitrarily small authored acceleration times
  // still guarantee numerical progress in bounded work
  constexpr double max_substeps = 1024.0;
  const double substeps =
      std::clamp(std::ceil(dt_sec / (0.25 * config.max_rate_time_sec)), 1.0, max_substeps);
  const double h = dt_sec / substeps;
  for (double step = 0.0; step < substeps; step += 1.0) {
    const double error = target_rad - motion.angle_rad;
    // speed from which we can just brake to rest over the remaining error
    const double brake_speed = std::sqrt(2.0 * accel * std::abs(error));
    const double desired = std::clamp(std::copysign(brake_speed, error), -max_rate, max_rate);
    // move the rate toward the desired value within the acceleration budget
    const double dv = std::clamp(desired - motion.rate_rad_per_s, -accel * h, accel * h);
    motion.rate_rad_per_s += dv;
    motion.angle_rad += motion.rate_rad_per_s * h;
    // settle onto the target once within a step of it to kill residual drift
    if ((target_rad - motion.angle_rad) * error <= 0.0) {
      motion = {target_rad, 0.0};
      break;
    }
  }
  motion.angle_rad =
      std::clamp(motion.angle_rad, -config.max_angle_rad, config.max_angle_rad);
  return motion;
}

void EnginePlugin::advance_gimbal(double dt_sec) noexcept {
  if (!config_.gimbal || !(dt_sec > 0.0)) return;
  const auto motion = advance_gimbal_motion(
      *config_.gimbal, {gimbal_angle_rad_, gimbal_rate_rad_per_s_}, gimbal_target_rad_, dt_sec
  );
  gimbal_angle_rad_ = motion.angle_rad;
  gimbal_rate_rad_per_s_ = motion.rate_rad_per_s;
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
  if (auto *light = flicker_light(part(), config_)) light->set_strength(0.0);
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
  const bool can_burn = config_.thrust_newtons > 0.0 && has_usable_propellant(ctx);
  // a burning gimbaling engine is a steering actuator. at zero throttle, dry,
  // or disabled it cannot provide torque, so steering capability expires the
  // way a detached actuator's would; reconcile polls this every tick
  const bool burning = can_burn && std::clamp(ctx.control().throttle(), 0.0, 1.0) > 0.0;
  return {
      .can_actuate_throttle = can_burn,
      .can_actuate_steering =
          burning && config_.gimbal && config_.gimbal->max_angle_rad > 0.0,
  };
}

ActuationCapacity EnginePlugin::actuation_capacity(const CraftContext &ctx) const {
  ActuationCapacity capacity;
  if (!(config_.thrust_newtons > 0.0) || !(config_.isp_sec > 0.0)) return capacity;
  if (!has_usable_propellant(ctx)) return capacity;
  // present-moment semantics: thrust scales with current throttle, like
  // steering torque
  const double throttle = std::clamp(ctx.control().throttle(), 0.0, 1.0);
  if (!(throttle > 0.0)) return capacity;
  const double part_angle_rad = has_part() ? part().angle_rad : 0.0;
  capacity.thrust_newtons =
      config_.thrust_newtons * throttle * thrust_direction_part().rotate(part_angle_rad);
  // gimbal steering authority exists only while burning, at full deflection.
  // offset thrust disturbance is not reported
  if (config_.gimbal) {
    capacity.steering_torque_newton_meters =
        std::abs(gimbal_torque_per_rad_newton_meters(ctx)) * config_.gimbal->max_angle_rad;
  }
  return capacity;
}


BurnEstimate EnginePlugin::burn_estimate(const CraftContext &ctx) const {
  BurnEstimate estimate;
  if (!(config_.thrust_newtons > 0.0) || !(config_.isp_sec > 0.0)) return estimate;
  if (!has_usable_propellant(ctx)) return estimate;
  // rated full-throttle performance, independent of current throttle, so a
  // maneuver can be estimated before ignition
  const double part_angle_rad = has_part() ? part().angle_rad : 0.0;
  estimate.thrust_newtons =
      config_.thrust_newtons * thrust_direction_part().rotate(part_angle_rad);
  estimate.mass_flow_kg_per_s =
      config_.thrust_newtons / (config_.isp_sec * standard_gravity_m_per_s2);
  return estimate;
}

double EnginePlugin::gimbal_torque_sensitivity_newton_meters_per_rad(
    const CraftContext &ctx
) const {
  if (!config_.gimbal || !has_part()) return 0.0;
  if (!(config_.thrust_newtons > 0.0)) return 0.0;
  // torque is r(theta) crossed with F(theta), and both factors rotate with
  // the gimbal: the application point swings about the pivot while the thrust
  // direction turns. sensitivity is r' x F + r x F' at full rated thrust.
  // the sign carries placement
  const double part_angle_rad = part().angle_rad;
  const Vec2d application_craft =
      part().position_meters + nozzle_pose().position_meters.rotate(part_angle_rad);
  const Vec2d offset_craft =
      application_craft - ctx.mass_properties().center_of_mass_meters;
  const Vec2d swing_part =
      nozzle_pose().position_meters - config_.gimbal->pivot_meters;
  const Vec2d offset_derivative_craft =
      Vec2d{-swing_part.y, swing_part.x}.rotate(part_angle_rad);
  const Vec2d thrust_craft =
      config_.thrust_newtons * thrust_direction_part().rotate(part_angle_rad);
  const Vec2d thrust_derivative_craft = Vec2d{-thrust_craft.y, thrust_craft.x};
  return offset_derivative_craft.cross(thrust_craft) +
         offset_craft.cross(thrust_derivative_craft);
}

double EnginePlugin::gimbal_torque_per_rad_newton_meters(const CraftContext &ctx) const {
  if (!(config_.isp_sec > 0.0)) return 0.0;
  if (!has_usable_propellant(ctx)) return 0.0;
  const double throttle = std::clamp(ctx.control().throttle(), 0.0, 1.0);
  if (!(throttle > 0.0)) return 0.0;
  return gimbal_torque_sensitivity_newton_meters_per_rad(ctx) * throttle;
}

void EnginePlugin::shutdown_if_starved(const CraftContext &ctx) {
  if (enabled() && !has_usable_propellant(ctx)) set_enabled(false);
}

void EnginePlugin::tick(CraftContext &ctx, const StepState &step) {
  prepared_load_index_.reset();
  prepared_thrust_newtons_ = 0.0;
  // the gimbal tracks the steering demand whenever the engine is live, even at
  // zero throttle, so the nozzle can be aimed before the burn commits
  if (config_.gimbal) {
    const double demand = std::clamp(ctx.control().steering(), -1.0, 1.0);
    // placement-aware allocation: sign the demand by the torque a positive
    // gimbal angle produces about the center of mass, so steering always
    // torques the craft in the demanded direction wherever the engine sits.
    // torque per unit angle is the cross product of the thrust application
    // offset from the center of mass with the thrust direction derivative.
    double sign = 1.0;
    if (gimbal_torque_sensitivity_newton_meters_per_rad(ctx) < 0.0) sign = -1.0;
    gimbal_target_rad_ = sign * demand * config_.gimbal->max_angle_rad;
    prepared_gimbal_duration_sec_ = step.pilot_locked ? 0.0 : step.dt_sec;
    drive_nozzle_sprite();
  }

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

  if (auto *light = flicker_light(part, config_); light && light->enabled()) {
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
  // thrust direction and application point follow the animated gimbal angle
  // this step commits to, previewed by advancing a copy of the integrator.
  // settlement advances the real angle to the same value, so thrust, sprite,
  // and particles all read one angle in one step
  double committed_angle_rad = gimbal_angle_rad_;
  if (config_.gimbal && prepared_gimbal_duration_sec_ > 0.0) {
    const double saved_angle_rad = gimbal_angle_rad_;
    const double saved_rate_rad_per_s = gimbal_rate_rad_per_s_;
    advance_gimbal(prepared_gimbal_duration_sec_);
    committed_angle_rad = gimbal_angle_rad_;
    gimbal_angle_rad_ = saved_angle_rad;
    gimbal_rate_rad_per_s_ = saved_rate_rad_per_s;
  }
  const auto pose = nozzle_pose(committed_angle_rad);
  prepared_thrust_newtons_ = thrust_newtons;
  prepared_load_index_ = ctx.newtonian().pending_part_loads().size();
  ctx.newtonian().apply_force_at_part(
      part_index(),
      pose.position_meters,
      thrust_newtons * thrust_direction_part(committed_angle_rad)
  );
}

void EnginePlugin::settle_prepared(CraftContext &ctx, double committed_dt_sec) {
  // advance the gimbal over exactly the committed duration, so a blocked or
  // retried interval neither skips nor double-counts its motion
  if (prepared_gimbal_duration_sec_ > 0.0) {
    const double gimbal_duration =
        std::clamp(committed_dt_sec, 0.0, prepared_gimbal_duration_sec_);
    if (gimbal_duration > 0.0) {
      prepared_gimbal_duration_sec_ -= gimbal_duration;
      advance_gimbal(gimbal_duration);
      drive_nozzle_sprite();
      // resample the prepared load to the angle this committed duration
      // settles at, so a shortened interval applies force at the same angle
      // the sprite and particles show. state advances and resources drain
      // only for committed duration, exactly once
      if (prepared_load_index_) {
        auto loads = ctx.newtonian().mutable_pending_part_loads();
        if (*prepared_load_index_ < loads.size()) {
          auto &load = loads[*prepared_load_index_];
          load.point_in_part_meters = nozzle_pose().position_meters;
          load.force_in_part_newtons =
              prepared_thrust_newtons_ * thrust_direction_part();
        }
      }
    }
  }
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
