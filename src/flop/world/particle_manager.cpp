#include "flop/world/particle_manager.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/world/universe.hpp"

namespace flop::world {
namespace {
const craft::plugin::EnginePlugin *emitter_engine(
    const craft::Part &part, const craft::PluginId &id
) {
  for (const auto &plugin : part.installed_plugins()) {
    const auto *engine = dynamic_cast<const craft::plugin::EnginePlugin *>(plugin.get());
    if (engine && engine->drives_particle(id)) return engine;
  }
  return nullptr;
}
} // namespace

void ParticleManager::clear() {
  particles_.clear();
  frame_.reset();
  emitters_.clear();
}

void ParticleManager::step(
    const world::Universe &universe,
    const world::ComovingFrame &frame,
    const world::ComovingFrameStep &step
) {
  if (motion_ == ParticleMotion::nozzle) {
    this->step(universe, step.dt_sec);
    return;
  }
  auto correction = step.ballistic_correction;
  if (step.rebase) {
    const auto rebase = step.rebase->transform_motion({});
    correction.position += rebase.position;
    correction.velocity += rebase.velocity;
  }
  particles_.advance(step.dt_sec, correction);
  frame_ = frame.snapshot();
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto sample = universe.sample_live_craft(id);
    if (!sample) continue;
    const orbit::OrbitState center{sample->ut_sec, sample->state, sample->output_frame_id};
    const auto states = craft.sample_parts(center, *frame_);
    std::size_t i = 0;
    for (const auto &part : craft.parts()) {
      const auto part_state = states[i++];
      for (const auto &plugin : part.installed_plugins()) {
        const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get());
        if (!particle || !particle->enabled() || !(particle->emission_strength() > 0.0)) continue;
        const auto *engine = emitter_engine(part, plugin->id());
        if (!engine) continue;
        const world::PluginTarget target{id, part.part_id(), plugin->id()};
        auto entry = std::ranges::find(emitters_, target, &Entry::target);
        if (entry == emitters_.end()) {
          emitters_.push_back({target, {}});
          entry = std::prev(emitters_.end());
          entry->emitter.config = particle->emitter_config();
        }
        const auto &config = particle->config();
        const auto nozzle = engine->nozzle_pose();
        const auto local =
            nozzle.position_meters + config.line_position_meters.rotate(nozzle.angle_rad);
        const auto arm = local.rotate(part_state.pose.angle_rad);
        entry->emitter.position_meters = part_state.pose.position_meters + arm;
        entry->emitter.velocity_m_per_s =
            part_state.velocity_m_per_s +
            arm.perpendicular() * part_state.angular_velocity_rad_per_s;
        entry->emitter.angle_rad =
            part_state.pose.angle_rad + nozzle.angle_rad + config.line_angle_rad;
        entry->emitter.strength = particle->emission_strength();
        particles_.emit(
            entry->emitter, step.dt_sec, static_cast<std::size_t>(entry - emitters_.begin())
        );
      }
    }
  }
}

void ParticleManager::step(const world::Universe &universe, double dt_sec) {
  if (motion_ != ParticleMotion::nozzle || !(dt_sec > 0.0) || !std::isfinite(dt_sec)) return;
  particles_.advance_with(dt_sec);
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto sample = universe.sample_live_craft(id);
    if (!sample) continue;
    const orbit::OrbitState center{sample->ut_sec, sample->state, sample->output_frame_id};
    const auto mass = craft.mass_properties();
    const auto spin =
        mass.moment_of_inertia_kg_m2 > 0
            ? craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
            : 0;
    const world::CoordFrameSnapshot craft_frame{center, craft.newtonian().angle_rad(), spin};
    for (const auto &part : craft.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get());
        if (!particle) continue;
        const auto *engine = emitter_engine(part, plugin->id());
        if (!engine) continue;
        const world::PluginTarget target{id, part.part_id(), plugin->id()};
        auto entry = std::ranges::find(emitters_, target, &Entry::target);
        if (entry == emitters_.end()) {
          if (!particle->enabled() || !(particle->emission_strength() > 0.0)) continue;
          emitters_.push_back({target, {}});
          entry = std::prev(emitters_.end());
          entry->emitter.config = particle->emitter_config();
        }
        const auto &config = particle->config();
        const world::FixedFrame part_mount{
            {part.position_meters - mass.center_of_mass_meters, part.angle_rad}
        };
        const world::FixedFrame nozzle_mount{engine->nozzle_pose()};
        const world::FixedFrame emitter_mount{{config.line_position_meters, config.line_angle_rad}};
        entry->frame =
            emitter_mount.snapshot(nozzle_mount.snapshot(part_mount.snapshot(craft_frame)));
        entry->emitter.strength = particle->enabled() ? particle->emission_strength() : 0.0;
        particles_.emit(
            entry->emitter, dt_sec, static_cast<std::size_t>(entry - emitters_.begin())
        );
      }
    }
  }
}

} // namespace flop::world
