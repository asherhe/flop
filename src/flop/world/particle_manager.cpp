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
  groups_.clear();
  comoving_frames_.clear();
}

CoordFrameHandle ParticleManager::comoving_frame(const Universe &universe, CraftId craft) {
  if (const auto entry = comoving_frames_.find(craft); entry != comoving_frames_.end())
    return CoordFrameHandle{entry->second};
  const auto sample = universe.sample_live_craft(craft);
  if (!sample) return {};
  constexpr RecenterThresholds thresholds{1e4, 100};
  const orbit::OrbitState anchor{sample->ut_sec, sample->state, sample->output_frame_id};
  auto frame = std::make_shared<ComovingFrame>(anchor, thresholds);
  comoving_frames_.emplace(craft, frame);
  return CoordFrameHandle{frame};
}

std::size_t ParticleManager::particle_count() const noexcept {
  std::size_t count = 0;
  for (const auto &group : groups_)
    count += group.particles.particles().size();
  return count;
}

std::vector<ParticleManager::Batch> ParticleManager::batches() const {
  std::vector<Batch> result;
  for (const auto &group : groups_) {
    if (const auto frame = group.frame.lock())
      result.push_back({&group.particles, frame->snapshot()});
  }
  return result;
}

void ParticleManager::step(const world::Universe &universe, double dt_sec) {
  if (!(dt_sec > 0.0) || !std::isfinite(dt_sec)) return;
  std::erase_if(comoving_frames_, [&](auto &entry) {
    const auto sample = universe.sample_live_craft(entry.first);
    if (!sample) return true;
    const orbit::OrbitState anchor{sample->ut_sec, sample->state, sample->output_frame_id};
    // A failed propagation invalidates the frame instead of publishing stale data.
    return !entry.second->advance(universe.reference_frames(), anchor).has_value();
  });
  std::erase_if(groups_, [](const auto &group) { return !group.frame.lock(); });
  for (auto &group : groups_) {
    const auto frame = group.frame.lock();
    if (!frame) continue;
    const auto step = frame->last_step();
    group.particles.advance_with(dt_sec, step.get());
    for (auto &emitter : group.emitters)
      emitter.seen = false;
  }
  std::size_t live_count = particle_count();
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    for (const auto &part : craft.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get());
        if (!particle) continue;
        const auto *engine = emitter_engine(part, plugin->id());
        if (!engine) continue;
        const auto nozzle_handle = engine->nozzle_frame();
        const auto nozzle = nozzle_handle.lock();
        if (!nozzle) continue;
        const auto &config = particle->config();
        const bool trail =
            engine->particle_role(plugin->id()) == craft::plugin::ParticleEmitterRole::trail;
        const auto frame = trail ? comoving_frame(universe, id) : nozzle_handle;
        const auto motion_frame = frame.lock();
        if (!motion_frame) continue;
        auto group = std::ranges::find_if(groups_, [&](const auto &candidate) {
          return candidate.frame == frame && candidate.behaviour == config.behaviour;
        });
        if (group == groups_.end()) {
          if (!particle->enabled() || !(particle->emission_strength() > 0.0)) continue;
          groups_.push_back(
              {frame, config.behaviour, {}, ParticleSystem(static_cast<unsigned>(groups_.size()))}
          );
          group = std::prev(groups_.end());
        }
        const PluginTarget target{id, part.part_id(), plugin->id()};
        auto entry = std::ranges::find(group->emitters, target, &SystemEmitter::target);
        if (entry == group->emitters.end()) {
          group->emitters.push_back({target, {}});
          entry = std::prev(group->emitters.end());
          entry->emitter.config = particle->emitter_config();
        }
        entry->seen = true;
        const auto transform = CoordTransform::between(
            universe.reference_frames(), nozzle->snapshot(), motion_frame->snapshot()
        );
        const auto spawn = transform.transform_state(
            {{config.line_position_meters, config.line_angle_rad}, {}, 0}
        );
        entry->emitter.position_meters = spawn.pose.position_meters;
        entry->emitter.velocity_m_per_s = spawn.velocity_m_per_s;
        entry->emitter.angle_rad = spawn.pose.angle_rad;
        entry->emitter.strength = particle->enabled() ? particle->emission_strength() : 0.0;
        const auto before = group->particles.particles().size();
        const auto available = ParticleSystem::capacity - live_count;
        group->particles.emit(entry->emitter, dt_sec, before + available, spawn.pose.angle_rad);
        live_count += group->particles.particles().size() - before;
      }
    }
  }
  for (auto &group : groups_)
    std::erase_if(group.emitters, [](const auto &entry) { return !entry.seen; });
  std::erase_if(groups_, [](const auto &group) {
    return group.emitters.empty() && group.particles.particles().empty();
  });
}

} // namespace flop::world
