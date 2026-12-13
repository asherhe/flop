#pragma once

#include <optional>
#include <unordered_map>
#include <vector>

#include "flop/world/comoving_frame.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/particles.hpp"
#include "flop/world/plugin_target.hpp"

namespace flop::world {

// coordinates transient particles after committed world ticks
enum class ParticleMotion { nozzle, comoving };

class Universe;

class ParticleManager {
public:
  explicit ParticleManager(ParticleMotion motion = ParticleMotion::nozzle) : motion_(motion) {}
  void step(
      const world::Universe &universe,
      const world::ComovingFrame &frame,
      const world::ComovingFrameStep &step
  );
  void step(const world::Universe &universe, double dt_sec);
  void clear();
  // An independently owned, craft-anchored frame for future trail systems.
  // Returns an empty handle for an unavailable craft.
  [[nodiscard]] CoordFrameHandle comoving_frame(const Universe &universe, CraftId craft);
  struct Batch {
    const ParticleSystem *particles;
    CoordFrameSnapshot frame;
  };
  [[nodiscard]] std::vector<Batch> batches() const;
  [[nodiscard]] std::size_t particle_count() const noexcept;

private:
  struct Entry {
    world::PluginTarget target;
    ParticleEmitter emitter;
  };
  struct SystemEmitter {
    PluginTarget target;
    ParticleEmitter emitter;
    bool seen{};
  };
  struct SystemGroup {
    CoordFrameHandle frame;
    craft::plugin::ParticleBehaviourKind behaviour;
    std::vector<SystemEmitter> emitters;
    ParticleSystem particles;
  };
  std::unordered_map<CraftId, std::shared_ptr<ComovingFrame>> comoving_frames_;
  std::vector<SystemGroup> groups_;
  ParticleMotion motion_;
  ParticleSystem particles_;
  std::optional<world::CoordFrameSnapshot> frame_;
  std::vector<Entry> emitters_;
};

} // namespace flop::world
