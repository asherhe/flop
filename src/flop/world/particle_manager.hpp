#pragma once

#include <vector>

#include "flop/world/comoving_frame.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/particles.hpp"
#include "flop/world/plugin_target.hpp"

namespace flop::world {

// coordinates transient particles after committed world ticks
class Universe;

class ParticleManager {
public:
  void step(world::Universe &universe, double dt_sec);
  void clear();
  struct Batch {
    const ParticleSystem *particles;
    CoordFrameSnapshot frame;
  };
  [[nodiscard]] std::vector<Batch> batches() const;
  [[nodiscard]] std::size_t particle_count() const noexcept;

private:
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
  std::vector<SystemGroup> groups_;
};

} // namespace flop::world
