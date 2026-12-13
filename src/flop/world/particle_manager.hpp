#pragma once

#include <optional>
#include <vector>

#include "flop/world/comoving_frame.hpp"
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
  struct CoreEmitter {
    PluginTarget target;
    ParticleEmitter emitter;
    bool seen{};
  };
  struct CoreGroup {
    CoordFrameHandle frame;
    std::vector<CoreEmitter> emitters;
    ParticleSystem particles;
  };
  std::vector<CoreGroup> groups_;
  ParticleMotion motion_;
  ParticleSystem particles_;
  std::optional<world::CoordFrameSnapshot> frame_;
  std::vector<Entry> emitters_;
};

} // namespace flop::world
