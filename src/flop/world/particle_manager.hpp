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
  [[nodiscard]] std::size_t emitter_count() const noexcept { return emitters_.size(); }
  [[nodiscard]] std::optional<CoordFrameSnapshot> particle_frame(std::size_t emitter_index) const {
    return motion_ == ParticleMotion::comoving ? frame_
                                               : std::optional{emitters_.at(emitter_index).frame};
  }
  [[nodiscard]] const ParticleSystem &system() const { return particles_; }

private:
  struct Entry {
    world::PluginTarget target;
    ParticleEmitter emitter;
    world::CoordFrameSnapshot frame;
  };
  ParticleMotion motion_;
  ParticleSystem particles_;
  std::optional<world::CoordFrameSnapshot> frame_;
  std::vector<Entry> emitters_;
};

} // namespace flop::world
