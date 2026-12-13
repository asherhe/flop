#pragma once

#include <optional>
#include <vector>

#include "flop/view/frame.hpp"
#include "flop/view/particles.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/plugin_target.hpp"

namespace flop::view {

// bridges committed world ticks and transient presentation particles
enum class ParticleMotion { nozzle, comoving };

class ParticleScene {
public:
  explicit ParticleScene(ParticleMotion motion = ParticleMotion::nozzle) : motion_(motion) {}
  void step(
      const world::Universe &universe,
      const world::ComovingFrame &frame,
      const world::ComovingFrameStep &step
  );
  void step(const world::Universe &universe, double dt_sec);
  void clear();
  void append_draw_data(
      FrameDrawData &frame,
      const OrthographicProjection &projection,
      const orbit::RefFrameManager &frames,
      const orbit::OrbitState &focus,
      Vec2d camera_position
  ) const;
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

} // namespace flop::view
