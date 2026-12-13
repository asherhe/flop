#pragma once

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "flop/world/coord_frame.hpp"

namespace flop::craft {
class Craft;
}

namespace flop::physics {

// convex polygons expressed about an authored part origin
struct PartColliders {
  std::vector<std::vector<Vec2d>> polygons;
};

struct WeldSettings {
  float linear_frequency_hz;
  float angular_frequency_hz;
  float linear_damping_ratio;
  float angular_damping_ratio;
};

struct WeldSeparation {
  double linear_meters;
  double angular_rad;
};

// a solver world with a coasting root-relative origin seeded by a craft
class PhysicsSession {
public:
  PhysicsSession(
      const craft::Craft &craft,
      const orbit::RefFrameManager &frames,
      const orbit::OrbitState &center_of_mass,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );
  ~PhysicsSession();

  PhysicsSession(const PhysicsSession &) = delete;
  PhysicsSession &operator=(const PhysicsSession &) = delete;

  [[nodiscard]] const world::CoordFrameSnapshot &snapshot() const noexcept { return frame_; }

  // solved states at the authored part origins, in the craft's installation order
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] double part_mass_kg(std::size_t part_index) const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;

  // a one-shot disturbance in solver axes
  void apply_impulse_at_part_center(std::size_t part_index, Vec2d impulse_newton_sec);
  void step(float dt_sec, int substeps);

private:
  struct Solver;
  world::CoordFrameSnapshot frame_;
  std::unique_ptr<Solver> solver_;
};

} // namespace flop::physics
