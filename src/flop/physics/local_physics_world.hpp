#pragma once

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "flop/world/coord_frame.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::craft {
class Craft;
struct PartLoad;
} // namespace flop::craft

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

// a coasting frame seeded from any reference sample in the orbital hierarchy
[[nodiscard]] world::CoordFrameSnapshot coasting_frame(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &reference
);

// a solver world in an explicitly chosen frame, currently with one bound craft
class LocalPhysicsWorld {
public:
  LocalPhysicsWorld(
      const craft::Craft &craft,
      const orbit::RefFrameManager &frames,
      const orbit::OrbitState &center_of_mass,
      const world::CoordFrameSnapshot &frame,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );
  ~LocalPhysicsWorld();

  LocalPhysicsWorld(const LocalPhysicsWorld &) = delete;
  LocalPhysicsWorld &operator=(const LocalPhysicsWorld &) = delete;

  [[nodiscard]] const world::CoordFrameSnapshot &snapshot() const noexcept { return frame_; }

  // solved states at the authored part origins, in the craft's installation order
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] double part_mass_kg(std::size_t part_index) const;
  [[nodiscard]] double part_inertia_kg_m2(std::size_t part_index) const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;

  // a one-shot disturbance in solver axes
  void apply_impulse_at_part_center(std::size_t part_index, Vec2d impulse_newton_sec);
  void step(double dt_sec, int substeps);

  // loads and loaded masses use the bound craft's part installation order
  void step(
      world::CraftId craft_id,
      std::span<const craft::PartLoad> loads,
      std::span<const double> part_masses_kg,
      double dt_sec,
      int substeps
  );

private:
  struct Solver;
  world::CoordFrameSnapshot frame_;
  world::CraftId craft_id_;
  std::unique_ptr<Solver> solver_;
};

} // namespace flop::physics
