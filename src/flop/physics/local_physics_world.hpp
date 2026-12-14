#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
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

struct RigidProxy {
  const craft::Craft &craft;
  std::span<const PartColliders> colliders;
};

struct RigidContact {
  double time_sec;
  Vec2d point_from_first_meters;
  Vec2d normal;
};

// sweep the two rigid assemblies at their predicted attitudes in parallel axes
[[nodiscard]] std::optional<RigidContact> cast_rigid_craft(
    RigidProxy first,
    RigidProxy second,
    const orbit::StateVectors &relative,
    double coast_sec,
    double duration_sec
);

struct WeldSettings {
  float linear_frequency_hz;
  float angular_frequency_hz;
  float linear_damping_ratio;
  float angular_damping_ratio;
};

// validate the assembly and derive its rails inertias without creating solver bodies
[[nodiscard]] std::vector<double> collider_inertias_per_mass_m2(
    const craft::Craft &craft, std::span<const PartColliders> colliders, const WeldSettings &weld
);

struct WeldSeparation {
  double linear_meters;
  double angular_rad;
};

struct AssemblyMotion {
  orbit::StateVectors center_of_mass;
  double angular_momentum_kg_m2_per_s{};
};

// a coasting frame seeded from any reference sample in the orbital hierarchy
[[nodiscard]] world::CoordFrameSnapshot coasting_frame(
    const orbit::OriginHierarchy &origins, const orbit::OrbitState &reference
);

// one entry per assembly, with masses and accelerations in part installation order
struct AssemblyStep {
  std::span<const craft::PartLoad> loads;
  std::vector<double> part_masses_kg;
  std::vector<Vec2d> accelerations_m_per_s2;
};

using AssemblySteps = std::map<world::CraftId, AssemblyStep>;

// one solver and one frame for all participating craft
class LocalPhysicsWorld {
public:
  LocalPhysicsWorld(const orbit::OriginHierarchy &origins, const world::CoordFrameSnapshot &frame);
  ~LocalPhysicsWorld();

  LocalPhysicsWorld(const LocalPhysicsWorld &) = delete;
  LocalPhysicsWorld &operator=(const LocalPhysicsWorld &) = delete;

  [[nodiscard]] const world::CoordFrameSnapshot &snapshot() const noexcept { return frame_; }

  void add_craft(
      const craft::Craft &craft,
      const orbit::OrbitState &center_of_mass,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );
  void remove_craft(world::CraftId id);
  [[nodiscard]] bool contains(world::CraftId id) const noexcept;

  // solved states at the authored part origins, in the craft's installation order
  [[nodiscard]] world::CoordState part_state(world::CraftId id, std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states(world::CraftId id) const;
  [[nodiscard]] AssemblyMotion assembly_motion(world::CraftId id) const;
  [[nodiscard]] bool has_touching_contacts(world::CraftId id) const;
  [[nodiscard]] bool had_contact_impulse(world::CraftId id) const;
  [[nodiscard]] double part_mass_kg(world::CraftId id, std::size_t part_index) const;
  [[nodiscard]] double part_inertia_kg_m2(world::CraftId id, std::size_t part_index) const;
  [[nodiscard]] std::span<const double> part_inertia_per_mass_m2(world::CraftId id) const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations(world::CraftId id) const;

  // a one-shot disturbance in solver axes
  void apply_impulse_at_part_center(
      world::CraftId id, std::size_t part_index, Vec2d impulse_newton_sec
  );
  void step(double dt_sec, int substeps);

  void step(const AssemblySteps &inputs, double dt_sec, int substeps);

  // sample gravity before actuation or solver mutation
  [[nodiscard]] std::vector<Vec2d> effective_accelerations(
      world::CraftId id, const world::CoordFrameStep &motion, const world::GravityField &gravity
  ) const;
  void step_in_frame(
      const AssemblySteps &inputs, const world::CoordFrameSnapshot &end_before_rebase, int substeps
  );
  void finish_frame_step(const world::CoordFrameStep &step);

  // replace only this craft's shadow at the committed solver snapshot
  void reseed(
      const craft::Craft &craft,
      const orbit::OrbitState &center_of_mass,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );

private:
  void solve(const AssemblySteps &inputs, double dt_sec, int substeps);
  void advance_coasting_frame(double dt_sec);
  struct Solver;
  world::CoordFrameSnapshot frame_;
  std::unique_ptr<Solver> solver_;
  bool awaiting_frame_finish_{};
};

} // namespace flop::physics
