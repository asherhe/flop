#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <utility>
#include <vector>

#include "flop/physics/part_colliders.hpp"
#include "flop/physics/weld_settings.hpp"
#include "flop/world/coord_frame.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/part_collision.hpp"
#include "flop/world/terrain_profile.hpp"

namespace flop::craft {
class Craft;
struct PartLoad;
} // namespace flop::craft

namespace flop::physics {

// Solver representability limit for individual body velocities in neighborhood
// axes. Box2D clips silently at this cap, so predicted post-impulse body
// velocities are checked against it before an impulse is applied.
inline constexpr double NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S = 2000.0;

void validate_assembly_setup(
    const craft::Craft &craft, std::span<const PartColliders> colliders, const WeldSettings &weld
);

struct WeldSeparation {
  double linear_meters;
  double angular_rad;
};

struct AssemblySnapshot {
  world::CraftId craft;
  world::CoordFrameSnapshot frame;
  std::vector<world::CoordState> parts;
  WeldSettings weld;
};

struct AssemblyMotion {
  orbit::StateVectors center_of_mass;
  // About the assembly COM, including the inertial contribution from frame spin.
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
using AerodynamicSample =
    std::function<craft::PartLoad(world::CraftId, std::size_t, const world::CoordState &, double)>;

using ContactPair = std::pair<world::CraftId, world::CraftId>;

struct TerrainContactKey {
  world::CraftId craft;
  std::uint64_t part_id;
  world::TerrainSegmentId segment;
  auto operator<=>(const TerrainContactKey &) const = default;
};

using TerrainContactPair = std::pair<world::CraftId, world::BodyId>;

struct TerrainContactEpisode {
  double last_contact_ut_sec{};
  double quiet_sec{};
  bool impact_observed{};
};

struct ContactTiming {
  std::set<ContactPair> pairs;
  double planned_duration{};
  double quiet_duration{};
  std::set<ContactPair> loaded_pairs;
  // terrain history is solver-local and never forms a craft encounter pair
  std::set<TerrainContactKey> terrain_contacts;
  std::map<TerrainContactPair, TerrainContactEpisode> terrain_episodes;
  std::map<ContactPair, double> craft_contact_quiet_sec;
};

struct NeighborhoodContactSample {
  double start_ut_sec{};
  double end_ut_sec{};
  std::vector<world::PartCollision> impulses;
  std::vector<ContactPair> nearby;
  std::vector<world::TerrainContact> terrain;
  std::set<world::CraftId> supported_craft;
};

struct TerrainSegment {
  world::TerrainSegmentId id;
  // endpoints expressed in the current neighborhood frame
  Vec2d first_meters;
  Vec2d second_meters;
};

// one solver and one frame for all participating craft
class PhysicsNeighborhood {
public:
  class Rollback {
  public:
    Rollback(Rollback &&) noexcept;
    ~Rollback();

  private:
    friend class PhysicsNeighborhood;
    struct State;
    explicit Rollback(std::unique_ptr<State> state);
    std::unique_ptr<State> state_;
  };
  PhysicsNeighborhood(
      const orbit::OriginHierarchy &origins,
      const world::CoordFrameSnapshot &frame,
      world::CollisionRepresentation representation = world::CollisionRepresentation::detailed,
      bool surface_frame = false
  );
  ~PhysicsNeighborhood();

  [[nodiscard]] static bool at_world_capacity() noexcept;

  PhysicsNeighborhood(const PhysicsNeighborhood &) = delete;
  PhysicsNeighborhood &operator=(const PhysicsNeighborhood &) = delete;

  [[nodiscard]] world::CollisionRepresentation representation() const noexcept;
  [[nodiscard]] const world::CoordFrameSnapshot &snapshot() const noexcept { return frame_; }

  void add_craft(
      const craft::Craft &craft,
      const orbit::OrbitState &center_of_mass,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );
  [[nodiscard]] AssemblySnapshot export_assembly(world::CraftId id) const;
  void import_assembly(
      const craft::Craft &craft,
      const AssemblySnapshot &assembly,
      const world::CoordTransform &into_this_frame,
      std::span<const PartColliders> geometry = {}
  );
  // build replacement assemblies in the resident world before removing the original
  class AssemblyReplacement {
  public:
    struct Impulse {
      world::CraftId craft;
      std::size_t part_index;
      Vec2d point_meters;
      Vec2d direction;
      double magnitude_kg_m_per_s;
    };

    AssemblyReplacement(PhysicsNeighborhood &neighborhood, world::CraftId original);
    ~AssemblyReplacement();
    void add(
        const craft::Craft &craft,
        const AssemblySnapshot &snapshot,
        std::span<const PartColliders> geometry
    );
    void apply_impulses(std::span<const Impulse> impulses);
    [[nodiscard]] AssemblyMotion motion(world::CraftId id) const;
    void commit(ContactTiming timing) noexcept;

  private:
    struct Pending;
    PhysicsNeighborhood &neighborhood_;
    world::CraftId original_;
    std::unique_ptr<Pending> pending_;
  };

  void remove_craft(world::CraftId id);
  // update canonical chunk coverage at a committed surface frame
  void prepare_terrain(
      world::BodyId body,
      world::TerrainProfile &profile,
      std::span<const world::TerrainInterval> install,
      std::span<const world::TerrainInterval> retain
  );
  [[nodiscard]] bool has_terrain() const noexcept;
  [[nodiscard]] std::optional<world::BodyId> terrain_body() const noexcept;
  [[nodiscard]] std::vector<TerrainSegment> terrain_segments() const;

  [[nodiscard]] const ContactTiming &contact_timing() const;
  void inherit_contact_timing(ContactTiming timing);
  [[nodiscard]] bool contains(world::CraftId id) const noexcept;

  // solved states at the authored part origins, in the craft's installation order
  [[nodiscard]] world::CoordState part_state(world::CraftId id, std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states(world::CraftId id) const;
  [[nodiscard]] AssemblyMotion assembly_motion(world::CraftId id) const;
  [[nodiscard]] Vec2d recenter_offset(double threshold_meters) const;
  [[nodiscard]] bool has_touching_contacts(world::CraftId id, bool include_terrain = true) const;
  [[nodiscard]] bool has_touching_contacts(world::CraftId a, world::CraftId b) const;
  [[nodiscard]] bool has_sustained_support(world::CraftId id) const;
  [[nodiscard]] bool had_contact_impulse(world::CraftId id, bool include_terrain = true) const;
  [[nodiscard]] std::vector<NeighborhoodContactSample> take_contact_samples();
  [[nodiscard]] int last_world_steps() const noexcept;
  [[nodiscard]] world::ContactRefinementStats contact_refinement_stats() const noexcept;
  [[nodiscard]] double part_mass_kg(world::CraftId id, std::size_t part_index) const;
  // Update committed resource mass while retaining part poses and their velocity field.
  bool synchronize_part_masses(world::CraftId id, std::span<const double> masses);
  [[nodiscard]] double part_inertia_kg_m2(world::CraftId id, std::size_t part_index) const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations(world::CraftId id) const;
  // Box2D reports the most recent substep's constraint force in solver axes.
  [[nodiscard]] std::vector<Vec2d> weld_constraint_forces(world::CraftId id) const;

  // a one-shot disturbance in solver axes
  void apply_impulse_at_part_center(
      world::CraftId id, std::size_t part_index, Vec2d impulse_newton_sec
  );

  void apply_impulse_at_point(
      world::CraftId id, std::size_t part_index, Vec2d point_meters, Vec2d impulse_newton_sec
  );

  // Whether a rigid velocity increment keeps every body of this assembly
  // within the neighborhood speed cap in solver axes.
  [[nodiscard]] bool rigid_increment_within_cap(
      world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
  ) const;
  class RigidIncrement {
  public:
    RigidIncrement(RigidIncrement &&) noexcept;
    ~RigidIncrement();

  private:
    friend class PhysicsNeighborhood;
    struct Targets;
    explicit RigidIncrement(std::unique_ptr<Targets> targets);
    std::unique_ptr<Targets> targets_;
  };

  [[nodiscard]] std::optional<RigidIncrement> prepare_rigid_increment(
      world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
  );
  void apply_rigid_increment(RigidIncrement increment) noexcept;

  // Distribute a rigid translational/angular velocity increment across all
  // part bodies, retaining internal motion. Rejects increments outside the
  // neighborhood velocity range before changing any body.
  void apply_rigid_increment(
      world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
  );
  void step(double dt_sec, int substeps);

  void step(const AssemblySteps &inputs, double dt_sec, int substeps);

  // sample gravity before actuation or solver mutation
  [[nodiscard]] std::vector<Vec2d> effective_accelerations(
      world::CraftId id, const world::CoordFrameStep &motion, const world::GravityField &gravity
  ) const;
  using FrameSample = std::function<std::optional<world::CoordFrameSnapshot>(double)>;
  [[nodiscard]] std::set<world::CraftId> step_in_frame(
      const AssemblySteps &inputs,
      const world::CoordFrameSnapshot &end_before_rebase,
      const FrameSample &sample,
      int substeps,
      bool stop_at_impulse,
      const AerodynamicSample &aerodynamics = {}
  );
  void finish_frame_step(const world::CoordFrameStep &step);
  [[nodiscard]] Rollback save_for_rollback() const;
  void restore(const Rollback &state);

  [[nodiscard]] std::set<world::CraftId> step_compound(
      const AssemblySteps &inputs,
      const world::CoordFrameStep &motion,
      const world::GravityField &gravity,
      const orbit::OriginHierarchy &origins,
      const FrameSample &sample,
      int substeps,
      bool stop_at_impulse = false,
      bool allow_analytic_coast = true,
      const AerodynamicSample &aerodynamics = {}
  );

  // States describe the center of mass and attitude at the certified endpoint.
  void synchronize_compound(
      const AssemblySteps &inputs,
      const world::CoordFrameSnapshot &end,
      const std::map<world::CraftId, world::CoordState> &states
  );

  // Align a drifting shadow in-place, retaining its bodies, shapes and joints.
  void align_shadow(const craft::Craft &craft, const orbit::OrbitState &center_of_mass);

  // replace only this craft's shadow at the committed solver snapshot
  void reseed(
      const craft::Craft &craft,
      const orbit::OrbitState &center_of_mass,
      std::span<const PartColliders> colliders,
      const WeldSettings &weld
  );

private:
  friend struct TerrainCcdBenchmarkAccess;
  void set_bullet_for_terrain_benchmark(world::CraftId id, bool bullet);

  void solve(
      const AssemblySteps &inputs,
      double dt_sec,
      int substeps,
      std::set<world::CraftId> *changed = nullptr,
      double *stopped_ut = nullptr,
      const AerodynamicSample &aerodynamics = {}
  );
  void advance_coasting_frame(double dt_sec);
  struct Solver;
  world::CoordFrameSnapshot frame_;
  std::unique_ptr<Solver> solver_;
  bool awaiting_frame_finish_{};
};

} // namespace flop::physics
