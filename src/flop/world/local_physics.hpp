#pragma once

#include <map>
#include <optional>
#include <span>
#include <vector>

#include "flop/physics/local_physics_world.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/universe.hpp"

namespace flop::world {

// retain only rigid geometry during warp, without any Box2D bodies or joints
struct Universe::WarpPhysics {
  CraftId anchor_id;
  std::map<CraftId, std::vector<physics::PartColliders>> colliders;
};

// coordinates the shared solver and each craft's handoff between physics and rails
struct Universe::LocalPhysics {
  struct SolvedLocalMotion {
    orbit::OrbitState center_of_mass;
    double angular_momentum_kg_m2_per_s;
  };

  struct Outcome {
    double rails_start_inertia{};
    bool physics_event{};
    std::optional<SolvedLocalMotion> motion;

    void coast_if_needed(craft::Craft &craft, double dt_sec) const;
  };

  struct Step {
    std::optional<ComovingFrame::PreparedStep> frame_step;
    physics::AssemblySteps inputs;
    std::map<CraftId, Outcome> outcomes;

    [[nodiscard]] const Outcome *outcome(CraftId id) const;
  };

  struct Member {
    std::vector<physics::PartColliders> colliders;
    physics::WeldSettings weld;
    LocalPhysicsPolicy policy;
    bool authoritative;
    std::optional<double> quiet_since_ut{};
    bool automatic{};
  };

  CraftId anchor_id;
  int substeps;
  ComovingFrame frame;
  physics::LocalPhysicsWorld world;
  std::map<CraftId, Member> members;
  std::map<CraftId, Member> waiting;

  LocalPhysics(
      CraftId anchor,
      int count,
      const orbit::OriginHierarchy &origins,
      const orbit::OrbitState &state,
      const RecenterThresholds &thresholds
  );

  void add(
      craft::Craft &craft,
      const orbit::OrbitState &center,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      LocalPhysicsPolicy policy
  );

  [[nodiscard]] std::optional<BlockedTick> prepare(
      Universe &universe, Step &step, double next_ut_sec
  );
  void solve(Universe &universe, Step &step, double dt_sec);
  void finish(Universe &universe, Step &step, double next_ut_sec);

private:
  void commit(CraftId id, craft::Craft &registered, const Outcome &outcome, double next_ut_sec);
};

} // namespace flop::world
