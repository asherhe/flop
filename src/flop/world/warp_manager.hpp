#pragma once

#include "flop/world/local_physics.hpp"

namespace flop::world {

inline constexpr double CONTROLLABLE_WARP_LIMIT = 20.0;

class WarpManager {
public:
  [[nodiscard]] const WarpStatus &status() const noexcept { return status_; }
  void step(Universe &universe, StepRequest request, StepResult &result);
  void switch_rails_anchor(CraftId destination);

private:
  using Pair = std::pair<CraftId, CraftId>;
  enum class BoundaryKind { physics, incomplete, warning };

  struct Boundary {
    Pair pair;
    double ut_sec;
    BoundaryKind kind;
    double entry_ut_sec{};
  };

  struct PhysicsSetup {
    CraftId anchor;
    int substeps;
    RecenterThresholds recenter;
    std::map<CraftId, Universe::LocalPhysics::Member> members;
    std::map<CraftId, Universe::LocalPhysics::Member> waiting;
    std::size_t craft_count;
  };

  [[nodiscard]] bool requires_physics(Universe &universe, CraftId id, bool preview_held) const;
  void select(Universe &universe, std::size_t index, StepResult &result);
  void discard_held_input(Universe &universe) const;

  [[nodiscard]] std::vector<Boundary> boundaries(Universe &universe, double end_ut_sec);
  [[nodiscard]] bool can_admit(Universe &universe, Pair pair, double at_ut_sec) const;
  [[nodiscard]] bool uses_current_world(Universe &universe, Pair pair, double at_ut_sec) const;
  [[nodiscard]] bool boundary_stops(Universe &universe, const Boundary &boundary) const;
  [[nodiscard]] bool report_boundaries(
      Universe &universe, std::span<const Boundary> boundaries, StepResult &result
  );
  void admit(Universe &universe, Pair pair) const;

  WarpStatus status_;
  std::optional<PhysicsSetup> physics_setup_;
  std::map<Pair, double> warned_entries_;
  std::map<Pair, bool> reported_physics_;
};

} // namespace flop::world
