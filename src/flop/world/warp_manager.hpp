#pragma once

#include "flop/world/local_physics.hpp"

namespace flop::world {

inline constexpr double CONTROLLABLE_WARP_LIMIT = 20.0;

class WarpManager {
public:
  [[nodiscard]] const WarpStatus &status() const noexcept { return status_; }
  void step(Universe &universe, StepRequest request, StepResult &result);

private:
  struct PhysicsSetup {
    CraftId anchor;
    int substeps;
    RecenterThresholds recenter;
    std::map<CraftId, Universe::LocalPhysics::Member> members;
    std::map<CraftId, Universe::LocalPhysics::Member> waiting;
  };

  [[nodiscard]] bool requires_physics(Universe &universe, CraftId id, bool preview_held) const;
  void select(Universe &universe, std::size_t index, StepResult &result);
  void discard_held_input(Universe &universe) const;

  WarpStatus status_;
  std::size_t pending_single_steps_{};
  std::optional<PhysicsSetup> physics_setup_;
};

} // namespace flop::world
