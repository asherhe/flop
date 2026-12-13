#pragma once

#include <limits>

#include "flop/app/tick_scheduler.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {
inline constexpr double POWERED_WARP_CEILING = 20.0;
inline constexpr double LOCAL_PHYSICS_WARP_CEILING = 100.0;
[[nodiscard]] inline double warp_ceiling(const world::Universe &universe) noexcept {
  if (universe.local_physics_world()) return LOCAL_PHYSICS_WARP_CEILING;
  return universe.any_craft_powered() ? POWERED_WARP_CEILING
                                      : std::numeric_limits<double>::infinity();
}
[[nodiscard]] inline bool pilot_locked_at_warp(
    const world::Universe &universe, double warp
) noexcept {
  return !universe.local_physics_world() && warp > POWERED_WARP_CEILING;
}

struct SimulationBatch {
  int tick_count;
  double tick_sec;
};

// Warp rungs supported by local physics are integral multiples of the 1x tick.
[[nodiscard]] inline SimulationBatch simulation_batch(
    const world::Universe &universe, double warp
) noexcept {
  constexpr double tick_sec = TickScheduler::REAL_TIME_STEP_SEC;
  if (universe.local_physics_world()) return {static_cast<int>(warp), tick_sec};
  return {1, tick_sec * warp};
}
} // namespace flop::app
