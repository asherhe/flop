#pragma once

#include <limits>

#include "flop/world/universe.hpp"

namespace flop::app {
inline constexpr double POWERED_WARP_CEILING = 20.0;
[[nodiscard]] inline double warp_ceiling(const world::Universe &universe) noexcept {
  // Keep the local solver on the fixed real-time step until runtime handoff is available.
  if (universe.local_physics_world()) return 1.0;
  return universe.any_craft_powered() ? POWERED_WARP_CEILING
                                      : std::numeric_limits<double>::infinity();
}
} // namespace flop::app
