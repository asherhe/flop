#pragma once

#include <algorithm>
#include <limits>
#include <optional>
#include <span>

#include "flop/app/tick_scheduler.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {
inline constexpr double CONTROLLABLE_WARP_LIMIT = 20.0;

[[nodiscard]] inline bool pilot_locked_at_warp(double warp) noexcept {
  return warp > CONTROLLABLE_WARP_LIMIT;
}

[[nodiscard]] inline std::optional<world::CraftId> warp_blocker(
    const world::Universe &universe, std::span<const world::PilotSample> samples
) {
  for (const auto &craft : universe.crafts()) {
    auto command = craft.control();
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    for (const auto &sample : samples)
      if (id == sample.craft) sample.apply(command);
    if (craft.requires_controllable_warp(command)) return id;
  }
  return {};
}

[[nodiscard]] inline double warp_ceiling(const world::Universe &universe) {
  return warp_blocker(universe, {}) ? CONTROLLABLE_WARP_LIMIT
                                    : std::numeric_limits<double>::infinity();
}

struct SimulationBatch {
  int tick_count;
  double tick_sec;
};

[[nodiscard]] inline SimulationBatch simulation_batch(double warp) noexcept {
  constexpr double tick_sec = TickScheduler::REAL_TIME_STEP_SEC;
  if (pilot_locked_at_warp(warp)) return {1, tick_sec * warp};
  return {static_cast<int>(warp), tick_sec};
}
} // namespace flop::app
