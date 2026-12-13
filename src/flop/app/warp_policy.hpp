#pragma once

#include <algorithm>
#include <limits>
#include <optional>

#include "flop/app/tick_scheduler.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {
inline constexpr double CONTROLLABLE_WARP_LIMIT = 20.0;

[[nodiscard]] inline bool pilot_locked_at_warp(double warp) noexcept {
  return warp > CONTROLLABLE_WARP_LIMIT;
}

[[nodiscard]] inline double warp_ceiling(
    const world::Universe &universe, std::optional<world::PilotSample> pilot = std::nullopt
) {
  const auto *active = universe.find_craft(universe.controls().active_craft_id());
  const bool actuating = std::ranges::any_of(universe.crafts(), [&](const craft::Craft &craft) {
    auto command = craft.control();
    if (pilot && &craft == active) {
      command.set_throttle(pilot->throttle);
      command.set_steering(pilot->steering);
    }
    return craft.requires_controllable_warp(command);
  });
  return actuating ? CONTROLLABLE_WARP_LIMIT : std::numeric_limits<double>::infinity();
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
