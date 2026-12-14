#pragma once

#include <chrono>
#include <span>
#include <vector>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/world/pilot_sample.hpp"

namespace flop::app {

struct GameUpdate {
  TickSchedule schedule;
  std::vector<world::CommandRouter::Result> commands;
  int completed_ticks{};
  bool budget_limited{};
  std::optional<world::BlockedTick> blocked;
};

// one clock and one set of plans for all input sources and all views
struct Game {
  GameScene scene;
  TickScheduler scheduler;
  ManeuverPlanner maneuvers;
  bool physics_blocked{};

  // One addressed sample per pilot, including while paused. Throttle deltas
  // are measured per fixed real-time step, independent of simulation warp.
  [[nodiscard]] GameUpdate advance(
      double real_elapsed,
      SchedulerActions actions,
      std::span<const world::PilotSample> samples,
      std::optional<std::chrono::steady_clock::duration> accelerated_budget = {}
  );

private:
  std::vector<world::CraftId> piloted_craft_;
};
} // namespace flop::app
