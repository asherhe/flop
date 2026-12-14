#pragma once

#include <chrono>
#include <span>
#include <vector>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/input/pilot_controller.hpp"

namespace flop::app {

struct GameUpdate {
  TickSchedule schedule;
  std::vector<world::CommandRouter::Result> commands;
  int completed_ticks{};
  bool budget_limited{};
  std::optional<world::BlockedTick> blocked;
};

void advance_auto_steer(world::Universe &universe, double real_dt_sec);

// one clock and one set of plans for all input sources and all views
struct Game {
  GameScene scene;
  TickScheduler scheduler;
  ManeuverPlanner maneuvers;
  bool physics_blocked{};

  // Supply all current pilots each update, even while paused.
  [[nodiscard]] GameUpdate advance(
      double real_elapsed,
      SchedulerActions actions,
      std::span<const input::PilotController> pilots,
      std::optional<std::chrono::steady_clock::duration> accelerated_budget = {}
  );

private:
  std::vector<world::CraftId> piloted_craft_;
};
} // namespace flop::app
