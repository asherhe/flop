#pragma once

#include <chrono>
#include <span>
#include <vector>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/world/control_session.hpp"

namespace flop::app {

struct GameUpdate {
  std::vector<world::CommandRouter::Result> commands;
  std::vector<world::TickFact> facts;
  int due_steps{};
  int completed_steps{};
  double simulated_sec{};
  double discarded_real_time_sec{};
  bool budget_limited{};
  std::optional<world::BlockedTick> blocked;
};

// one clock and one set of plans for all input sources and all views
struct Game {
  GameScene scene;
  TickScheduler scheduler;
  ManeuverPlanner maneuvers;
  bool physics_blocked{};
  bool paused{};

  // Offer whole nominal steps and observe the committed endpoint of each advancing step.
  [[nodiscard]] GameUpdate advance(
      double real_elapsed,
      bool toggle_pause,
      std::span<const world::ControlSessionId> pilots,
      std::optional<std::chrono::steady_clock::duration> accelerated_budget = {}
  );
};
} // namespace flop::app
