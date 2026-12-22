#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/world/control_session.hpp"

namespace flop::view {
enum class ViewMode : std::uint8_t;
namespace camera {
struct State;
}
struct Viewport;
} // namespace flop::view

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

  [[nodiscard]] std::vector<std::string> collision_announcements(
      const world::Universe &universe,
      view::ViewMode mode,
      const view::camera::State &camera,
      view::Viewport viewport
  ) const;
};

// one clock and one set of plans for all input sources and all views
struct Game {
  GameScene scene;
  TickScheduler scheduler;
  ManeuverPlanner maneuvers;
  bool paused{};

  // Offer whole nominal steps and observe the committed endpoint of each advancing step.
  [[nodiscard]] GameUpdate advance(
      double real_elapsed,
      bool toggle_pause,
      std::optional<std::chrono::steady_clock::duration> accelerated_budget = {}
  );
  void replace_scene(GameScene replacement);
  void own_control(world::ControlSessionId id);

private:
  struct OwnedControl {
    world::ControlSessionId id;
    bool guiding{};
  };
  std::vector<OwnedControl> owned_controls_;
  void forward_guidance();
};
} // namespace flop::app
