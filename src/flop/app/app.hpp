#pragma once

#include <chrono>
#include <memory>
#include <optional>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/input/pilot_control.hpp"
#include "flop/platform/input_mapper.hpp"
#include "flop/platform/sdl_platform.hpp"
#include "flop/render/renderer.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/input_router.hpp"
#include "flop/view/view_state.hpp"
#include "flop/world/comoving_frame.hpp"

namespace flop::app {

// all state that outlives a single frame: the long-lived resources the loop
// operates on (scene/universe, platform, renderer) plus the per-phase loop
// state that persists across frames. Setup builds this once; the loop borrows
// it. Scaffolding used only to construct these (the asset resolver, the shader
// registry, argv) is not kept here: it lives and dies inside App::setup.
struct AppState {
  // long-lived resources, borrowed by the frame phases. platform and renderer
  // are non-movable and held behind pointers; the renderer claims the platform
  // window, so platform must outlive it (see teardown order in App::run).
  GameScene scene;
  std::optional<world::ComovingFrame> comoving_frame;
  std::unique_ptr<platform::SDLPlatform> platform;
  std::unique_ptr<render::Renderer> renderer;

  // loop-local state, each owned by exactly one frame phase
  platform::InputMapper input;
  view::InputRouter input_router;
  ManeuverPlanner maneuvers;
  view::ManeuverMap maneuver_map;
  TickScheduler scheduler;
  input::PilotControl pilot_control;
  view::ViewState views;
  view::Announcement announcement;
  bool physics_blocked{};
  bool tonemap_preview{};

  // wall-clock mark used to measure elapsed real time between frames
  std::chrono::steady_clock::time_point last_time{std::chrono::steady_clock::now()};
  int exit_code{0};
};

// owns all app lifecycle and logic
class App {
public:
  [[nodiscard]] int run(int argc, char **argv);

private:
  // build every long-lived resource and the loop state, in dependency order.
  // Returns the state on success. On failure (an argument error, a failed asset
  // load, or a failed subsystem init) returns nullopt and writes the process
  // exit code to exit_code, with a diagnostic already written to stderr.
  [[nodiscard]] static std::optional<AppState> setup(int argc, char **argv, int &exit_code);

  // run exactly one frame: gather input, apply commands, schedule ticks,
  // advance the simulation, and present. Returns false when the app should
  // quit (a quit request or a rendering failure); on a rendering failure it
  // also sets state.exit_code.
  [[nodiscard]] static bool loop_once(AppState &state);
};

} // namespace flop::app
