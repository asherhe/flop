#include "flop/app/app.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>

#include <SDL3/SDL.h>

#include "flop/app/game_scene.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/app/warp_policy.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/craft/craft.hpp"
#include "flop/input/pilot_control.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/platform/input_mapper.hpp"
#include "flop/platform/sdl_platform.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/frame.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/world/control_manager.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {

namespace {

namespace fs = std::filesystem;

// pick assets folder root
// use an explicit --assets <path> cli flag, if given. otherwise, use the assets folder beside the
// executable. returns nullopt when --assets is present but not given a value
std::optional<config::AssetResolver> resolve_assets(int argc, char **argv) {
  std::optional<fs::path> explicit_root;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--assets") {
      if (i + 1 >= argc) {
        return std::nullopt;
      }
      explicit_root = fs::path(argv[++i]);
    }
  }
  fs::path base;
  if (const char *base_path = SDL_GetBasePath()) {
    base = fs::path(base_path);
  } else {
    base = fs::current_path();
  }
  return config::AssetResolver::from_startup(base, explicit_root);
}

} // namespace

std::optional<AppState> App::setup(int argc, char **argv, int &exit_code) {
  const auto resolver = resolve_assets(argc, argv);
  if (!resolver) {
    std::fprintf(stderr, "flop: --assets requires a path argument\n");
    exit_code = 2;
    return std::nullopt;
  }

  AppState state;
  try {
    state.scene = load_game_scene(*resolver);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: failed to load scene: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }
  world::Universe &universe = *state.scene.universe;
  world::ControlManager &univ_controls = universe.controls();

  // select active craft, using first defined craft
  if (!state.scene.craft.empty()) {
    univ_controls.submit(world::ControlManager::SelectCraft{state.scene.craft.front()});
    (void)univ_controls.apply_commands();
  }

  // shader registry is scaffolding: built here, moved into the renderer, then
  // gone. it never reaches the loop.
  std::optional<render::shader::ShaderRegistry> shader_registry;
  try {
    shader_registry.emplace(render::shader::embedded_manifest());
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: shader registry setup failed: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }

  try {
    state.platform = std::make_unique<platform::SDLPlatform>("flop", 1280, 720);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }

  try {
    state.renderer = std::make_unique<render::Renderer>(
        state.platform->window(), *resolver, std::move(*shader_registry)
    );
    state.renderer->prepare_scene(universe);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: renderer setup failed: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }

  state.views.flight.focus = state.scene.craft.empty()
                                 ? view::Focus{state.scene.body_visuals.front().name}
                                 : view::Focus{state.scene.craft.front()};

  return state;
}

bool App::loop_once(AppState &state) {
  world::Universe &universe = *state.scene.universe;
  world::ControlManager &univ_controls = universe.controls();

  const auto now = std::chrono::steady_clock::now();
  const double real_elapsed = std::chrono::duration<double>(now - state.last_time).count();
  state.last_time = now;

  // drain events into one frame of input
  state.input.set_active_craft(univ_controls.active_craft_id());
  state.input.begin_frame();
  SDL_Event event;
  while (state.platform->poll_event(event)) {
    state.input.handle_event(event);
  }
  const platform::FrameInput frame = state.input.build_frame(*state.platform);
  if (frame.quit) {
    return false;
  }

  // queue craft commands. absolute throttle requests apply before the pilot integrates.
  for (const auto &command : frame.commands) {
    univ_controls.submit(command);
  }
  (void)univ_controls.apply_commands();

  const FrameSchedule schedule =
      state.scheduler.advance(real_elapsed, frame.scheduler, warp_ceiling(universe));

  // read current throttle before integrating pilot input for each fixed step
  const craft::Craft *active = universe.find_craft(univ_controls.active_craft_id());

  // advance simulation; each step covers its simulation time at the current warp
  const double real_dt = TickScheduler::REAL_TIME_STEP_SEC;
  const double sim_dt = TickScheduler::REAL_TIME_STEP_SEC * schedule.warp;
  // focus changes also clear particles on paused and other no-tick frames
  state.particles.set_focus(state.views.flight.focus);
  for (int step = 0; step < schedule.fixed_step_count; ++step) {
    const double current_throttle = active != nullptr ? active->control().throttle() : 0.0;
    state.pilot_control.update(frame.pilot, current_throttle, real_dt);
    univ_controls.set_pilot_sample(state.pilot_control.sample());
    // apply held input immediately before each world step
    univ_controls.apply_pilot_sample();
    state.particles.begin_step(universe, state.views.flight.focus);
    universe.tick(sim_dt);
    state.particles.end_step(universe, state.views.flight.focus, sim_dt);
  }

  int logical_width = 0, logical_height = 0, pixel_width = 0, pixel_height = 0;
  state.platform->logical_size(logical_width, logical_height);
  state.platform->drawable_size(pixel_width, pixel_height);
  state.views.flight.update(frame.camera, logical_width, logical_height, pixel_width, pixel_height);
  auto draw_data = state.views.flight.build_frame({universe, state.scene.body_visuals, &state.particles});
  draw_data.post_process = state.post_process;
  try {
    state.renderer->present(draw_data);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: rendering failed: %s\n", error.what());
    state.exit_code = 1;
    return false;
  }

  return true;
}

int App::run(int argc, char **argv) {
  int exit_code = 0;
  auto state = setup(argc, argv, exit_code);
  if (!state) {
    return exit_code;
  }

  while (loop_once(*state)) {
  }

  // teardown, in reverse order from setup: renderer releases its claim on the
  // window before the platform destroys it
  state->renderer.reset();
  state->platform.reset();
  return state->exit_code;
}

} // namespace flop::app
