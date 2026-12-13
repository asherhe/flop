#include "flop/app/app.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/app/game_scene.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/app/warp_policy.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/input/pilot_control.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/platform/input_mapper.hpp"
#include "flop/platform/sdl_platform.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/frame.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/world/control_manager.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {

namespace {

namespace fs = std::filesystem;

constexpr world::RecenterThresholds FRAME_RECENTER_THRESHOLDS{
    .position_meters = 1e4,
    .velocity_m_per_s = 100,
};

struct StartupOptions {
  config::AssetResolver assets;
  bool tonemap_preview;
  bool local_physics_preview;
};

std::optional<StartupOptions> startup_options(int argc, char **argv) {
  bool tonemap_preview = false;
  bool local_physics_preview = false;
  std::optional<fs::path> explicit_root;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--assets") {
      if (i + 1 >= argc) {
        return std::nullopt;
      }
      explicit_root = fs::path(argv[++i]);
    } else if (arg == "--tonemap-preview") {
      tonemap_preview = true;
    } else if (arg == "--local-physics-preview") {
      local_physics_preview = true;
    }
  }
  fs::path base;
  if (const char *base_path = SDL_GetBasePath()) {
    base = fs::path(base_path);
  } else {
    base = fs::current_path();
  }
  return StartupOptions{
      config::AssetResolver::from_startup(base, explicit_root),
      tonemap_preview,
      local_physics_preview
  };
}

void update_solar_exposure(AppState &state) {
  const auto &universe = *state.scene.universe;
  const auto ut = universe.ut_sec();
  auto &flight = state.views.flight;
  auto &map = state.views.map;
  flight.post_process.solar_exposure_stops =
      flight.solar_exposure.update(flight.camera.offset_to_sun(universe), ut);
  map.post_process.solar_exposure_stops =
      map.solar_exposure.update(map.camera.offset_to_sun(universe), ut);
}

void update_tonemap_title(const AppState &state) {
  const bool map = state.views.active == view::ViewMode::map;
  const auto &settings = map ? state.views.map.post_process : state.views.flight.post_process;
  const char *curve = "Hable";
  switch (settings.tone_mapper) {
  case view::ToneMapper::hable: break;
  case view::ToneMapper::reinhard: curve = "Reinhard"; break;
  case view::ToneMapper::aces_fitted: curve = "ACES fitted"; break;
  }
  char title[192];
  std::snprintf(
      title,
      sizeof(title),
      "flop | %s | %s | %s | %+.2f EV (total %+.2f) | T curve, G gray, [ ] EV, \\ reset",
      map ? "Map" : "Flight",
      curve,
      settings.match_middle_gray ? "Matched gray" : "Raw exposure",
      settings.exposure_stops,
      settings.effective_exposure_stops()
  );
  SDL_SetWindowTitle(state.platform->window(), title);
}

} // namespace

std::optional<AppState> App::setup(int argc, char **argv, int &exit_code) {
  const auto options = startup_options(argc, argv);
  if (!options) {
    std::fprintf(stderr, "flop: --assets requires a path argument\n");
    exit_code = 2;
    return std::nullopt;
  }

  AppState state;
  state.tonemap_preview = options->tonemap_preview;
  try {
    state.scene = load_game_scene(options->assets, options->local_physics_preview);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: failed to load scene: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }
  world::Universe &universe = *state.scene.universe;
  world::ControlManager &univ_controls = universe.controls();

  // select active craft, using first defined craft
  if (!state.scene.craft.empty()) {
    const auto id = state.scene.craft.front();
    univ_controls.submit(world::ControlManager::SelectCraft{id});
    universe.tick(0.0);
    const auto sample = universe.sample_live_craft(id).value();
    state.comoving_frame.emplace(
        orbit::OrbitState{sample.ut_sec, sample.state, sample.output_frame_id},
        FRAME_RECENTER_THRESHOLDS
    );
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
        state.platform->window(), options->assets, std::move(*shader_registry)
    );
    state.renderer->prepare_scene(universe);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: renderer setup failed: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }

  const auto frames = state.scene.universe->reference_frames().frames();
  const auto root = std::ranges::find_if(frames, [](const auto &frame) { return !frame.parent; });
  state.views.flight.camera = view::CameraState{
      state.scene.craft.empty() ? view::Focus{root->name} : view::Focus{state.scene.craft.front()}
  };
  view::Viewport drawable{};
  state.platform->drawable_size(drawable.width, drawable.height);
  state.views.map.camera = view::make_map_camera(universe, drawable);
  state.views.map.body_orbits = view::sample_body_orbits(universe.reference_frames());

  update_solar_exposure(state);
  if (state.tonemap_preview) update_tonemap_title(state);
  return state;
}

// --- frame phases ---------------------------------------------------------
// One frame is a fixed sequence of phases, each mutating one piece of loop
// state and threading per-frame transients (the RoutedInput, the FrameSchedule)
// to the next. loop_once expresses the sequence; the order is load-bearing and
// documented there. Each phase reads and writes only what it needs, so a
// misplaced call shows up as a reordered statement rather than a line lost in a
// long function.
namespace {

// input phase: drain this frame's SDL events into one FrameInput. returns
// nullopt when the app should quit (a quit request this frame).
std::optional<platform::FrameInput> gather_input(AppState &state) {
  SDL_Event event;
  while (state.platform->poll_event(event)) {
    state.input.handle_event(event);
  }
  platform::FrameInput frame = state.input.take_frame();
  if (frame.quit) {
    return std::nullopt;
  }
  return frame;
}

// command phase: commit pending commands at the current UT before scheduling.
void apply_frame_commands(world::Universe &universe, const view::RoutedInput &input) {
  world::ControlManager &univ_controls = universe.controls();
  for (const auto &command : input.commands) {
    univ_controls.submit(command);
  }
  if (univ_controls.has_pending()) universe.tick(0.0);
}

// schedule phase: turn elapsed real time plus scheduler input into a tick plan.
// reads the warp ceiling, which depends on whether any craft is powered, so it
// must run after the command phase has applied any absolute throttle change.
FrameSchedule schedule_ticks(AppState &state, FrameActions actions, double real_dt) {
  auto &universe = *state.scene.universe;
  const auto schedule = state.scheduler.advance(real_dt, actions, warp_ceiling(universe));
  universe.controls().set_pilot_locked(pilot_locked_at_warp(universe, schedule.warp));
  return schedule;
}

bool run_simulation_tick(AppState &state, double sim_dt) {
  auto &universe = *state.scene.universe;
  const auto burns = state.maneuvers.prepare_burns(universe);
  const auto tick = universe.tick(sim_dt);
  if (tick.blocked) {
    const auto &failure = *tick.blocked;
    std::fprintf(
        stderr,
        "flop: physics stopped at UT %.17g while stepping craft %llu to UT %.17g: %s\n",
        universe.ut_sec(),
        static_cast<unsigned long long>(failure.craft_id),
        failure.requested_ut_sec,
        failure.detail.c_str()
    );
    state.physics_blocked = true;
    return false;
  }
  state.maneuvers.record_burns(burns, universe, tick);
  state.maneuvers.update_maneuver_holds(universe);
  if (state.comoving_frame) {
    // the scene's initial craft anchors the frame independently of pilot and camera selection.
    const auto sample = universe.sample_live_craft(state.scene.craft.front()).value();
    const orbit::OrbitState attached{sample.ut_sec, sample.state, sample.output_frame_id};
    if (!state.comoving_frame->advance(universe.reference_frames(), attached)) {
      // restart the independent reference orbit at committed UT if it runs out.
      state.comoving_frame.emplace(attached, FRAME_RECENTER_THRESHOLDS);
    }
  }
  state.views.flight.particles.step(universe, sim_dt);
  return true;
}

// sim phase: advance the world by schedule.fixed_step_count fixed steps.
// apply held input only at warp rates that allow piloting.
// Report completed ticks when the physics preview exhausts this frame's time budget.
std::optional<int> run_fixed_steps(
    AppState &state, const input::PilotActions &pilot, const FrameSchedule &schedule
) {
  world::Universe &universe = *state.scene.universe;
  world::ControlManager &univ_controls = universe.controls();
  const auto active_id = univ_controls.active_craft_id();

  // read current throttle before integrating pilot input for each fixed step
  const craft::Craft *active = universe.find_craft(active_id);

  const double real_dt = TickScheduler::REAL_TIME_STEP_SEC;
  const auto batch = simulation_batch(universe, schedule.warp);
  if (state.physics_blocked) return std::nullopt;

  constexpr auto PREVIEW_WORK_BUDGET = std::chrono::milliseconds(8);
  const auto deadline = std::chrono::steady_clock::now() + PREVIEW_WORK_BUDGET;
  int completed_ticks = 0;
  for (int step = 0; step < schedule.fixed_step_count; ++step) {
    if (!univ_controls.pilot_locked()) {
      const double current_throttle = active != nullptr ? active->control().throttle() : 0.0;
      state.pilot_control.update(pilot, current_throttle, real_dt);
      univ_controls.set_pilot_sample(state.pilot_control.sample());
      univ_controls.apply_pilot_sample();
    }
    for (int tick = 0; tick < batch.tick_count; ++tick) {
      if (batch.tick_count > 1 && completed_ticks > 0 &&
          std::chrono::steady_clock::now() >= deadline) {
        return completed_ticks;
      }
      if (!run_simulation_tick(state, batch.tick_sec)) return std::nullopt;
      ++completed_ticks;
    }
  }
  return std::nullopt;
}

std::string_view focus_name(const world::Universe &universe, const view::Focus &focus) {
  if (const auto *body = std::get_if<std::string>(&focus)) return *body;
  if (const auto *craft = universe.find_craft(std::get<world::CraftId>(focus)))
    return craft->name();
  return {};
}

// render phase: update the camera from this frame's input and present the
// world. returns false on a rendering failure, setting state.exit_code.
bool present_frame(
    AppState &state,
    const view::RoutedInput &input,
    view::Viewport logical,
    view::Viewport drawable,
    double real_elapsed
) {
  world::Universe &universe = *state.scene.universe;

  try {
    const bool view_changed = std::exchange(state.views.active, input.active) != input.active;
    state.views.map.presentation.advance(
        real_elapsed, input.active == view::ViewMode::map, input.inset_hovered
    );

    const view::Focus *announced_focus = nullptr;
    for (const auto &gesture : input.camera) {
      auto &camera =
          gesture.view == view::ViewMode::map ? state.views.map.camera : state.views.flight.camera;
      if (gesture.focus) {
        if (camera.frame_focus(*gesture.focus, universe, drawable))
          announced_focus = &camera.anchor();
        continue;
      }
      camera.update(
          gesture.input,
          gesture.logical.width,
          gesture.logical.height,
          gesture.drawable.width,
          gesture.drawable.height
      );
    }
    state.views.map.camera.advance_focus(real_elapsed);
    if (view_changed) {
      const auto &camera =
          input.active == view::ViewMode::map ? state.views.map.camera : state.views.flight.camera;
      announced_focus = &camera.anchor();
    }
    if (announced_focus) {
      const auto name = focus_name(universe, *announced_focus);
      if (!name.empty()) state.announcement.show(std::format("Focus: {}", name));
    }
    const auto &settings = input.active == view::ViewMode::map ? state.views.map.post_process
                                                               : state.views.flight.post_process;
    const auto previous = settings.effective_exposure_stops();
    update_solar_exposure(state);
    if (state.tonemap_preview &&
        (view_changed || !input.tonemap.empty() ||
         std::round(100 * previous) != std::round(100 * settings.effective_exposure_stops())))
      update_tonemap_title(state);
    const auto announcement = state.announcement.draw();

    const auto *active = universe.find_craft(universe.controls().active_craft_id());
    const auto *command = active ? active->find_auto_steer_command() : nullptr;
    const auto appearance = state.views.auto_steer.advance(
        command && command->auto_steer_enabled(),
        input.auto_steer_hovered,
        input.auto_steer_dragging,
        real_elapsed
    );
    std::optional<view::AutoSteerLayout> presented_widget;
    const auto publish_widget = [&] {
      state.views.presented_auto_steer.reset();
      if (presented_widget)
        state.views.presented_auto_steer =
            view::PresentedAutoSteer{logical, std::move(*presented_widget)};
    };
    const auto maneuver_direction = [&] {
      return active
                 ? state.maneuvers.steering_direction(*active, universe, state.maneuver_map.draft())
                 : std::nullopt;
    };
    const auto build_flight = [&] {
      auto &flight = state.views.flight;
      auto draw_data = flight.camera.build_frame(
          {universe, state.scene.body_visuals, &flight.particles, drawable, maneuver_direction()}
      );
      draw_data.post_process = flight.post_process;
      draw_data.hud.auto_steer_appearance = appearance;
      return draw_data;
    };
    auto &map = state.views.map;
    const auto viewport = map.presentation.viewport(drawable);
    if (!viewport) {
      map.presented.reset();
      state.renderer->present(build_flight(), announcement, &presented_widget);
      publish_widget();
      return true;
    }

    std::optional<view::FrameDrawData> flight;
    if (!viewport->covers_drawable()) flight = build_flight();
    const auto paths = map.trajectory.update(universe);
    const auto encounters = map.trajectory.encounters(universe, map.selection.target);
    const auto preview = state.maneuver_map.update_preview(state.maneuvers, universe);
    const auto preview_encounters =
        state.maneuver_map.preview_encounters(universe, map.selection.target);
    auto snapshot = view::build_map_frame(
        universe,
        map.camera,
        drawable,
        paths,
        map.body_orbits,
        state.scene.body_visuals,
        encounters,
        &*viewport,
        preview,
        preview_encounters,
        state.maneuver_map.time_edit_paths()
    );
    const auto retired = map.marker_tracker.update(
        snapshot.draw.orbit_markers,
        snapshot.ut_sec,
        universe.controls().active_craft_id(),
        map.selection.target,
        map.trajectory.coverage()
    );
    std::erase_if(map.selection.pinned, [&](const view::MapLabelId &id) {
      if (const auto *marker = std::get_if<view::OrbitMarkerId>(&id))
        return std::ranges::find(retired, marker->event_serial) != retired.end();
      const auto &object = std::get<view::Focus>(id);
      if (const auto *body = std::get_if<std::string>(&object))
        return !universe.find_body_id(*body);
      return !universe.find_craft(std::get<world::CraftId>(object));
    });
    snapshot.maneuver.logical = logical;
    for (const auto &marker : snapshot.draw.orbit_markers) {
      if (marker.id.craft != universe.controls().active_craft_id()) continue;
      const auto interval = marker.forecast_interval;
      const auto period = marker.periodic_epoch && snapshot.ut_sec >= interval.begin_ut &&
                                  snapshot.ut_sec < interval.end_ut
                              ? std::optional{interval.end_ut - interval.begin_ut}
                              : std::nullopt;
      snapshot.maneuver.labels.push_back(
          {view::MapLabelId{marker.id}, marker.ut_sec, period, marker.periodic_epoch}
      );
    }
    state.maneuver_map.draw(
        snapshot,
        *viewport,
        map.camera,
        state.maneuvers,
        universe,
        map.selection.target,
        input.active == view::ViewMode::map && viewport->covers_drawable()
    );
    map.selection.update_names(snapshot.draw);
    map.name_fades.update(snapshot.draw, real_elapsed);
    map.polar_grid.advance(
        snapshot.draw.polar_grids, snapshot.projection.pixels_per_meter, real_elapsed
    );
    snapshot.draw.label_elapsed_sec = real_elapsed;
    // The sweep runs on real time, so pause and time warp leave its speed alone.
    map.sweep_elapsed_sec =
        std::fmod(map.sweep_elapsed_sec + real_elapsed, view::map_sweep_period_sec);
    snapshot.draw.sweep.phase =
        static_cast<float>(map.sweep_elapsed_sec / view::map_sweep_period_sec);
    snapshot.draw.reset_label_positions = !map.presented;
    if (input.context_menu)
      snapshot.draw.context_menu = input.context_menu->projected(
          *viewport, snapshot.projection, snapshot.camera_position_meters
      );
    auto map_hud =
        input.active == view::ViewMode::map && viewport->covers_drawable()
            ? view::build_map_hud(universe, map.camera.orientation_rad, maneuver_direction())
            : view::HudDrawData{};
    if (input.active == view::ViewMode::map && viewport->covers_drawable()) {
      const auto coverage = map.trajectory.coverage();
      if (coverage.orbit_limited)
        map_hud.text.push_back({"Trajectory forecast limited", view::HudAnchor::top_left, {8, 8}});
      else if (coverage.encounter_limited)
        map_hud.text.push_back({"Approach forecast limited", view::HudAnchor::top_left, {8, 8}});
    }
    map_hud.auto_steer_appearance = appearance;
    map.presented = state.renderer->present_map(
        snapshot,
        *viewport,
        logical,
        map.post_process,
        state.scene.body_visuals,
        flight ? &*flight : nullptr,
        map_hud,
        announcement,
        &presented_widget
    );
    if (map.presented) map.presented->maneuver = std::move(snapshot.maneuver);
    publish_widget();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: rendering failed: %s\n", error.what());
    state.exit_code = 1;
    return false;
  }
  return true;
}

} // namespace

bool App::loop_once(AppState &state) {
  const auto now = std::chrono::steady_clock::now();
  const double real_elapsed = std::chrono::duration<double>(now - state.last_time).count();
  state.last_time = now;

  // the frame phase sequence. the order is load-bearing: commands apply before
  // the schedule reads the warp ceiling and before the pilot integrates, and
  // the sim phase runs before present reads the world.
  const std::optional<platform::FrameInput> frame = gather_input(state);
  if (!frame) {
    return false;
  }
  view::Viewport logical{}, drawable{};
  state.platform->logical_size(logical.width, logical.height);
  state.platform->drawable_size(drawable.width, drawable.height);
  auto &presented = state.views.map.presented;
  const auto &presented_widget = state.views.presented_auto_steer;
  state.maneuver_map.advance_drag(real_elapsed);
  const auto input = state.input_router.route(
      frame->events,
      {.active = state.views.active,
       .logical = logical,
       .drawable = drawable,
       .presented_map = presented ? &*presented : nullptr,
       .selection = state.views.map.selection,
       .tonemap_preview = state.tonemap_preview,
       .presented_auto_steer = presented_widget ? &*presented_widget : nullptr,
       .maneuver_map = &state.maneuver_map,
       .maneuvers = &state.maneuvers,
       .universe = state.scene.universe.get()}
  );
  const bool typing = state.maneuver_map.typing();
  auto *window = state.platform->window();
  if (typing != SDL_TextInputActive(window)) {
    if (typing) SDL_StartTextInput(window);
    else SDL_StopTextInput(window);
  }
  for (const auto &gesture : input.tonemap)
    gesture.apply(state.views);
  state.announcement.advance(real_elapsed);
  auto &selection = state.views.map.selection;
  if (selection.target != input.selection.target) {
    if (input.selection.target) {
      const auto name = focus_name(*state.scene.universe, *input.selection.target);
      if (!name.empty()) state.announcement.show(std::format("Target: {}", name));
    } else state.announcement.show("Targeting Cancelled");
  }
  selection = input.selection;
  if (input.invalidate_map) presented.reset();

  state.scene.universe->controls().advance_auto_steer(real_elapsed);
  apply_frame_commands(*state.scene.universe, input);
  state.maneuvers.update_maneuver_holds(*state.scene.universe);
  const FrameSchedule schedule = schedule_ticks(state, input.scheduler, real_elapsed);
  const auto budget_limited_ticks = run_fixed_steps(state, input.pilot, schedule);
  if (budget_limited_ticks) {
    const double completed_warp = double(*budget_limited_ticks) / schedule.fixed_step_count;
    state.announcement.show(
        std::format(
            "Time Warp: x{:.0f} requested | x{:.0f} simulated this batch",
            schedule.warp,
            completed_warp
        )
    );
  } else if (schedule.warp_limited && state.scene.universe->local_physics_world()) {
    state.announcement.show(
        std::format("Local physics preview is limited to x{:g}.", LOCAL_PHYSICS_WARP_CEILING)
    );
  } else if (schedule.warp_limited) {
    state.announcement.show(
        std::format("Cannot warp past x{:g} while throttle is on!", POWERED_WARP_CEILING)
    );
  } else if (input.scheduler.warp_cancel || input.scheduler.warp_steps != 0) {
    state.announcement.show(std::format("Time Warp: x{:.0f}", schedule.warp));
  }
  return present_frame(state, input, logical, drawable, real_elapsed);
}

int App::run(int argc, char **argv) {
  int exit_code = 0;
  auto state = setup(argc, argv, exit_code);
  if (!state) {
    return exit_code;
  }

  while (loop_once(*state)) {}

  // teardown, in reverse order from setup: renderer releases its claim on the
  // window before the platform destroys it
  state->renderer.reset();
  state->platform.reset();
  return state->exit_code;
}

} // namespace flop::app
