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
#include <ranges>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/app/active_craft.hpp"
#include "flop/app/game_scene.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/platform/input_mapper.hpp"
#include "flop/platform/sdl_platform.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/view/screen.hpp"
#include "flop/world/command_router.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {

namespace {

namespace fs = std::filesystem;

struct StartupOptions {
  config::AssetResolver assets;
  bool tonemap_preview;
  std::optional<std::string> save;
};

std::optional<StartupOptions> startup_options(int argc, char **argv) {
  bool tonemap_preview = false;
  std::optional<fs::path> explicit_root;
  std::optional<std::string> save;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--assets") {
      if (i + 1 >= argc) {
        return std::nullopt;
      }
      explicit_root = fs::path(argv[++i]);
    } else if (arg == "--save") {
      if (i + 1 >= argc) return std::nullopt;
      save = argv[++i];
    } else if (arg == "--tonemap-preview") {
      tonemap_preview = true;
    }
  }
  fs::path base;
  if (const char *base_path = SDL_GetBasePath()) {
    base = fs::path(base_path);
  } else {
    base = fs::current_path();
  }
  return StartupOptions{
      config::AssetResolver::from_startup(base, explicit_root), tonemap_preview, save
  };
}

void update_solar_exposure(AppState &state) {
  const auto &universe = *state.game.scene.universe;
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
    std::fprintf(stderr, "flop: --assets and --save each require a path argument\n");
    exit_code = 2;
    return std::nullopt;
  }

  AppState state;
  state.tonemap_preview = options->tonemap_preview;
  try {
    const auto save = options->save ? config::AssetPath(*options->save) : scene_save_path();
    state.game.replace_scene(load_game_scene(options->assets, {.enabled = true}, save));
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: failed to load scene: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }
  world::Universe &universe = *state.game.scene.universe;
  const auto first =
      state.game.scene.craft.empty() ? world::CraftId::invalid : state.game.scene.craft.front();
  if (first != world::CraftId::invalid) {
    (void)switch_active_craft(state.game.scene, state.pilot, state.views, first);
    state.game.own_control(state.pilot.session());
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
    state.renderer->prepare_scene(view::collect_materials(universe));
  } catch (const std::exception &error) {
    std::fprintf(stderr, "flop: renderer setup failed: %s\n", error.what());
    exit_code = 1;
    return std::nullopt;
  }

  if (first == world::CraftId::invalid) {
    const auto origins = universe.orbital_origins().origins();
    const auto root =
        std::ranges::find_if(origins, [](const auto &frame) { return !frame.parent; });
    state.views.flight.camera.focus_on(root->name);
  }
  state.views.map.camera = view::make_map_camera(universe, first);
  state.views.map.body_orbits = view::sample_body_orbits(universe.orbital_origins());

  update_solar_exposure(state);
  if (state.tonemap_preview) update_tonemap_title(state);
  return state;
}

// --- frame phases ---------------------------------------------------------
// One frame is a fixed sequence of phases, each mutating one piece of loop
// state and threading per-frame transients (the RoutedInput, the TickSchedule)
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
  world::Universe &universe = *state.game.scene.universe;

  try {
    const bool view_changed = std::exchange(state.views.active, input.active) != input.active;
    state.views.map.presentation.advance(
        real_elapsed, input.active == view::ViewMode::map, input.inset_hovered
    );

    const view::Focus *announced_focus = nullptr;
    const auto camera_for = [&](view::ViewMode mode) -> view::camera::State & {
      return mode == view::ViewMode::map ? state.views.map.camera : state.views.flight.camera;
    };
    if (view_changed) {
      auto &camera = camera_for(input.active);
      if (!view::camera::available(camera.reference(), input.active))
        camera.convert_reference(view::camera::Reference::free, universe);
    }
    std::optional<std::string_view> cycle_announcement;
    for (const auto &gesture : input.camera) {
      auto &camera = camera_for(gesture.view);
      if (gesture.cycle_view) {
        cycle_announcement = gesture.apply_reference(camera, universe);
        continue;
      }
      if (gesture.focus) {
        if (gesture.preserve_span && input.switch_to) continue;
        if (gesture.apply_focus(camera, universe)) announced_focus = &camera.anchor();
        continue;
      }
      camera.update(gesture.input, gesture.logical, gesture.drawable, gesture.view, universe);
    }
    state.views.map.camera.advance_focus(real_elapsed, universe);
    state.views.flight.camera.advance_focus(real_elapsed, universe);
    state.views.flight.camera.advance_shake(universe, drawable, real_elapsed);
    if (view_changed) announced_focus = &camera_for(input.active).anchor();
    if (announced_focus && !input.switch_to) {
      const auto name = focus_name(universe, *announced_focus);
      if (!name.empty()) state.announcement.show(std::format("Focus: {}", name));
    }
    if (cycle_announcement) state.announcement.show(std::string(*cycle_announcement));
    const auto &settings = input.active == view::ViewMode::map ? state.views.map.post_process
                                                               : state.views.flight.post_process;
    const auto previous = settings.effective_exposure_stops();
    update_solar_exposure(state);
    if (state.tonemap_preview &&
        (view_changed || !input.tonemap.empty() ||
         std::round(100 * previous) != std::round(100 * settings.effective_exposure_stops())))
      update_tonemap_title(state);
    const auto announcement = state.announcement.draw();

    auto screen = view::build_screen(
        state.views,
        input,
        logical,
        drawable,
        real_elapsed,
        universe,
        state.game.scene.body_visuals,
        state.game.maneuvers
    );
    auto &views = state.views;
    views.pilot_pixels.reset();
    views.pilot_pixels_craft = state.pilot.craft();
    views.pilot_pixels_view = input.active;
    views.pilot_pixels_logical = logical;
    views.pilot_pixels_drawable = drawable;
    if (input.active == view::ViewMode::map && screen.map && screen.viewport &&
        screen.viewport->covers_drawable()) {
      views.pilot_pixels_orientation = screen.map->projection.orientation_rad;
      for (const auto &[id, pixels] : screen.map->craft_pixels)
        if (id == views.pilot_pixels_craft)
          views.pilot_pixels = screen.viewport->to_drawable_unclipped(pixels);
    } else if (screen.flight) {
      views.pilot_pixels_orientation = views.flight.camera.orientation_rad;
      for (const auto &[id, pixels] : screen.flight->craft_pixels)
        if (id == views.pilot_pixels_craft) views.pilot_pixels = pixels;
    }
    std::optional<view::AutoSteerLayout> widget;
    auto &map = state.views.map;
    if (screen.map) {
      map.presented = state.renderer->present_map(
          *screen.map,
          *screen.viewport,
          logical,
          map.post_process,
          state.game.scene.body_visuals,
          screen.flight ? &*screen.flight : nullptr,
          screen.map_hud,
          announcement,
          &widget
      );
      if (map.presented) {
        map.presented->subject = map.subject;
        map.presented->maneuver = std::move(screen.map->maneuver);
      }
    } else {
      state.renderer->present(*screen.flight, announcement, &widget);
      map.presented.reset();
    }
    state.views.presented_hud_controls.reset();
    if (input.active == view::ViewMode::map && screen.map && screen.viewport &&
        screen.viewport->covers_drawable())
      state.views.presented_hud_controls =
          view::layout_hud_controls(screen.map_hud, map.subject, logical, drawable);
    else if (screen.flight)
      state.views.presented_hud_controls =
          view::layout_hud_controls(screen.flight->hud, views.flight.subject, logical, drawable);
    state.views.presented_auto_steer.reset();
    if (widget)
      state.views.presented_auto_steer = view::PresentedAutoSteer{logical, std::move(*widget)};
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

  // The scheduler accepts frame commands and chooses the warp regime before the simulation runs.
  // Presentation reads the committed state after simulation.
  const std::optional<platform::FrameInput> frame = gather_input(state);
  if (!frame) {
    return false;
  }
  view::Viewport logical{}, drawable{};
  state.platform->logical_size(logical.width, logical.height);
  state.platform->drawable_size(drawable.width, drawable.height);
  auto &presented = state.views.map.presented;
  const auto &presented_widget = state.views.presented_auto_steer;
  const auto &presented_hud = state.views.presented_hud_controls;
  state.views.map.maneuvers.set_subject(state.views.map.subject);
  state.views.map.maneuvers.advance_drag(real_elapsed);
  auto input = state.input_router.route(
      frame->events,
      {.active = state.views.active,
       .logical = logical,
       .drawable = drawable,
       .presented_map = presented ? &*presented : nullptr,
       .selection = state.views.map.selection,
       .tonemap_preview = state.tonemap_preview,
       .presented_auto_steer = presented_widget ? &*presented_widget : nullptr,
       .presented_hud_controls = presented_hud ? &*presented_hud : nullptr,
       .maneuver_map = &state.views.map.maneuvers,
       .maneuvers = state.game.maneuvers.input(),
       .universe = state.game.scene.universe.get(),
       .pilot = state.pilot.craft(),
       .real_elapsed = real_elapsed,
       .pilot_pixels = state.views.pilot_pixels_craft == state.pilot.craft() &&
                               state.views.pilot_pixels_view == state.views.active &&
                               state.views.pilot_pixels_logical.width == logical.width &&
                               state.views.pilot_pixels_logical.height == logical.height &&
                               state.views.pilot_pixels_drawable.width == drawable.width &&
                               state.views.pilot_pixels_drawable.height == drawable.height
                           ? state.views.pilot_pixels
                           : std::nullopt,
       .camera_orientation_rad = state.views.pilot_pixels_orientation,
       .pointer_position = frame->pointer}
  );
  const bool typing = state.views.map.maneuvers.typing();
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
      const auto name = focus_name(*state.game.scene.universe, *input.selection.target);
      if (!name.empty()) state.announcement.show(std::format("Target: {}", name));
    } else state.announcement.show("Targeting Cancelled");
  }
  selection = input.selection;
  if (input.invalidate_map) presented.reset();

  auto &universe = *state.game.scene.universe;
  const bool will_pause = state.game.paused != input.toggle_pause;
  apply_control_input(universe, state.pilot, input, will_pause);
  const auto previous_pilot = state.pilot.craft();
  const auto reference_revision = universe.automatic_surface_reference_revision(previous_pilot);
  const auto result =
      state.game.advance(real_elapsed, input.toggle_pause, std::chrono::milliseconds(8));
  apply_automatic_reference_camera(state.views, universe, previous_pilot, reference_revision);
  if (result.blocked) {
    const auto &failure = *result.blocked;
    std::fprintf(
        stderr,
        "flop: physics stopped at UT %.17g while stepping craft %llu to UT %.17g: %s\n",
        state.game.scene.universe->ut_sec(),
        static_cast<unsigned long long>(failure.craft_id),
        failure.requested_ut_sec,
        failure.detail.c_str()
    );
  }
  // Finish the previous pilot's addressed input before testing the handoff.
  if (!state.game.paused) {
    handle_craft_switch(state.game.scene, state.pilot, state.views, input, state.announcement);
    state.game.own_control(state.pilot.session());
  }
  const auto stop_fact = std::ranges::find_if(result.facts, [](const world::TickFact &fact) {
    if (const auto *warning = std::get_if<world::CollisionWarning>(&fact)) return warning->enforced;
    const auto *stop = std::get_if<world::PhysicsStop>(&fact);
    return stop && stop->enforced;
  });
  std::string notice;
  for (const auto &collision : result.collision_announcements(
           universe, state.views.active, state.views.flight.camera, drawable
       )) {
    if (!notice.empty()) notice += ". ";
    notice += collision;
  }
  const auto append_notice = [&](std::string message) {
    if (!notice.empty()) notice += ". ";
    notice += message;
  };
  if (std::ranges::any_of(result.commands, [](const auto &command) {
        return command.status == world::CommandRouter::Status::pilot_locked;
      }))
    append_notice("Nothing can be done in rails warp.");
  const auto reversed_commands = result.commands | std::views::reverse;
  const auto selected = std::ranges::find_if(reversed_commands, [](const auto &command) {
    return command.warp.has_value();
  });
  if (stop_fact != result.facts.end()) {
    if (const auto *warning = std::get_if<world::CollisionWarning>(&*stop_fact)) {
      const auto neighbor = warning->first == previous_pilot ? warning->second : warning->first;
      append_notice(
          std::format(
              "Potential collision with {} in {:.0f} s. Warp cancelled.",
              universe.craft(neighbor).name(),
              warning->entry_ut_sec - universe.ut_sec()
          )
      );
    } else {
      const auto &stop = std::get<world::PhysicsStop>(*stop_fact);
      const auto neighbor = stop.first == previous_pilot ? stop.second : stop.first;
      const auto &name = universe.craft(neighbor).name();
      const bool cancelled = std::ranges::any_of(result.facts, [&](const auto &fact) {
        const auto *change = std::get_if<world::WarpChanged>(&fact);
        return change && change->ut_sec == stop.ut_sec && change->effective == 1.0;
      });
      if (stop.reason == world::PhysicsStopReason::incomplete_forecast)
        append_notice(std::format("Incomplete encounter forecast for {}. Warp cancelled.", name));
      else if (cancelled)
        append_notice(std::format("Close to {}. Warp cancelled for physics.", name));
    }
  } else if (
      !input.switch_to && selected != reversed_commands.end() &&
      selected->warp->effective < selected->warp->requested
  ) {
    append_notice(std::format("Warp limited to x{:g}. Physics required.", universe.warp().warp));
  } else if (!input.switch_to && result.budget_limited && result.due_steps > 0) {
    const double completed_warp =
        result.simulated_sec / (result.due_steps * world::NOMINAL_STEP_SEC);
    append_notice(
        std::format(
            "Time Warp: x{:.0f} requested | x{:.0f} simulated this batch",
            universe.warp().warp,
            completed_warp
        )
    );
  } else if (!input.switch_to && selected != reversed_commands.end()) {
    append_notice(std::format("Time Warp: x{:.0f}", universe.warp().warp));
  }
  if (!notice.empty()) state.announcement.show(std::move(notice));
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
