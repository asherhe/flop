#pragma once

#include <algorithm>
#include <cstdint>
#include <format>

#include "flop/app/game_scene.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/input_router.hpp"
#include "flop/view/view_state.hpp"

namespace flop::app {

inline void apply_control_input(
    world::Universe &universe,
    input::PilotController &pilot,
    const view::RoutedInput &input,
    bool paused
) {
  auto *session = universe.control(pilot.session());
  if (input.clear_pilot_input) {
    pilot.clear_input();
    if (session) session->clear_held_input();
  }
  if (paused) {
    if (session)
      for (const auto &command : input.commands)
        if (const auto *craft_command = std::get_if<world::CraftCommand>(&command);
            craft_command &&
            (std::holds_alternative<world::ToggleVelocityReference>(*craft_command) ||
             std::holds_alternative<world::ToggleAltitudeReference>(*craft_command)))
          session->submit(*craft_command);
    return;
  }

  for (const auto &action : input.pilot)
    pilot.apply(action);
  for (const auto &command : input.commands) {
    if (const auto *world_command = std::get_if<world::WorldCommand>(&command))
      universe.submit(*world_command);
    else if (session) session->submit(std::get<world::CraftCommand>(command));
  }
  if (session) session->hold(pilot.sample());
}

inline void apply_automatic_reference_camera(
    view::ViewState &views,
    const world::Universe &universe,
    world::CraftId pilot,
    std::uint64_t previous_revision
) {
  auto &flight = views.flight;
  if (pilot != world::CraftId::invalid && universe.find_craft(pilot) && flight.subject == pilot &&
      flight.camera.reference() == view::camera::Reference::free &&
      universe.automatic_surface_reference_revision(pilot) != previous_revision)
    flight.camera.convert_reference(view::camera::Reference::surface, universe);
}

struct CraftSwitch {
  enum class Status { changed, unchanged, unavailable };
  Status status;
};

// Run at a committed frame boundary, after draining commands addressed to the old pilot.
[[nodiscard]] inline CraftSwitch switch_active_craft(
    GameScene &scene,
    input::PilotController &pilot,
    view::ViewState &views,
    world::CraftId destination
) {
  using enum CraftSwitch::Status;
  auto &universe = *scene.universe;
  const auto previous = pilot.craft();
  if (!universe.find_craft(destination)) return {unavailable};
  if (previous == destination) return {unchanged};

  if (!pilot.assign(universe, destination)) return {unavailable};
  // reset the reference mode ui state to match the scenario for the newly
  // active craft. this runs on manual selection, startup, and reload, all of
  // which reach switch_active_craft with the first scene craft.
  universe.reset_reference_mode(destination);
  auto &flight = views.flight;
  auto &map = views.map;
  if (previous == world::CraftId::invalid || flight.camera.anchor() == view::Focus{previous})
    flight.camera.focus_on(destination);
  if (map.camera.anchor() == view::Focus{previous}) map.camera.focus_on(destination);
  flight.subject = map.subject = destination;
  // reset the flight camera reference to the scenario state for the newly
  // active craft, in both directions: a craft below the boundary (surface
  // velocity reference) starts in the surface camera view and a craft above it
  // (orbital) starts in the free camera view. this is the selection reset, so
  // unlike the one-directional automatic conversion during a natural boundary
  // crossing it also returns a surface camera to free. a deliberate craft view
  // is left untouched.
  const auto scenario_camera =
      universe.craft(destination).velocity_reference() == craft::VelocityReference::surface
          ? view::camera::Reference::surface
          : view::camera::Reference::free;
  if (flight.camera.reference() != view::camera::Reference::craft &&
      flight.camera.reference() != scenario_camera)
    flight.camera.convert_reference(scenario_camera, universe);
  map.maneuvers.set_subject(destination);
  map.presented.reset();
  map.selection.hovered.reset();
  if (map.selection.target == view::Focus{destination}) map.selection.target.reset();
  std::erase_if(map.selection.pinned, [](const view::MapLabelId &id) {
    return std::holds_alternative<view::OrbitMarkerId>(id);
  });
  map.marker_tracker = {};
  views.presented_auto_steer.reset();
  views.presented_hud_controls.reset();
  views.auto_steer = {};
  views.auto_steer_aim.reset();
  views.auto_steer_aim_visible = false;
  views.pilot_pixels.reset();
  return {changed};
}

inline void handle_craft_switch(
    GameScene &scene,
    input::PilotController &pilot,
    view::ViewState &views,
    view::RoutedInput &input,
    view::Announcement &announcement
) {
  if (!input.switch_to) return;
  const auto destination = *input.switch_to;
  const auto result = switch_active_craft(scene, pilot, views, destination);
  using enum CraftSwitch::Status;
  switch (result.status) {
  case unchanged: return;
  case unavailable: announcement.show("Cannot switch. Craft unavailable."); return;
  case changed:
    input.context_menu.reset();
    input.auto_steer_hovered.reset();
    input.hud_control_hovered.reset();
    input.auto_steer_dragging = false;
    announcement.show(std::format("Piloting {}", scene.universe->craft(destination).name()));
    return;
  }
}
} // namespace flop::app
