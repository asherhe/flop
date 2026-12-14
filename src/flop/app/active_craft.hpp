#pragma once

#include <algorithm>
#include <format>

#include "flop/app/game_scene.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/input_router.hpp"
#include "flop/view/view_state.hpp"

namespace flop::app {

struct CraftSwitch {
  enum class Status { changed, unchanged, unavailable, blocked };
  Status status;
  world::CraftId blocker{world::CraftId::invalid};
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
  if (!universe.find_craft(destination) ||
      std::ranges::find(scene.craft, destination) == scene.craft.end())
    return {unavailable};
  if (previous == destination) return {unchanged};

  // In high warp there is no solver. Change the monitored craft and let the
  // normal warp exit rebuild the neighborhood at its eventual committed time.
  if (scene.physics_preview_craft) {
    if (universe.local_physics_world()) {
      if (const auto blocker = universe.switch_local_physics_anchor(destination))
        return {blocked, *blocker};
    }
    scene.physics_preview_craft = destination;
  }

  pilot.assign(universe.controls(), destination);
  auto &flight = views.flight;
  auto &map = views.map;
  if (previous == world::CraftId::invalid || flight.camera.anchor() == view::Focus{previous})
    flight.camera.focus_on(destination);
  if (map.camera.anchor() == view::Focus{previous}) map.camera.focus_on(destination);
  flight.subject = map.subject = destination;
  map.maneuvers.set_subject(destination);
  map.presented.reset();
  map.selection.hovered.reset();
  if (map.selection.target == view::Focus{destination}) map.selection.target.reset();
  std::erase_if(map.selection.pinned, [](const view::MapLabelId &id) {
    return std::holds_alternative<view::OrbitMarkerId>(id);
  });
  map.marker_tracker = {};
  map.trajectory = {};
  views.presented_auto_steer.reset();
  views.auto_steer = {};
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
  case blocked:
    announcement.show(
        std::format(
            "Cannot switch. {} still needs local physics.",
            scene.universe->craft(result.blocker).name()
        )
    );
    return;
  case changed:
    input.context_menu.reset();
    input.auto_steer_hovered.reset();
    input.auto_steer_dragging = false;
    announcement.show(std::format("Piloting {}", scene.universe->craft(destination).name()));
    return;
  }
}
} // namespace flop::app
