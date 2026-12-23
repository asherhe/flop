#include "flop/view/screen.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/view/map_sweep.hpp"
namespace flop::view {
ScreenDrawData build_screen(
    ViewState &views,
    const RoutedInput &input,
    Viewport logical,
    Viewport drawable,
    double real_elapsed,
    const world::Universe &universe,
    const std::vector<config::BodyVisualConfig> &visuals,
    const app::ManeuverPlanner &planner
) {
  ScreenDrawData screen;
  for (const auto &action : input.auto_steer_aim) {
    std::visit(
        [&](const auto &value) {
          using T = std::decay_t<decltype(value)>;
          if constexpr (std::is_same_v<T, ShowAutoSteerAim>) {
            views.auto_steer_aim_visible = true;
          } else if constexpr (
              std::is_same_v<T, BeginAutoSteerAim> || std::is_same_v<T, SetAutoSteerAimDirection>
          ) {
            views.auto_steer_aim_visible = true;
            views.auto_steer_aim = value.angle_rad;
          } else {
            views.auto_steer_aim_visible = false;
            views.auto_steer_aim.reset();
          }
        },
        action
    );
  }
  const auto hover_hud = [&](HudDrawData &hud) {
    const auto index =
        input.hud_control_hovered == HudControl::velocity_reference   ? hud.velocity_reference_text
        : input.hud_control_hovered == HudControl::altitude_reference ? hud.altitude_reference_text
        : input.hud_control_hovered == HudControl::auto_steer         ? hud.auto_steer_status_text
                                                                      : std::nullopt;
    if (index && *index < hud.text.size()) {
      auto &tint = hud.text[*index].tint;
      if (input.hud_control_hovered == HudControl::velocity_reference ||
          input.hud_control_hovered == HudControl::altitude_reference) {
        for (std::size_t i = 0; i < 3; ++i)
          tint[i] += (1.0f - tint[i]) * 0.25f;
      } else if (tint[1] > tint[0]) tint = {0.5f, 1.0f, 0.5f, 1.0f};
      else tint = {0.75f, 0.75f, 0.75f, 1.0f};
    }
  };
  auto &map = views.map;
  map.maneuvers.set_subject(map.subject);
  const auto viewport = map.presentation.viewport(drawable);
  const bool full_map = viewport && viewport->covers_drawable();
  const auto *active = universe.find_craft(full_map ? map.subject : views.flight.subject);
  const auto *command = active ? active->find_auto_steer_command() : nullptr;
  const bool aiming = views.auto_steer_aim.has_value();
  const auto appearance = views.auto_steer.advance(
      command &&
          (views.auto_steer_aim_visible ||
           (command->auto_steer_enabled() && universe.autosteer_actuation_permitted(
                                                 static_cast<world::CraftId>(active->runtime_id())
                                             ))),
      input.auto_steer_hovered,
      input.auto_steer_dragging || aiming,
      real_elapsed
  );
  // Ease the drawn target marker between holds; the simulation switches targets at once.
  std::optional<double> marker_target;
  if (command)
    marker_target = views.auto_steer_marker.advance(
        views.auto_steer_aim.value_or(command->auto_steer_target_rad()),
        aiming ? craft::AutoSteerMode::manual : command->auto_steer_mode(),
        input.auto_steer_dragging || aiming,
        real_elapsed
    );
  const auto maneuver_direction = [&] {
    return active ? planner.steering_direction(
                        *active, universe, full_map ? map.maneuvers.draft() : nullptr
                    )
                  : std::nullopt;
  };
  const auto build_flight = [&] {
    auto &flight = views.flight;
    auto draw_data = view::build_flight(
        flight.camera,
        {universe,
         flight.subject,
         visuals,
         &universe.particles(),
         drawable,
         maneuver_direction(),
         marker_target,
         &flight.terrain_views}
    );
    draw_data.post_process = flight.post_process;
    draw_data.hud.auto_steer_appearance = appearance;
    hover_hud(draw_data.hud);
    return draw_data;
  };
  if (!full_map) screen.flight = build_flight();
  if (!viewport) return screen;
  screen.viewport = viewport;
  std::erase_if(map.trajectories, [&](const auto &entry) {
    return !universe.find_craft(entry.first);
  });
  auto &trajectory = map.trajectories[map.subject];
  const auto paths = trajectory.update(universe, map.subject);
  const auto encounters = trajectory.encounters(universe, map.selection.target);
  std::vector<CraftRoute> other_routes;
  for (const auto id : universe.craft_ids()) {
    if (id != map.subject) other_routes.push_back({id, map.trajectories[id].update(universe, id)});
  }
  const auto preview = map.maneuvers.update_preview(planner, universe);
  const auto preview_encounters = map.maneuvers.preview_encounters(universe, map.selection.target);
  auto snapshot = view::build_map_view(
      {universe,
       map.subject,
       map.camera,
       drawable,
       paths,
       map.body_orbits,
       visuals,
       encounters,
       &*viewport,
       preview,
       preview_encounters,
       map.maneuvers.time_edit_paths(),
       other_routes}
  );
  const auto retired = map.marker_tracker.update(
      snapshot.draw.orbit_markers,
      snapshot.ut_sec,
      map.subject,
      map.selection.target,
      trajectory.coverage()
  );
  std::erase_if(map.selection.pinned, [&](const view::MapLabelId &id) {
    if (const auto *marker = std::get_if<view::OrbitMarkerId>(&id))
      return std::ranges::find(retired, marker->event_serial) != retired.end();
    const auto &object = std::get<view::Focus>(id);
    if (const auto *body = std::get_if<std::string>(&object)) return !universe.find_body_id(*body);
    return !universe.find_craft(std::get<world::CraftId>(object));
  });
  snapshot.maneuver.logical = logical;
  for (const auto &marker : snapshot.draw.orbit_markers) {
    if (marker.id.craft != map.subject) continue;
    const auto interval = marker.forecast_interval;
    const auto period = marker.periodic_epoch && snapshot.ut_sec >= interval.begin_ut &&
                                snapshot.ut_sec < interval.end_ut
                            ? std::optional{interval.end_ut - interval.begin_ut}
                            : std::nullopt;
    snapshot.maneuver.labels.push_back(
        {view::MapLabelId{marker.id}, marker.ut_sec, period, marker.periodic_epoch}
    );
  }
  map.maneuvers.draw(
      snapshot,
      *viewport,
      map.camera,
      planner,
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
  auto map_hud = input.active == view::ViewMode::map && viewport->covers_drawable()
                     ? view::build_map_hud(
                           universe,
                           map.subject,
                           map.camera.orientation_rad,
                           maneuver_direction(),
                           marker_target
                       )
                     : view::HudDrawData{};
  if (input.active == view::ViewMode::map && viewport->covers_drawable()) {
    const auto coverage = trajectory.coverage();
    if (coverage.orbit_limited)
      map_hud.text.push_back({"Trajectory forecast limited", view::HudAnchor::top_left, {8, 8}});
    else if (coverage.encounter_limited)
      map_hud.text.push_back({"Approach forecast limited", view::HudAnchor::top_left, {8, 8}});
  }
  map_hud.auto_steer_appearance = appearance;
  hover_hud(map_hud);
  screen.map_hud = std::move(map_hud);
  screen.map = std::move(snapshot);
  return screen;
}
} // namespace flop::view
