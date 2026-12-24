#include "flop/view/input_router.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>

#include "flop/input/bindings.hpp"

namespace flop::view {
namespace {

constexpr double drag_threshold_pixels = 4.0;

bool same_size(Viewport first, Viewport second) {
  return first.width == second.width && first.height == second.height;
}

bool usable(Viewport viewport) {
  return viewport.width > 0 && viewport.height > 0;
}

bool in_window(Vec2d pixels, Viewport logical) {
  return pixels.x >= 0 && pixels.y >= 0 && pixels.x < logical.width && pixels.y < logical.height;
}

std::optional<TonemapGesture::Action> tonemap_action(platform::InputKey key) {
  using platform::InputKey;
  using enum TonemapGesture::Action;
  switch (key) {
  case InputKey::t: return cycle;
  case InputKey::g: return match_gray;
  case InputKey::left_bracket: return decrease;
  case InputKey::right_bracket: return increase;
  case InputKey::backslash: return reset;
  default: return std::nullopt;
  }
}

struct LabelAction {
  platform::InputKey shortcut;
  bool on_body_disc;
  std::string_view (*menu_text)(const Focus &, const MapSelection &);
  void (*invoke)(const Focus &, const InputRouteContext &, RoutedInput &);
};

bool can_select_pilot(const Focus &object, const InputRouteContext &context) {
  const auto *id = std::get_if<world::CraftId>(&object);
  return id && context.pilot != world::CraftId::invalid && *id != context.pilot;
}

constexpr LabelAction label_actions[]{
    {platform::InputKey::f,
     true,
     [](const Focus &, const MapSelection &) -> std::string_view { return "[F] Focus"; },
     [](const Focus &object, const InputRouteContext &context, RoutedInput &result) {
       result.camera.push_back({ViewMode::map, {}, context.logical, context.drawable, object});
     }},
    {platform::InputKey::t,
     false,
     [](const Focus &object, const MapSelection &selection) -> std::string_view {
       return selection.target == object ? "[T] Clear target" : "[T] Target";
     },
     [](const Focus &object, const InputRouteContext &, RoutedInput &result) {
       result.selection.target =
           result.selection.target == object ? std::nullopt : std::optional{object};
     }},
    {platform::InputKey::p,
     false,
     [](const Focus &, const MapSelection &) -> std::string_view { return "[P] Pilot"; },
     [](const Focus &object, const InputRouteContext &context, RoutedInput &result) {
       if (can_select_pilot(object, context)) result.switch_to = std::get<world::CraftId>(object);
     }},
};

const LabelAction *find_label_action(platform::InputKey key) {
  const auto action = std::ranges::find(label_actions, key, &LabelAction::shortcut);
  return action != std::ranges::end(label_actions) ? action : nullptr;
}

} // namespace

bool CameraGesture::apply_focus(camera::State &camera, const world::Universe &universe) const {
  if (!focus) return false;
  const auto &target = preserve_span && view == ViewMode::map ? camera.anchor() : *focus;
  return camera.frame_focus(target, universe, view, preserve_span);
}

std::optional<std::string_view> CameraGesture::apply_reference(
    camera::State &camera, const world::Universe &universe
) const {
  if (!cycle_view) return std::nullopt;
  camera.cycle_reference(view, universe);
  switch (camera.reference()) {
  case camera::Reference::free: return "Free view";
  case camera::Reference::surface: return "Surface view";
  case camera::Reference::craft: return "Craft view";
  }
  return std::nullopt;
}

void TonemapGesture::apply(ViewState &views) const {
  auto &settings = view == ViewMode::map ? views.map.post_process : views.flight.post_process;
  auto &stops = settings.exposure_stops;
  switch (action) {
  case Action::cycle:
    switch (settings.tone_mapper) {
    case ToneMapper::hable: settings.tone_mapper = ToneMapper::reinhard; break;
    case ToneMapper::reinhard: settings.tone_mapper = ToneMapper::aces_fitted; break;
    case ToneMapper::aces_fitted: settings.tone_mapper = ToneMapper::hable; break;
    }
    break;
  case Action::match_gray: settings.match_middle_gray = !settings.match_middle_gray; break;
  case Action::decrease: stops = std::max(-16.0f, stops - 0.25f); break;
  case Action::increase: stops = std::min(16.0f, stops + 0.25f); break;
  case Action::reset: stops = 0.0f; break;
  }
}

void InputRouter::game_key(
    const platform::KeyInput &key, ViewMode camera_view, RoutedInput &result
) {
  using input::Action;
  const auto action = input::binding(key.key);
  if (key.repeat) return;
  switch (action) {
  case Action::throttle_up: held_.throttle_up = key.pressed; return;
  case Action::throttle_down: held_.throttle_down = key.pressed; return;
  case Action::steer_ccw: held_.steer_ccw = key.pressed; return;
  case Action::steer_cw: held_.steer_cw = key.pressed; return;
  default: break;
  }
  if (!key.pressed) return;
  switch (action) {
  case Action::cycle_view:
    result.camera.push_back(
        {.view = camera_view, .input = {}, .logical = {}, .drawable = {}, .cycle_view = true}
    );
    break;
  case Action::toggle_map:
    result.active = result.active == ViewMode::flight ? ViewMode::map : ViewMode::flight;
    break;
  case Action::cut_throttle:
    if (pilot_ != world::CraftId::invalid) result.pilot.emplace_back(input::SetThrottle{0.0});
    break;
  case Action::full_throttle:
    if (pilot_ != world::CraftId::invalid) result.pilot.emplace_back(input::SetThrottle{1.0});
    break;
  case Action::stage:
    result.commands.emplace_back(world::CraftCommand{world::ActivateStage{}});
    break;
  case Action::warp_down:
    result.commands.emplace_back(world::WorldCommand{world::StepWarp{-1}});
    break;
  case Action::warp_up:
    result.commands.emplace_back(world::WorldCommand{world::StepWarp{1}});
    break;
  case Action::cancel_warp:
    result.commands.emplace_back(world::WorldCommand{world::CancelWarp{}});
    break;
  case Action::pause: result.toggle_pause = true; break;
  default: break;
  }
}

RoutedInput InputRouter::route(
    std::span<const platform::InputEvent> events, const InputRouteContext &context
) {
  using namespace platform;
  RoutedInput result;
  const bool cancel_for_context = pilot_ != context.pilot ||
                                  (gesture_view_ && *gesture_view_ != context.active) ||
                                  (context.field_focused && !field_focused_);
  if (pilot_ != context.pilot) {
    pilot_ = context.pilot;
    context_menu_.reset();
    capture_.reset();
    auto_steer_capture_.reset();
    hud_control_capture_.reset();
    held_ = {};
  }
  result.active = context.active;
  result.selection = context.selection;
  if (!pointer_ && context.pointer_position && is_finite(*context.pointer_position))
    pointer_ = context.pointer_position;
  const bool usable_window = usable(context.logical) && usable(context.drawable);
  auto *map = context.presented_map;
  if (map && ((context.maneuver_map && map->subject != context.maneuver_map->subject()) ||
              !same_size(map->logical, context.logical) ||
              !same_size(map->viewport.drawable, context.drawable))) {
    map = nullptr;
    result.invalidate_map = true;
  }
  if (context.maneuver_map && !context.can_edit_maneuvers()) context.maneuver_map->close_editor();
  if (!map && context.maneuver_map) {
    context.maneuver_map->cancel_drag();
    context.maneuver_map->clear_hover();
    context.maneuver_map->cancel_editor_input();
  }
  const auto clear_pilot_input = [&] {
    held_ = {};
    result.pilot.clear();
    result.clear_pilot_input = true;
  };
  if (field_focused_ != context.field_focused) {
    clear_pilot_input();
    capture_.reset();
    hud_control_capture_.reset();
    field_focused_ = context.field_focused;
  }
  if (!usable_window || result.invalidate_map ||
      (!map && capture_ && capture_->view == ViewMode::map))
    capture_.reset();

  if (!map || field_focused_) context_menu_.reset();

  auto *widget = context.presented_auto_steer;
  if (widget && (!usable_window || context.field_focused || !widget->layout.interactive ||
                 (context.active == ViewMode::map && (!map || !map->viewport.covers_drawable())) ||
                 !same_size(widget->logical, context.logical) ||
                 !same_size(widget->layout.drawable, context.drawable)))
    widget = nullptr;
  // A spectator's widget still covers the map underneath it. Only the assigned
  // pilot can start or continue a gesture on the displayed craft.
  const bool can_steer =
      widget && pilot_ != world::CraftId::invalid && widget->layout.craft == pilot_;
  if (!can_steer || (auto_steer_capture_ && auto_steer_capture_->craft != pilot_))
    auto_steer_capture_.reset();

  auto *hud = context.presented_hud_controls;
  if (hud &&
      (!usable_window || context.field_focused || !same_size(hud->logical, context.logical) ||
       !same_size(hud->drawable, context.drawable) ||
       (context.active == ViewMode::map && (!map || !map->viewport.covers_drawable()))))
    hud = nullptr;
  const bool can_use_hud = hud && pilot_ != world::CraftId::invalid && hud->craft == pilot_;
  if (!can_use_hud || (hud_control_capture_ && hud_control_capture_->craft != pilot_))
    hud_control_capture_.reset();

  const auto invalidate_map = [&] {
    map = nullptr;
    widget = nullptr;
    hud = nullptr;
    capture_.reset();
    auto_steer_capture_.reset();
    hud_control_capture_.reset();
    context_menu_.reset();
    menu_captured_left_ = false;
    result.invalidate_map = true;
    if (context.maneuver_map) {
      context.maneuver_map->cancel_drag();
      context.maneuver_map->clear_hover();
      context.maneuver_map->cancel_editor_input();
    }
  };
  const auto view_at = [&](Vec2d pixels) -> std::optional<ViewMode> {
    if (!usable_window || result.invalidate_map || !pointer_inside_ ||
        !in_window(pixels, context.logical))
      return {};
    if (map && map->viewport.to_target(pixels, map->logical)) return ViewMode::map;
    if (map || result.active == ViewMode::flight) return ViewMode::flight;
    return {};
  };
  const auto widget_button = [&](Vec2d pixels) -> const AutoSteerButton * {
    if (!widget || result.active != context.active || view_at(pixels) != context.active)
      return nullptr;
    if (map && result.active == ViewMode::map && map->over_maneuver_editor(pixels)) return nullptr;
    const auto texels = widget->to_ui(pixels);
    const auto extent = widget->layout.grid.extent;
    if (!in_window(texels, extent)) return nullptr;
    const auto index = widget->layout.button_at(texels);
    return index ? &widget->layout.buttons[*index] : nullptr;
  };
  const auto hud_button = [&](Vec2d pixels) -> std::optional<HudControl> {
    if (!hud || result.active != context.active || view_at(pixels) != context.active) return {};
    if (map && result.active == ViewMode::map && map->over_maneuver_editor(pixels)) return {};
    return hud->button_at(pixels);
  };
  const auto aim = [&](Vec2d pixels) {
    auto direction = widget->to_ui(pixels) - widget->layout.center;
    if (!is_finite(direction)) return;
    if (direction == Vec2d{}) direction = {1.0, 0.0};
    result.commands.emplace_back(
        world::CraftCommand{world::AimAutoSteer{widget->layout.attitude_for(direction)}}
    );
  };
  const auto pointer_over_map = [&] {
    return window_focused_ && pointer_ && !auto_steer_capture_ && !hud_control_capture_ &&
           !widget_button(*pointer_) && !hud_button(*pointer_) &&
           view_at(*pointer_) == ViewMode::map &&
           !(result.active == ViewMode::map && map->over_maneuver_editor(*pointer_));
  };
  const auto hovered = [&]() -> std::optional<MapLabelId> {
    if (!pointer_over_map() || (capture_ && capture_->dragging)) return {};
    return map->label_at(*pointer_);
  };
  const auto menu_grid = map ? map_ui_grid(map->viewport) : std::nullopt;
  const auto menu_layout = [&](const ContextMenu &menu) -> std::optional<ContextMenuLayout> {
    if (!menu_grid || !map) return {};
    return menu.projected(map->viewport, map->projection, map->camera_position_meters)
        .layout(*menu_grid, map->labels);
  };
  const auto menu_row_at = [&](Vec2d pixels) -> std::optional<std::size_t> {
    if (!context_menu_) return {};
    const auto layout = menu_layout(context_menu_->menu);
    return layout ? layout->row_at(menu_grid->to_ui(map->to_drawable(pixels))) : std::nullopt;
  };
  const auto refresh_menu = [&] {
    if (context_menu_ && context_menu_->available) {
      for (auto &row : context_menu_->menu.rows)
        row.enabled = context_menu_->available(row.shortcut, context);
    }
  };
  const auto choose_menu_row = [&](std::size_t row) {
    auto &entry = context_menu_->menu.rows[row];
    if (!entry.enabled) return;
    if (context_menu_->invoke(entry.shortcut, context, result)) context_menu_.reset();
    else refresh_menu();
  };
  const auto open_menu = [&](OpenContextMenu menu) {
    if (!menu_layout(menu.menu)) return;
    context_menu_ = std::move(menu);
    refresh_menu();
  };
  const auto open_at = [&](Vec2d pointer) {
    if (field_focused_ || capture_ || !pointer_over_map()) return;
    const auto drawable_point = map->to_drawable(pointer);
    if (context.can_edit_maneuvers()) {
      if (const auto pick = context.maneuver_map->context_pick(
              *map, pointer, context.maneuvers->plan, *context.universe
          )) {
        const bool edit = std::holds_alternative<app::ManeuverId>(pick->action);
        const auto anchor = map->viewport.to_drawable_unclipped(pick->target_pixels);
        if (!anchor) return;
        open_menu(
            {{drawable_point - *anchor,
              {edit ? ContextMenuRow{"[N] Edit maneuver", input::maneuver_shortcut}
                    : ContextMenuRow{"[N] Add maneuver", input::maneuver_shortcut}},
              {},
              map->camera_position_meters + map->projection.unproject(pick->target_pixels)},
             [pick = *pick](InputKey, const InputRouteContext &route, RoutedInput &) {
               return route.can_edit_maneuvers() && route.maneuver_map->invoke_context_action(
                                                        pick, *route.maneuvers, *route.universe
                                                    );
             },
             [pick = *pick](InputKey, const InputRouteContext &route) {
               return route.can_edit_maneuvers() && route.maneuver_map->context_action_available(
                                                        pick, route.maneuvers->plan, *route.universe
                                                    );
             }}
        );
        return;
      }
    }
    auto label = hovered();
    const bool hit_disc = !label;
    if (hit_disc) {
      const auto *body = map->body_at(pointer);
      if (!body) return;
      label = *body;
    }
    const auto *object = std::get_if<Focus>(&*label);
    if (!object) return;
    const auto anchor = context_menu_label_anchor(map->labels, *label);
    if (!anchor) return;
    ContextMenu menu{drawable_point - *anchor, {}, *label};
    for (const auto &action : label_actions) {
      if (hit_disc && !action.on_body_disc) continue;
      if (action.shortcut == InputKey::p && !can_select_pilot(*object, context)) continue;
      menu.rows.push_back(
          {std::string{action.menu_text(*object, result.selection)}, action.shortcut}
      );
    }
    open_menu(
        {std::move(menu),
         [object = *object](InputKey key, const InputRouteContext &route, RoutedInput &input) {
           const auto *action = find_label_action(key);
           if (!action) return false;
           action->invoke(object, route, input);
           return true;
         }}
    );
  };
  const auto camera = [&](ViewMode view, CameraInput input) {
    if (view == ViewMode::flight) {
      result.camera.push_back({view, input, context.logical, context.drawable});
    } else if (map) {
      const auto pixels = map->viewport.delta_to_target({input.pan_x, input.pan_y}, map->logical);
      if (!pixels) return;
      const auto target = map->viewport.target;
      // undo the viewport's fit scale around the projection center
      const double scale = map->viewport.projection_scale;
      input.pan_x = pixels->x / scale;
      input.pan_y = pixels->y / scale;
      if (input.zoom_pivot) {
        const auto pivot = map->viewport.to_target(*input.zoom_pivot, map->logical);
        if (!pivot) return;
        const Vec2d center{target.width * 0.5, target.height * 0.5};
        input.zoom_pivot = center + (*pivot - center) / scale;
      }
      result.camera.push_back({view, input, target, target});
    }
  };

  const auto update_aim = [&] {
    if (!aiming_ || !pointer_ || !context.pilot_pixels || !usable_window || !is_finite(*pointer_) ||
        !is_finite(*context.pilot_pixels) || !std::isfinite(context.camera_orientation_rad))
      return;
    const auto direction =
        drawable_pixels(*pointer_, context.logical, context.drawable) - *context.pilot_pixels;
    if (!is_finite(direction) || direction == Vec2d{}) return;
    const OrthographicProjection projection{context.drawable, 1, context.camera_orientation_rad};
    const auto aim = projection.unproject_direction(direction);
    const double bearing = std::atan2(aim.y, aim.x) - std::numbers::pi / 2;
    const bool changed = !aim_direction_ || *aim_direction_ != bearing;
    if (!aim_direction_) result.auto_steer_aim.emplace_back(BeginAutoSteerAim{bearing});
    else if (changed) result.auto_steer_aim.emplace_back(SetAutoSteerAimDirection{bearing});
    if (aiming_ && !aim_started_) {
      result.commands.emplace_back(world::CraftCommand{world::BeginAutoSteerAim{bearing}});
      aim_started_ = true;
    } else if (aiming_ && changed) {
      result.commands.emplace_back(world::CraftCommand{world::AimAutoSteer{bearing}});
    }
    aim_direction_ = bearing;
  };
  const auto dispatch_gestures = [&](const std::vector<input::GestureEvent> &gesture_events) {
    for (const auto &gesture : gesture_events) {
      if (input::binding(gesture.key) != input::Action::toggle_auto_steer) continue;
      switch (gesture.kind) {
      case input::GestureKind::pressed:
        result.auto_steer_aim.emplace_back(ShowAutoSteerAim{});
        aim_direction_.reset();
        break;
      case input::GestureKind::tap:
        result.auto_steer_aim.emplace_back(CancelAutoSteerAim{});
        aim_direction_.reset();
        auto_steer_capture_.reset();
        if (pilot_ != world::CraftId::invalid)
          result.commands.emplace_back(world::CraftCommand{world::ToggleAutoSteer{}});
        break;
      case input::GestureKind::hold_started:
        aiming_ = true;
        auto_steer_capture_.reset();
        capture_.reset();
        update_aim();
        break;
      case input::GestureKind::hold_released:
        update_aim();
        if (aim_direction_ && pilot_ != world::CraftId::invalid) {
          const world::CommitAutoSteerAim action{*aim_direction_};
          result.commands.emplace_back(world::CraftCommand{action});
          result.auto_steer_aim.emplace_back(action);
        } else if (aiming_) result.auto_steer_aim.emplace_back(CancelAutoSteerAim{});
        aiming_ = false;
        aim_started_ = false;
        aim_direction_.reset();
        break;
      case input::GestureKind::cancelled:
        result.auto_steer_aim.emplace_back(CancelAutoSteerAim{});
        if (aim_started_)
          result.commands.emplace_back(world::CraftCommand{world::CancelAutoSteerAim{}});
        aiming_ = false;
        aim_started_ = false;
        aim_direction_.reset();
        break;
      }
    }
  };
  const auto cancel_gesture = [&] {
    std::vector<input::GestureEvent> gesture_events;
    gestures_.cancel(gesture_events);
    dispatch_gestures(gesture_events);
    gesture_captured_ = false;
    gesture_view_.reset();
  };
  if (cancel_for_context || (context.maneuver_map && context.maneuver_map->typing()))
    cancel_gesture();
  std::vector<input::GestureEvent> elapsed_gestures;
  gestures_.advance(context.real_elapsed, elapsed_gestures);
  dispatch_gestures(elapsed_gestures);
  update_aim();

  refresh_menu();
  for (const auto &event : events) {
    if (const auto *window = std::get_if<WindowInput>(&event)) {
      switch (*window) {
      case WindowInput::mouse_enter: pointer_inside_ = true; break;
      case WindowInput::mouse_leave:
        pointer_inside_ = false;
        pointer_.reset();
        if (context.maneuver_map) context.maneuver_map->clear_hover();
        break;
      case WindowInput::focus_gained: window_focused_ = true; break;
      case WindowInput::focus_lost:
        cancel_gesture();
        window_focused_ = false;
        result.switch_to.reset();
        clear_pilot_input();
        pointer_.reset();
        invalidate_map();
        break;
      case WindowInput::resized:
        cancel_gesture();
        invalidate_map();
        break;
      }
      continue;
    }
    if (!window_focused_) continue;

    if (const auto *key = std::get_if<KeyInput>(&event)) {
      if (gesture_captured_ && input::binding(key->key) == input::Action::pause && key->pressed &&
          !key->repeat) {
        cancel_gesture();
        continue;
      }
      if (gesture_captured_ && input::binding(key->key) == input::Action::toggle_auto_steer) {
        std::vector<input::GestureEvent> gesture_events;
        gestures_.key(*key, false, gesture_events);
        dispatch_gestures(gesture_events);
        if (!key->pressed && !key->repeat) {
          gesture_captured_ = false;
          gesture_view_.reset();
        }
        continue;
      }
    }
    if (gesture_captured_) {
      if (const auto *edge = std::get_if<PointerEdge>(&event)) {
        pointer_ = edge->pixels;
        if (edge->button == PointerButton::right && edge->pressed) {
          cancel_gesture();
          continue;
        }
        if (aiming_) {
          update_aim();
          continue;
        }
      }
      if (const auto *motion = std::get_if<PointerMotion>(&event)) {
        if (is_finite(motion->pixels)) {
          pointer_ = motion->pixels;
          std::vector<input::GestureEvent> gesture_events;
          gestures_.pointer(*pointer_, gesture_events);
          dispatch_gestures(gesture_events);
          update_aim();
        }
        if (aiming_) continue;
      }
    }

    if (const auto *key = std::get_if<KeyInput>(&event)) {
      if (context_menu_ && key->pressed && !key->repeat) {
        if (key->key == InputKey::escape) {
          context_menu_.reset();
          continue;
        }
        const auto &rows = context_menu_->menu.rows;
        const auto row = std::ranges::find(rows, key->key, &ContextMenuRow::shortcut);
        if (row != rows.end()) {
          choose_menu_row(static_cast<std::size_t>(row - rows.begin()));
          continue;
        }
        if (input::binding(key->key) == input::Action::refocus_craft) continue;
      }
    }
    if (const auto *edge = std::get_if<PointerEdge>(&event)) {
      pointer_ = edge->pixels;
      const bool left = edge->button == PointerButton::left;
      const auto row = menu_row_at(edge->pixels);
      if (left && !edge->pressed && menu_captured_left_) {
        menu_captured_left_ = false;
        if (context_menu_ && row && row == context_menu_->pressed_row) choose_menu_row(*row);
        if (context_menu_) context_menu_->pressed_row.reset();
        continue;
      }
      if (edge->pressed && row) {
        if (left) {
          context_menu_->pressed_row = row;
          menu_captured_left_ = true;
        }
        continue;
      }
      if (edge->pressed && !left) {
        context_menu_.reset();
        if (edge->button == PointerButton::right) {
          open_at(edge->pixels);
          if (context_menu_) continue;
        }
      }
      if (left && !edge->pressed &&
          (!capture_ || (!capture_->dragging &&
                         (edge->pixels - capture_->start).length() < drag_threshold_pixels)))
        context_menu_.reset();
    }

    if (context.can_edit_maneuvers() && !field_focused_ && !capture_ && !auto_steer_capture_ &&
        !hud_control_capture_) {
      if (const auto *motion = std::get_if<PointerMotion>(&event);
          motion && is_finite(motion->pixels))
        pointer_ = motion->pixels;
      if (const auto *edge = std::get_if<PointerEdge>(&event)) pointer_ = edge->pixels;
      if (const auto *wheel = std::get_if<PointerWheel>(&event)) pointer_ = wheel->pixels;
      const bool over_maneuver_map = pointer_over_map();
      const bool accessible = map && (map->viewport.covers_drawable() || over_maneuver_map);
      if (context.maneuver_map->route(
              event,
              map,
              over_maneuver_map ? pointer_ : std::nullopt,
              accessible,
              *context.maneuvers,
              *context.universe,
              map && result.active == ViewMode::map && map->viewport.covers_drawable()
          )) {
        if (context.maneuver_map->typing()) {
          cancel_gesture();
          clear_pilot_input();
        }
        continue;
      }
    }

    if (const auto *key = std::get_if<KeyInput>(&event)) {
      if (field_focused_) {
        result.field.emplace_back(*key);
      } else {
        // Resolve the surface this key addresses once: the hovered view, else the active view.
        // Per-action routing (see input::routing) decides whether to honor or block that target.
        const auto camera_view = pointer_over_map() ? ViewMode::map : result.active;
        if (context.tonemap_preview && key->pressed && !key->repeat) {
          if (const auto action = tonemap_action(key->key)) {
            result.tonemap.push_back({camera_view, *action});
            continue;
          }
        }
        const auto binding = input::binding(key->key);
        const auto *action = key->pressed && !key->repeat ? find_label_action(key->key) : nullptr;
        if (action && map && (map->viewport.covers_drawable() || pointer_over_map())) {
          const auto label = hovered();
          const Focus *object = label ? std::get_if<Focus>(&*label) : nullptr;
          if (!label && action->on_body_disc && pointer_over_map() &&
              (!capture_ || !capture_->dragging))
            object = map->body_at(*pointer_);
          if (!label && !object) {
            for (auto it = result.selection.pinned.rbegin(); it != result.selection.pinned.rend();
                 ++it) {
              object = std::get_if<Focus>(&*it);
              if (object) break;
            }
          }
          if (object) {
            action->invoke(*object, context, result);
            continue;
          }
        }
        // The resolved target gates view-scoped actions: a map-only key does nothing when
        // flight is targeted, a flight-only key nothing when the map is. No fallback to the
        // other surface, so an action never runs invisibly where it was not aimed.
        if (key->pressed && !key->repeat) {
          switch (input::routing(binding)) {
          case input::Routing::map_only:
            if (camera_view != ViewMode::map) continue;
            break;
          case input::Routing::flight_only:
            if (camera_view != ViewMode::flight) continue;
            break;
          case input::Routing::view_targeted:
          case input::Routing::global: break;
          }
        }
        if (binding == input::Action::refocus_craft) {
          if (key->pressed && !key->repeat && pilot_ != world::CraftId::invalid)
            result.camera.push_back(
                {camera_view, {}, context.logical, context.drawable, Focus{pilot_}, true}
            );
          continue;
        }
        if (binding == input::Action::toggle_auto_steer) {
          if (pilot_ != world::CraftId::invalid) {
            std::vector<input::GestureEvent> gesture_events;
            gestures_.key(*key, false, gesture_events, pointer_);
            if (key->pressed && !key->repeat) {
              gesture_captured_ = true;
              gesture_view_ = result.active;
            }
            dispatch_gestures(gesture_events);
          }
          continue;
        }
        if ((binding == input::Action::next_craft || binding == input::Action::previous_craft) &&
            key->pressed && !key->repeat && context.universe && pilot_ != world::CraftId::invalid) {
          const auto ids = context.universe->craft_ids();
          const auto current = std::ranges::find(ids, result.switch_to.value_or(pilot_));
          if (current != ids.end() && ids.size() > 1) {
            const auto index = static_cast<std::size_t>(current - ids.begin());
            const auto offset = binding == input::Action::next_craft ? 1 : ids.size() - 1;
            result.switch_to = ids[(index + offset) % ids.size()];
            cancel_gesture();
            context_menu_.reset();
          }
          continue;
        }
        if (binding == input::Action::toggle_map && key->pressed && !key->repeat)
          context_menu_.reset();
        game_key(*key, camera_view, result);
        if (result.active != context.active) {
          cancel_gesture();
          widget = nullptr;
          hud = nullptr;
          auto_steer_capture_.reset();
          hud_control_capture_.reset();
          if (context.maneuver_map) {
            context.maneuver_map->cancel_drag();
            context.maneuver_map->cancel_editor_input();
          }
        }
      }
    } else if (const auto *text = std::get_if<TextInput>(&event)) {
      if (field_focused_) result.field.emplace_back(*text);
    } else if (const auto *wheel = std::get_if<PointerWheel>(&event)) {
      pointer_ = wheel->pixels;
      const auto view = view_at(wheel->pixels);
      if (view && !hud_button(wheel->pixels) &&
          (*view != ViewMode::map || !widget_button(wheel->pixels)) && std::isfinite(wheel->steps))
        camera(*view, {.zoom = wheel->steps, .zoom_pivot = wheel->pixels});
    } else if (const auto *edge = std::get_if<PointerEdge>(&event)) {
      pointer_ = edge->pixels;
      if (edge->button != PointerButton::left) continue;
      if (edge->pressed) {
        if (const auto button = hud_button(edge->pixels)) {
          capture_.reset();
          if (can_use_hud) hud_control_capture_ = HudControlCapture{pilot_, *button, edge->pixels};
        } else if (const auto *button = widget_button(edge->pixels)) {
          capture_.reset();
          if (can_steer) auto_steer_capture_ = AutoSteerCapture{pilot_, button->mode, edge->pixels};
        } else if (const auto view = view_at(edge->pixels)) {
          capture_ = Capture{*view, edge->pixels, edge->pixels};
        }
      } else if (hud_control_capture_) {
        const auto capture = *hud_control_capture_;
        hud_control_capture_.reset();
        if (!capture.dragging && (edge->pixels - capture.start).length() < drag_threshold_pixels &&
            hud_button(edge->pixels) == capture.control) {
          if (capture.control == HudControl::auto_steer)
            result.commands.emplace_back(world::CraftCommand{world::ToggleAutoSteer{}});
          else if (capture.control == HudControl::altitude_reference)
            result.commands.emplace_back(world::CraftCommand{world::ToggleAltitudeReference{}});
          else result.commands.emplace_back(world::CraftCommand{world::ToggleVelocityReference{}});
        }
      } else if (auto_steer_capture_) {
        const auto capture = *auto_steer_capture_;
        auto_steer_capture_.reset();
        if (capture.mode == craft::AutoSteerMode::manual) {
          if (capture.dragging || (edge->pixels - capture.start).length() >= drag_threshold_pixels)
            aim(edge->pixels);
        } else if (
            !capture.dragging && (edge->pixels - capture.start).length() < drag_threshold_pixels
        ) {
          if (const auto *button = widget_button(edge->pixels);
              button && button->mode == capture.mode)
            result.commands.emplace_back(
                world::CraftCommand{world::SelectAutoSteerHold{
                    button->mode, widget->layout.attitude_for(button->direction)
                }}
            );
        }
      } else if (capture_) {
        const auto view = capture_->view;
        if (!capture_->dragging &&
            (edge->pixels - capture_->start).length() < drag_threshold_pixels &&
            view_at(edge->pixels) == view) {
          if (view == ViewMode::map) {
            const auto object = hovered();
            if (object) {
              auto &pinned = result.selection.pinned;
              const auto key = pin_id(*object);
              const auto existing = std::ranges::find(pinned, key);
              if (existing == pinned.end()) pinned.push_back(key);
              else pinned.erase(existing);
              capture_.reset();
              continue;
            }
          }
          const auto position = view == ViewMode::map ? map->pick(edge->pixels) : std::nullopt;
          result.picks.push_back({view, edge->pixels, position});
        }
        capture_.reset();
      }
    } else if (const auto *motion = std::get_if<PointerMotion>(&event)) {
      if (!is_finite(motion->pixels)) continue;
      pointer_ = motion->pixels;
      if (hud_control_capture_) {
        hud_control_capture_->dragging |=
            (motion->pixels - hud_control_capture_->start).length() >= drag_threshold_pixels;
        continue;
      }
      if (auto_steer_capture_) {
        auto &capture = *auto_steer_capture_;
        capture.dragging |= (motion->pixels - capture.start).length() >= drag_threshold_pixels;
        if (capture.dragging && capture.mode == craft::AutoSteerMode::manual) aim(motion->pixels);
        continue;
      }
      if (!capture_) continue;
      if (!capture_->dragging) {
        if ((motion->pixels - capture_->start).length() < drag_threshold_pixels) continue;
        capture_->dragging = true;
      }
      const auto delta = motion->pixels - capture_->last;
      camera(capture_->view, {.pan_x = delta.x, .pan_y = delta.y});
      capture_->last = motion->pixels;
    }
  }

  if (std::ranges::any_of(result.camera, [](const CameraGesture &gesture) {
        return gesture.focus && !gesture.preserve_span;
      })) {
    std::erase_if(result.camera, [](const CameraGesture &gesture) {
      return gesture.focus && gesture.preserve_span;
    });
  }
  if (result.switch_to) cancel_gesture();
  result.auto_steer_dragging = auto_steer_capture_ && auto_steer_capture_->dragging &&
                               auto_steer_capture_->mode == craft::AutoSteerMode::manual;
  if (result.auto_steer_dragging) {
    result.auto_steer_hovered = craft::AutoSteerMode::manual;
  } else if (can_steer && window_focused_ && pointer_ && !capture_) {
    if (const auto *button = widget_button(*pointer_)) result.auto_steer_hovered = button->mode;
  }
  if (can_use_hud && window_focused_ && pointer_ && !capture_ && !auto_steer_capture_)
    result.hud_control_hovered = hud_button(*pointer_);
  result.selection.hovered = hovered();
  if (result.active == ViewMode::map || !map) {
    inset_hovered_ = false;
  } else if (
      context_menu_ || (capture_ && capture_->view == ViewMode::map) ||
      (context.maneuver_map && context.maneuver_map->dragging())
  ) {
    inset_hovered_ = true;
  } else if (!pointer_over_map()) {
    inset_hovered_ = false;
  } else if (!inset_hovered_) {
    // Enter through the resting inset, then keep the revealed area interactive.
    const auto resting = MapPresentation{}.viewport(context.drawable);
    inset_hovered_ = resting && resting->to_target(*pointer_, context.logical).has_value();
  }
  result.inset_hovered = inset_hovered_;
  if (context_menu_) result.context_menu = context_menu_->menu;
  if (pilot_ != world::CraftId::invalid) {
    result.pilot.emplace_back(
        input::SetThrottleRate{static_cast<double>(held_.throttle_up) - held_.throttle_down}
    );
    result.pilot.emplace_back(
        input::SetSteering{static_cast<double>(held_.steer_ccw) - held_.steer_cw}
    );
  }
  return result;
}

} // namespace flop::view
