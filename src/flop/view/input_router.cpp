#include "flop/view/input_router.hpp"

#include <algorithm>
#include <cmath>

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

} // namespace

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

void InputRouter::game_key(const platform::KeyInput &key, RoutedInput &result) {
  using platform::InputKey;
  if (key.repeat) return;
  switch (key.key) {
  case InputKey::left_shift: held_.throttle_up = key.pressed; return;
  case InputKey::left_ctrl: held_.throttle_down = key.pressed; return;
  case InputKey::a: held_.steer_ccw = key.pressed; return;
  case InputKey::d: held_.steer_cw = key.pressed; return;
  default: break;
  }
  if (!key.pressed) return;
  switch (key.key) {
  case InputKey::m:
    result.active = result.active == ViewMode::flight ? ViewMode::map : ViewMode::flight;
    break;
  case InputKey::x: result.commands.emplace_back(world::ControlManager::SetThrottle{0.0}); break;
  case InputKey::z: result.commands.emplace_back(world::ControlManager::SetThrottle{1.0}); break;
  case InputKey::comma: --result.scheduler.warp_steps; break;
  case InputKey::period: ++result.scheduler.warp_steps; break;
  case InputKey::slash: result.scheduler.warp_cancel = true; break;
  case InputKey::escape: result.scheduler.toggle_pause = true; break;
  case InputKey::o: ++result.scheduler.single_steps; break;
  default: break;
  }
}

RoutedInput InputRouter::route(
    std::span<const platform::InputEvent> events, const InputRouteContext &context
) {
  using namespace platform;
  RoutedInput result;
  result.active = context.active;
  const bool usable_window = usable(context.logical) && usable(context.drawable);
  auto *map = context.presented_map;
  if (map && (!same_size(map->logical, context.logical) ||
              !same_size(map->viewport.drawable, context.drawable))) {
    map = nullptr;
    result.invalidate_map = true;
  }
  if (previous_view_ && *previous_view_ != result.active) {
    capture_.reset();
    map = nullptr;
    result.invalidate_map = true;
  }
  if (field_focused_ != context.field_focused) {
    held_ = {};
    capture_.reset();
    field_focused_ = context.field_focused;
  }
  if (!usable_window || (result.active == ViewMode::map && !map)) capture_.reset();

  const auto invalidate_map = [&] {
    map = nullptr;
    capture_.reset();
    result.invalidate_map = true;
  };
  const auto over_view = [&](Vec2d pixels) {
    return usable_window && in_window(pixels, context.logical) &&
           (result.active == ViewMode::flight ||
            (map && map->viewport.to_target(pixels, map->logical)));
  };
  const auto camera = [&](Vec2d delta, double zoom) {
    if (result.active == ViewMode::flight) {
      result.camera.push_back(
          {ViewMode::flight, {delta.x, delta.y, zoom}, context.logical, context.drawable}
      );
    } else if (map) {
      const auto pixels = map->viewport.delta_to_target(delta, map->logical);
      if (!pixels) return;
      const auto target = map->viewport.target;
      result.camera.push_back({ViewMode::map, {pixels->x, pixels->y, zoom}, target, target});
    }
  };

  for (const auto &event : events) {
    if (const auto *window = std::get_if<WindowInput>(&event)) {
      switch (*window) {
      case WindowInput::mouse_enter: pointer_inside_ = true; break;
      case WindowInput::mouse_leave: pointer_inside_ = false; break;
      case WindowInput::focus_gained: window_focused_ = true; break;
      case WindowInput::focus_lost:
        window_focused_ = false;
        held_ = {};
        invalidate_map();
        break;
      case WindowInput::resized: invalidate_map(); break;
      }
      continue;
    }
    if (!window_focused_) continue;

    if (const auto *key = std::get_if<KeyInput>(&event)) {
      if (field_focused_) {
        result.field.emplace_back(*key);
      } else {
        if (context.tonemap_preview && key->pressed && !key->repeat) {
          if (const auto action = tonemap_action(key->key)) {
            result.tonemap.push_back({result.active, *action});
            continue;
          }
        }
        const auto before = result.active;
        game_key(*key, result);
        if (result.active != before) invalidate_map();
      }
    } else if (const auto *text = std::get_if<TextInput>(&event)) {
      if (field_focused_) result.field.emplace_back(*text);
    } else if (const auto *wheel = std::get_if<PointerWheel>(&event)) {
      if (pointer_inside_ && over_view(wheel->pixels) && std::isfinite(wheel->steps))
        camera({}, wheel->steps);
    } else if (const auto *edge = std::get_if<PointerEdge>(&event)) {
      if (edge->button != PointerButton::left) continue;
      if (edge->pressed) {
        if (pointer_inside_ && over_view(edge->pixels))
          capture_ = Capture{edge->pixels, edge->pixels};
      } else if (capture_) {
        if (!capture_->dragging &&
            (edge->pixels - capture_->start).length() < drag_threshold_pixels && pointer_inside_ &&
            over_view(edge->pixels)) {
          const auto position =
              result.active == ViewMode::map ? map->pick(edge->pixels) : std::nullopt;
          result.picks.push_back({result.active, edge->pixels, position});
        }
        capture_.reset();
      }
    } else if (const auto *motion = std::get_if<PointerMotion>(&event); motion && capture_) {
      if (!is_finite(motion->pixels)) continue;
      if (!capture_->dragging) {
        if ((motion->pixels - capture_->start).length() < drag_threshold_pixels) continue;
        capture_->dragging = true;
      }
      camera(motion->pixels - capture_->last, 0);
      capture_->last = motion->pixels;
    }
  }

  result.pilot = {
      static_cast<double>(held_.throttle_up) - held_.throttle_down,
      static_cast<double>(held_.steer_ccw) - held_.steer_cw,
  };
  previous_view_ = result.active;
  return result;
}

} // namespace flop::view
