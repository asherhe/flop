#pragma once

#include "flop/platform/input_event.hpp"

namespace flop::input {

// default keyboard bindings. the focused widget or menu can consume a key first
enum class Action {
  none,
  throttle_up,
  throttle_down,
  steer_ccw,
  steer_cw,
  full_throttle,
  cut_throttle,
  stage,
  toggle_auto_steer,
  toggle_map,
  refocus_craft,
  cycle_view,
  previous_craft,
  next_craft,
  warp_down,
  warp_up,
  cancel_warp,
  pause,
  maneuver
};

inline constexpr auto maneuver_shortcut = platform::InputKey::n;

// Which surface an action addresses, resolved after the pointer picks a target view.
// - global: craft control and world commands; execute regardless of hover.
// - view_targeted: act on the hovered view, or the active view when not hovering a view;
//   block when the target view cannot honor the command rather than falling back.
// - map_only: execute only when the map is the target (hovered inset or active map); otherwise
// block.
// - flight_only: execute only when flight is the target; block when the map is targeted.
enum class Routing { global, view_targeted, map_only, flight_only };

[[nodiscard]] constexpr Routing routing(Action action) {
  switch (action) {
  case Action::refocus_craft:
  case Action::cycle_view: return Routing::view_targeted;
  case Action::maneuver: return Routing::map_only;
  case Action::none:
  case Action::throttle_up:
  case Action::throttle_down:
  case Action::steer_ccw:
  case Action::steer_cw:
  case Action::full_throttle:
  case Action::stage:
  case Action::cut_throttle:
  case Action::toggle_auto_steer:
  case Action::toggle_map:
  case Action::previous_craft:
  case Action::next_craft:
  case Action::warp_down:
  case Action::warp_up:
  case Action::cancel_warp:
  case Action::pause: return Routing::global;
  }
  return Routing::global;
}

[[nodiscard]] constexpr Action binding(platform::InputKey key) {
  using platform::InputKey;
  switch (key) {
  case InputKey::w: return Action::throttle_up;
  case InputKey::s: return Action::throttle_down;
  case InputKey::a: return Action::steer_ccw;
  case InputKey::d: return Action::steer_cw;
  case InputKey::z: return Action::full_throttle;
  case InputKey::space: return Action::stage;
  case InputKey::x: return Action::cut_throttle;
  case InputKey::e: return Action::toggle_auto_steer;
  case InputKey::m: return Action::toggle_map;
  case InputKey::f: return Action::refocus_craft;
  case InputKey::v: return Action::cycle_view;
  case InputKey::left_bracket: return Action::previous_craft;
  case InputKey::right_bracket: return Action::next_craft;
  case InputKey::comma: return Action::warp_down;
  case InputKey::period: return Action::warp_up;
  case InputKey::slash: return Action::cancel_warp;
  case InputKey::escape: return Action::pause;
  case maneuver_shortcut: return Action::maneuver;
  default: return Action::none;
  }
}
} // namespace flop::input
