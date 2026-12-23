#pragma once

#include <cstdint>
#include <string>
#include <variant>

#include "flop/math/vec2.hpp"

namespace flop::platform {

enum class InputKey : std::uint8_t {
  left_shift,
  left_ctrl,
  a,
  d,
  e,
  f,
  g,
  m,
  n,
  p,
  s,
  t,
  v,
  w,
  x,
  z,
  comma,
  period,
  slash,
  left_bracket,
  right_bracket,
  backslash,
  escape,
  enter,
  tab,
  backspace,
  space,
  delete_key,
  left,
  right,
  up,
  down,
  home,
  end
};

struct KeyInput {
  InputKey key;
  bool pressed;
  bool repeat{};
};

struct TextInput {
  std::string text;
};

struct PointerMotion {
  Vec2d pixels;
  Vec2d delta;
};

enum class PointerButton : std::uint8_t { left, middle, right };

struct PointerEdge {
  PointerButton button;
  Vec2d pixels;
  bool pressed;
};

struct PointerWheel {
  Vec2d pixels;
  double steps;
};

enum class WindowInput : std::uint8_t {
  mouse_enter,
  mouse_leave,
  focus_gained,
  focus_lost,
  resized
};

using InputEvent =
    std::variant<KeyInput, TextInput, PointerMotion, PointerEdge, PointerWheel, WindowInput>;

} // namespace flop::platform
