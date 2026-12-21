#pragma once

#include <optional>
#include <vector>

#include "flop/platform/input_event.hpp"

namespace flop::platform {

// camera movement requested this frame, in screen units
struct CameraInput {
  // drag delta in logical pixels
  double pan_x{0.0};
  double pan_y{0.0};
  // zoom is a signed scroll wheel amount
  double zoom{0.0};
  // pivot position in logical pixels, defaulting to the viewport center
  std::optional<Vec2d> zoom_pivot{};
};

// ordered platform events gathered for one frame
struct FrameInput {
  std::vector<InputEvent> events;
  std::optional<Vec2d> pointer;
  bool quit{false};
};

} // namespace flop::platform
