#pragma once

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
};

// ordered platform events gathered for one frame
struct FrameInput {
  std::vector<InputEvent> events;
  bool quit{false};
};

} // namespace flop::platform
