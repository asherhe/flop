#pragma once

#include "flop/platform/frame_input.hpp"

union SDL_Event;

namespace flop::platform {

// translate SDL events into platform-neutral input in event order
class InputMapper {
public:
  // fold one SDL event into the in-progress frame
  void handle_event(const SDL_Event &event);

  [[nodiscard]] FrameInput take_frame();

private:
  FrameInput frame_;
};

} // namespace flop::platform
