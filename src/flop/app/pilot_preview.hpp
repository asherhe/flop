#pragma once

#include "flop/world/control_session.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::app {

// One attached pilot's resolved held input for a craft, used to preview whether that craft would
// actuate (and so limit warp) before a step runs.
struct PilotPreview {
  world::CraftId craft;
  world::HeldInput held;
};

} // namespace flop::app
