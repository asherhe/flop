#include "flop/input/pilot_controller.hpp"

namespace flop::input {

void PilotController::assign(world::CommandRouter &router, world::CraftId craft) {
  if (craft_ == craft) return;
  release(router);
  craft_ = craft;
}

void PilotController::release(world::CommandRouter &router) {
  if (craft_ != world::CraftId::invalid) router.release_steering(craft_);
  held_ = {};
}

world::PilotSample PilotController::sample(double real_dt_sec) const {
  constexpr double THROTTLE_PER_SEC = 0.3;
  return {craft_, held_.throttle_rate * THROTTLE_PER_SEC * real_dt_sec, held_.steering};
}
} // namespace flop::input
