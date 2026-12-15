#include "flop/input/pilot_controller.hpp"

#include <variant>

#include "flop/world/universe.hpp"

namespace flop::input {

namespace {
// The throttle rate axis advances the persistent throttle by this fraction per second of held
// input, resolved once per nominal step.
constexpr double THROTTLE_PER_SEC = 0.3;
} // namespace

void PilotController::assign(world::Universe &universe, world::CraftId craft) {
  if (craft_ == craft) return;
  release(universe);
  if (craft == world::CraftId::invalid) return;
  if (auto *existing = universe.control(universe.session_for_craft(craft))) {
    existing->set_attached(true);
    session_ = existing->id();
  } else if (const auto opened = universe.open_control(craft)) {
    session_ = *opened;
  } else {
    return; // uncontrollable craft: no session
  }
  craft_ = craft;
}

void PilotController::release(world::Universe &universe) {
  if (auto *session = universe.control(session_)) session->set_attached(false);
  session_ = world::ControlSessionId::invalid;
  craft_ = world::CraftId::invalid;
  throttle_rate_ = 0;
  steering_ = 0;
  pending_throttle_set_.reset();
}

void PilotController::apply(const PilotAction &action) noexcept {
  std::visit(
      [&](const auto &value) {
        using T = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<T, SetThrottle>) pending_throttle_set_ = value.value;
        else if constexpr (std::is_same_v<T, SetThrottleRate>) throttle_rate_ = value.rate;
        else steering_ = value.value;
      },
      action
  );
}

world::HeldInput PilotController::sample() noexcept {
  world::HeldInput held{
      pending_throttle_set_, throttle_rate_ * THROTTLE_PER_SEC * world::NOMINAL_STEP_SEC, steering_
  };
  // The absolute set is a one-frame pulse: hand it to the session once, then stop re-sending it.
  pending_throttle_set_.reset();
  return held;
}

} // namespace flop::input
