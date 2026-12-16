#include "flop/input/pilot_controller.hpp"

#include <variant>

#include "flop/world/universe.hpp"

namespace flop::input {

namespace {
// The throttle rate axis advances the persistent throttle by this fraction per second of held
// input, resolved once per nominal step.
constexpr double THROTTLE_PER_SEC = 0.3;
} // namespace

bool PilotController::assign(world::Universe &universe, world::CraftId craft) {
  if (craft == world::CraftId::invalid) return false;
  if (craft_ == craft) return true;

  auto next = universe.session_for_craft(craft);
  if (next == world::ControlSessionId::invalid) {
    const auto opened = universe.open_control(craft);
    if (!opened) return false;
    next = *opened;
  }

  release(universe);
  universe.control(next)->set_attached(true);
  session_ = next;
  craft_ = craft;
  return true;
}

void PilotController::release(world::Universe &universe) {
  if (auto *session = universe.control(session_)) session->set_attached(false);
  session_ = world::ControlSessionId::invalid;
  craft_ = world::CraftId::invalid;
  clear_input();
}

void PilotController::clear_input() noexcept {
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
