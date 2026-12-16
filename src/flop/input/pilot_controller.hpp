#pragma once

#include <optional>

#include "flop/input/pilot_action.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {
class Universe;
}

namespace flop::input {

// One per control source. A controller with memory: it latches held piloting axes (throttle
// rate, steering level) and a one-shot absolute throttle set, and translates them into a
// world::HeldInput for one universe step. It holds a control session, not a craft, and keeps no
// mirror of the craft's throttle; the rate stays a rate until the universe resolves it against
// the craft's current throttle.
class PilotController {
public:
  PilotController() = default;

  [[nodiscard]] world::ControlSessionId session() const noexcept { return session_; }
  [[nodiscard]] world::CraftId craft() const noexcept { return craft_; }

  // Attach to the destination craft, opening or reusing its session. Detaches the current one.
  [[nodiscard]] bool assign(world::Universe &universe, world::CraftId craft);
  // Detach the current session and clear latched input.
  void release(world::Universe &universe);

  // Clear the controller's axes and pending throttle pulse.
  void clear_input() noexcept;
  // Latch one resolved pilot action.
  void apply(const PilotAction &action) noexcept;
  // Produce the held input for the next step from the latched intentions.
  [[nodiscard]] world::HeldInput sample() noexcept;

private:
  world::ControlSessionId session_{world::ControlSessionId::invalid};
  world::CraftId craft_{world::CraftId::invalid};
  double throttle_rate_{};
  double steering_{};
  std::optional<double> pending_throttle_set_;
};

} // namespace flop::input
