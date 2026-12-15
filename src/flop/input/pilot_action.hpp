#pragma once

#include <variant>

namespace flop::input {

// A pilot action is a contextually resolved intention from raw input, before any
// effect is computed. These are distinct from world::CraftCommand: an action states
// what the pilot means (full throttle, throttle up, steer left), while the receiver
// decides the resulting craft state. The throttle axis (W/S) resolves to a rate; the
// full/cut keys (Z/X) resolve to an absolute set; the steering axis (A/D) to a level.

struct SetThrottle {
  double value;
};
struct SetThrottleRate {
  double rate;
};
struct SetSteering {
  double value;
};

using PilotAction = std::variant<SetThrottle, SetThrottleRate, SetSteering>;

} // namespace flop::input
