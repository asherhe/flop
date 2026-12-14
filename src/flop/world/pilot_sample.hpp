#pragma once

#include "flop/craft/control.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {

// one addressed real-time input step. the craft retains its main throttle
struct PilotSample {
  CraftId craft;
  double throttle_delta;
  double steering;

  void apply(craft::CraftControl &control) const {
    control.integrate_throttle(throttle_delta);
    control.set_steering(steering);
  }

  friend constexpr bool operator==(const PilotSample &, const PilotSample &) = default;
};
} // namespace flop::world
