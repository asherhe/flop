#pragma once

#ifndef FLOP_ENABLE_EXACT_TICK_ACCESS
#error "Exact Universe tick access is available only to tests and the physics benchmark"
#else

#include "flop/world/universe.hpp"

namespace flop::world::test {

struct UniverseTickAccess {
  static void install_seed(Universe &universe, CraftId id, const orbit::OrbitState &seed) {
    universe.mutable_craft(id)->install_orbit_seed(seed);
  }

  static void publish_at_current_ut(Universe &universe) { universe.publish_tick(universe.ut_sec()); }

  static TickResult tick(Universe &universe, double dt_sec) { return universe.tick_exact(dt_sec); }

  static StepResult step(
      Universe &universe, TickResult (*interval)(Universe &, double, bool, bool)
  ) {
    return universe.step(StepRequest::due, interval);
  }

  static TickResult interval(Universe &universe, double dt_sec, bool locked, bool held) {
    return universe.advance_motion(dt_sec, locked, false, held);
  }

  // re-present the last interval as a blocked retry would: UT is rewound to
  // the interval start (a blocked interval never advanced it) and
  // advance_motion runs again over the same interval, ending back at the
  // committed UT. The guard must skip plugin evaluation; prepared outputs
  // stand and settlement is not charged again.
  static TickResult retry_interval(Universe &universe, double dt_sec) {
    universe.ut_sec_ -= dt_sec;
    return universe.advance_motion(dt_sec, false, false, false);
  }
};

} // namespace flop::world::test

#endif
