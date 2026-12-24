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

  static void publish_at_current_ut(Universe &universe) {
    universe.publish_tick(universe.ut_sec());
  }

  static TickResult tick(Universe &universe, double dt_sec) { return universe.tick_exact(dt_sec); }

  static TickResult atmospheric_interval(
      Universe &universe, double dt_sec, std::size_t search_steps
  ) {
    return universe.advance_motion(dt_sec, false, false, false, true, nullptr, search_steps);
  }

  static StepResult step(
      Universe &universe, TickResult (*interval)(Universe &, double, bool, bool)
  ) {
    return universe.step(StepRequest::due, interval);
  }

  static TickResult interval(Universe &universe, double dt_sec, bool locked, bool held) {
    return universe.advance_motion(dt_sec, locked, false, held);
  }

  // Rewind UT while retaining the committed craft state to exercise the
  // interval identity guard.
  static TickResult revisit_interval(Universe &universe, double dt_sec) {
    universe.ut_sec_ -= dt_sec;
    return universe.advance_motion(dt_sec, false, false, false);
  }
};

} // namespace flop::world::test

#endif
