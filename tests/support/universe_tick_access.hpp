#pragma once

#ifndef FLOP_ENABLE_EXACT_TICK_ACCESS
#error "Exact Universe tick access is available only to tests and the physics benchmark"
#else

#include "flop/world/universe.hpp"

namespace flop::world::test {

struct UniverseTickAccess {
  static TickResult tick(Universe &universe, double dt_sec) { return universe.tick_exact(dt_sec); }

  static StepResult step(
      Universe &universe, TickResult (*interval)(Universe &, double, bool, bool)
  ) {
    return universe.step(StepRequest::due, interval);
  }

  static TickResult interval(Universe &universe, double dt_sec, bool locked, bool held) {
    return universe.advance_motion(dt_sec, locked, false, held);
  }
};

} // namespace flop::world::test

#endif
