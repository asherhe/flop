#pragma once

#ifndef FLOP_ENABLE_EXACT_TICK_ACCESS
#error "Exact Universe tick access is available only to tests and the physics benchmark"
#else

#include "flop/world/universe.hpp"

namespace flop::world::test {

struct UniverseTickAccess {
  static TickResult tick(Universe &universe, double dt_sec) { return universe.tick_exact(dt_sec); }
};

} // namespace flop::world::test

#endif
