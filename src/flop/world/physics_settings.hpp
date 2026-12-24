#pragma once

#include "flop/physics/weld_settings.hpp"
#include "flop/world/recenter_thresholds.hpp"

namespace flop::world {

struct PhysicsSettings {
  bool enabled{};
  physics::WeldSettings weld{16, 12, 1, 1};
  RecenterThresholds recenter{100, 10};
  int substeps{4};
  int step_cap{8};
};

} // namespace flop::world
