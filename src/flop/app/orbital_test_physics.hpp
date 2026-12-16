#pragma once

#include "flop/physics/physics_neighborhood.hpp"

namespace flop::app {

inline constexpr int ORBITAL_TEST_SUBSTEPS = 4;
inline constexpr physics::WeldSettings ORBITAL_TEST_BASELINE_WELD{5.0f, 4.0f, 0.6f, 0.6f};
inline constexpr physics::WeldSettings ORBITAL_TEST_PREVIEW_WELD{8.0f, 6.0f, 1.0f, 1.0f};

} // namespace flop::app
