#pragma once

#include <stdexcept>
#include <vector>

#include "flop/craft/craft.hpp"
#include "flop/physics/local_physics_world.hpp"

namespace flop::app {

inline constexpr int ORBITAL_TEST_SUBSTEPS = 4;
inline constexpr physics::WeldSettings ORBITAL_TEST_BASELINE_WELD{5.0f, 4.0f, 0.6f, 0.6f};
inline constexpr physics::WeldSettings ORBITAL_TEST_PREVIEW_WELD{8.0f, 6.0f, 1.0f, 1.0f};

// Prototype colliders in the saved craft's installation order.
[[nodiscard]] inline std::vector<physics::PartColliders> orbital_test_colliders(
    const craft::Craft &craft
) {
  const auto parts = craft.parts();
  if (parts.size() != 3 || parts[0].type_id != "TestingCommandPod" ||
      parts[1].type_id != "TestingTank" || parts[2].type_id != "TestingEngine") {
    throw std::invalid_argument("Local physics preview requires the saved pod, tank, and engine");
  }
  return {
      {.polygons = {{{-0.95, -1}, {0.95, -1}, {0.55, 1}, {-0.55, 1}}}},
      {.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}},
      {.polygons = {
           {{-0.75, 0.1}, {0.75, 0.1}, {0.75, 0.75}, {-0.75, 0.75}},
           {{-1, -0.75}, {1, -0.75}, {0.4, 0.1}, {-0.4, 0.1}},
       }},
  };
}

} // namespace flop::app
