#pragma once
#include "flop/craft/parts/config.hpp"
#include "flop/physics/physics_neighborhood.hpp"

namespace flop::test {
namespace weld_v1 {
inline constexpr int substeps = 4;
inline constexpr physics::WeldSettings settings{5, 4, 0.6f, 0.6f};
inline constexpr double impulse_newton_sec = 480;
} // namespace weld_v1

inline std::vector<craft::PartTypeConfig> stack_types() {
  using namespace craft;
  const std::vector<AttachmentNodeConfig> nodes{{"top", {0, 1}}, {"bottom", {0, -1}}};
  return {
      {"Pod", "Pod", 800, true, nodes, {}, {{{{-0.95, -1}, {0.95, -1}, {0.55, 1}, {-0.55, 1}}}}},
      {"Tank", "Tank", 600, true, nodes, {}, {{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}},
      {"Engine",
       "Engine",
       1200,
       true,
       {{"top", {0, 0.75}}, {"bottom", {0, -0.75}}},
       {},
       {{{{-0.75, 0.1}, {0.75, 0.1}, {0.75, 0.75}, {-0.75, 0.75}},
         {{-1, -0.75}, {1, -0.75}, {0.4, 0.1}, {-0.4, 0.1}}}}}
  };
}

} // namespace flop::test
