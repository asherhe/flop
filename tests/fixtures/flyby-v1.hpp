#pragma once

#include <numbers>

#include "flop/world/universe.hpp"

namespace flop::test {
inline world::CraftId flyby_probe(world::Universe &world) {
  return world.add_craft(
      {"Probe",
       craft::CraftOrbitState{
           "Hamswell",
           {{-1775017.642566629, 2763005.5625398336}, {-4632.602307965213, -2535.239056863811}},
           0
       },
       {},
       {{"Pod", "probe", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 800, true, {}, {}}}
  );
}

inline world::UniverseConfig flyby_system() {
  constexpr double deg = std::numbers::pi / 180;
  return {
      .bodies = {
          {"Sun", 6e8, 286, 614 * 3600, {}},
          {"Hamswell", 3e6, 9.8, 86400, world::BodyOrbitConfig{"Sun", 9.2e10, 0.015, 0, 0, 0}},
          {"Mozza",
           8e5,
           2.5,
           0,
           world::BodyOrbitConfig{"Hamswell", 1.88e8, 0.062, 126 * deg, 102 * deg, 0},
           true}
      }
  };
}
} // namespace flop::test
