#pragma once

#include "flop/app/game_scene.hpp"

namespace flop::test {
world::UniverseConfig orbital_system();
std::vector<craft::PartTypeConfig> stack_types();
craft::CraftConfig powered_stack(std::string prefix = {});
app::GameScene orbital_scene(bool preview = false);
} // namespace flop::test
