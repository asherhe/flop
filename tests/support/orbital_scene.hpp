#pragma once

#include "flop/app/game_scene.hpp"

#include "fixtures/weld-v1.hpp"

namespace flop::test {
world::UniverseConfig orbital_system();
craft::CraftConfig powered_stack(std::string prefix = {});
app::GameScene orbital_scene(bool physics_enabled = false);
} // namespace flop::test
