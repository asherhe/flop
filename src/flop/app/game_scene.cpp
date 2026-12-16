#include "flop/app/game_scene.hpp"

#include <stdexcept>
#include <utility>
#include <vector>

#include "flop/app/orbital_test_physics.hpp"
#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/world/body_config.hpp"
#include "flop/world/comoving_frame.hpp"

namespace flop::app {
namespace {
void start_local_physics_preview(world::Universe &universe, world::CraftId id) {
  universe.enable_local_physics(
      id,
      id,
      universe.craft(id).part_colliders(),
      ORBITAL_TEST_PREVIEW_WELD,
      {100, 10},
      ORBITAL_TEST_SUBSTEPS,
      world::LocalPhysicsPolicy::event_driven
  );
  for (const auto other : universe.craft_ids()) {
    if (other == id) continue;
    universe.track_local_physics_craft(
        other, universe.craft(other).part_colliders(), ORBITAL_TEST_PREVIEW_WELD
    );
  }
}
} // namespace

GameScene load_game_scene(const config::AssetResolver &resolver, bool local_physics_preview) {
  auto body_definitions = config::load_body_catalog(resolver);
  std::vector<world::BodyConfig> bodies;
  GameScene scene;
  bodies.reserve(body_definitions.size());
  scene.body_visuals.reserve(body_definitions.size());
  for (auto &definition : body_definitions) {
    bodies.push_back(std::move(definition.physical));
    scene.body_visuals.push_back(std::move(definition.visual));
  }

  const auto resources = config::load_config<std::vector<craft::ResourceTypeConfig>>(
      resolver, config::AssetPath("assets/resources.yaml")
  );

  // construct the Universe at its final heap address before any craft, since
  // craft retain it as their UniverseContext and it is non-movable
  scene.universe = std::make_unique<world::Universe>(
      world::UniverseConfig{.bodies = std::move(bodies), .resources = resources}
  );

  auto saved = config::load_save(resolver, scene_save_path());
  scene.craft.reserve(saved.crafts.size());
  for (auto &craft : saved.crafts) {
    scene.craft.push_back(scene.universe->add_craft(std::move(craft), saved.part_types));
  }
  if (local_physics_preview) {
    if (scene.craft.empty()) {
      throw std::invalid_argument("Local physics preview requires a craft");
    }
    scene.physics_preview_craft = scene.craft.front();
    start_local_physics_preview(*scene.universe, *scene.physics_preview_craft);
  }
  return scene;
}

} // namespace flop::app
