#include "flop/app/game_scene.hpp"

#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "flop/app/orbital_test_physics.hpp"
#include "flop/app/warp_policy.hpp"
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
      orbital_test_colliders(universe.craft(id)),
      ORBITAL_TEST_PREVIEW_WELD,
      {100, 10},
      ORBITAL_TEST_SUBSTEPS,
      world::LocalPhysicsPolicy::event_driven
  );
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
  scene.universe = std::make_unique<world::Universe>(std::move(bodies), resources);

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

FrameSchedule schedule_scene_ticks(
    GameScene &scene,
    TickScheduler &scheduler,
    FrameActions actions,
    double real_dt,
    std::optional<input::PilotActions> pilot
) {
  auto &universe = *scene.universe;
  auto &controls = universe.controls();
  const bool was_locked = pilot_locked_at_warp(scheduler.warp());
  const double requested_warp = scheduler.requested_warp(actions);
  const bool requested_lock = pilot_locked_at_warp(requested_warp);
  const auto physics_craft = scene.physics_preview_craft;

  if (was_locked && !requested_lock) {
    if (physics_craft) start_local_physics_preview(universe, *physics_craft);
    controls.set_pilot_locked(false);
  }
  if (controls.has_pending()) (void)controls.apply_commands();

  bool handoff_blocked = false;
  if (!was_locked && requested_lock) {
    std::optional<world::PilotSample> next_pilot;
    if (pilot) {
      const auto *active = universe.find_craft(controls.active_craft_id());
      input::PilotControl prospective_input;
      prospective_input.update(
          *pilot, active ? active->control().throttle() : 0.0, TickScheduler::REAL_TIME_STEP_SEC
      );
      next_pilot = prospective_input.sample();
    }
    handoff_blocked = requested_warp > warp_ceiling(universe, next_pilot);
    if (!handoff_blocked && physics_craft) {
      handoff_blocked = !universe.return_to_rails_for_warp(*physics_craft);
    }
    if (handoff_blocked) {
      actions.warp_steps = 0;
      actions.warp_cancel = false;
    }
  }

  auto schedule = scheduler.advance(real_dt, actions, std::numeric_limits<double>::infinity());
  schedule.warp_limited = handoff_blocked;
  controls.set_pilot_locked(pilot_locked_at_warp(schedule.warp));
  return schedule;
}

} // namespace flop::app
