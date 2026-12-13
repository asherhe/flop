// scene loading: the body catalog, resources, and part types plus the craft from
// the save assemble into one populated Universe with matching body visuals.
// This is the SDL-free assembly the App drives; it is exercised headless here.

#include <algorithm>
#include <cmath>
#include <filesystem>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/app/warp_policy.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/physics/local_physics_world.hpp"

namespace {
using flop::app::load_game_scene;
using flop::config::AssetResolver;
} // namespace

TEST_CASE("The first scene assembles bodies, visuals, and the saved craft") {
  const std::filesystem::path asset_root(FLOP_TEST_ASSET_ROOT);
  const AssetResolver resolver(asset_root);
  const auto scene = load_game_scene(resolver);

  REQUIRE(scene.universe != nullptr);
  CHECK_FALSE(scene.universe->local_physics_world());
  const auto bodies = scene.universe->bodies();
  const auto folder_count = std::ranges::count_if(
      std::filesystem::directory_iterator(asset_root / "celestialbodies"),
      [](const auto &entry) { return entry.is_directory(); }
  );
  REQUIRE(bodies.size() == static_cast<std::size_t>(folder_count));
  REQUIRE(scene.body_visuals.size() == bodies.size());
  REQUIRE_FALSE(bodies.empty());
  CHECK(scene.body_visuals.front().name == "Sun");
  CHECK(std::ranges::is_sorted(bodies.subspan(1), {}, &flop::world::CelestialBody::name));
  for (std::size_t index = 0; index < bodies.size(); ++index) {
    CHECK(scene.body_visuals[index].name == bodies[index].name());
  }
  const auto hamswell =
      std::ranges::find(scene.body_visuals, "Hamswell", &flop::config::BodyVisualConfig::name);
  REQUIRE(hamswell != scene.body_visuals.end());
  CHECK(hamswell->atmosphere.has_value());

  // This moon's folder sorts before its parent's. Frame links must resolve by name.
  const auto moon = scene.universe->frame_id("Cratos");
  const auto parent = scene.universe->frame_id("Discus");
  CHECK(scene.universe->reference_frames().frame(moon).parent == parent);

  // the save's single craft was placed and selectable by its returned id
  REQUIRE(scene.craft.size() == 1);
  CHECK(scene.universe->craft_count() == 1);
  CHECK(scene.universe->craft(scene.craft.front()).name() == "Orbital Test Craft");
  CHECK(scene.universe->craft(scene.craft.front()).parts().size() == 3);
}

TEST_CASE("The opt-in flight scene starts its saved craft in real-time local physics") {
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  REQUIRE(scene.craft.size() == 1);
  const auto id = scene.craft.front();
  const auto *physics = universe.local_physics_world();
  REQUIRE(physics);
  REQUIRE(physics->part_states().size() == 3);
  CHECK(flop::app::warp_ceiling(universe) == 100.0);
  const auto &craft = universe.craft(id);
  const double starting_inertia = craft.mass_properties().moment_of_inertia_kg_m2;

  universe.controls().submit(flop::world::ControlManager::SelectCraft{id});
  universe.controls().submit(flop::world::ControlManager::SetThrottle{1});
  constexpr auto dt = flop::app::TickScheduler::REAL_TIME_STEP_SEC;
  REQUIRE_FALSE(universe.tick(dt).blocked);
  CHECK(physics->snapshot().origin.epoch == universe.ut_sec());
  CHECK(physics->assembly_motion().center_of_mass.velocity.length() > 0.001);

  const auto loaded = craft.mass_properties();
  double expected_inertia{};
  for (std::size_t index = 0; index < craft.parts().size(); ++index) {
    const auto offset = craft.parts()[index].position_meters - loaded.center_of_mass_meters;
    expected_inertia +=
        physics->part_inertia_kg_m2(index) + physics->part_mass_kg(index) * offset.dot(offset);
  }
  CHECK(loaded.moment_of_inertia_kg_m2 < starting_inertia);
  CHECK(loaded.moment_of_inertia_kg_m2 == Catch::Approx(expected_inertia).margin(0.001));
}

TEST_CASE("The local physics preview caps warp at 100x and repeats fixed universe ticks") {
  using namespace flop::app;
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto reference_scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  auto &reference = *reference_scene.universe;
  constexpr double step = TickScheduler::REAL_TIME_STEP_SEC;
  TickScheduler scheduler;
  const auto schedule = scheduler.advance(step, {.warp_steps = 6}, warp_ceiling(universe));
  REQUIRE(schedule.fixed_step_count == 1);
  CHECK_FALSE(schedule.warp_limited);
  REQUIRE(schedule.warp == 100);
  CHECK_FALSE(pilot_locked_at_warp(universe, schedule.warp));
  const auto blocked = scheduler.advance(0, {.warp_steps = 1}, warp_ceiling(universe));
  CHECK(blocked.warp_limited);
  CHECK(blocked.warp == 100);

  const auto id = scene.craft.front();
  for (auto *world : {&universe, &reference}) {
    world->controls().submit(flop::world::ControlManager::SelectCraft{id});
    world->controls().submit(flop::world::ControlManager::SetThrottle{1});
  }
  const auto batch = simulation_batch(universe, schedule.warp);
  REQUIRE(batch.tick_count == 100);
  REQUIRE(batch.tick_sec == step);
  for (int tick = 0; tick < batch.tick_count; ++tick) {
    REQUIRE_FALSE(universe.tick(batch.tick_sec).blocked);
    REQUIRE_FALSE(reference.tick(step).blocked);
  }
  CHECK(universe.ut_sec() == Catch::Approx(100.0 / 60));
  CHECK(universe.sample_live_craft(id)->state == reference.sample_live_craft(id)->state);

  const auto rails = load_game_scene(resolver);
  const auto rails_batch = simulation_batch(*rails.universe, schedule.warp);
  CHECK(rails_batch.tick_count == 1);
  CHECK(rails_batch.tick_sec == Catch::Approx(100.0 / 60));
  CHECK(pilot_locked_at_warp(*rails.universe, schedule.warp));
}

TEST_CASE("Preview warp hands authority to rails only on an eligible request") {
  using namespace flop::app;
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  auto craft_view = universe.crafts();
  auto &craft = *craft_view.begin();
  const auto id = scene.craft.front();
  constexpr double dt = TickScheduler::REAL_TIME_STEP_SEC;
  TickScheduler scheduler;

  // A multi-rung request is rejected as a unit while the craft is ineligible.
  const auto blocked = schedule_scene_ticks(scene, scheduler, {.warp_steps = 7}, 0);
  CHECK(blocked.warp_limited);
  CHECK(blocked.warp == 1);
  REQUIRE(universe.local_physics_world());

  // The craft can coast into eligibility with its saved spin intact.
  const auto initial_momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  CHECK(
      universe.local_physics_world()->assembly_motion().angular_momentum_kg_m2_per_s ==
      Catch::Approx(initial_momentum).margin(0.01)
  );
  for (int tick = 0; tick < 180; ++tick) {
    REQUIRE_FALSE(universe.tick(dt).blocked);
  }
  REQUIRE(universe.can_return_to_rails(id));
  const auto initial_spin =
      universe.local_physics_world()->part_state(0).angular_velocity_rad_per_s;
  CHECK(std::abs(initial_spin) > 0.05);
  const auto handoff_momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  const auto idle = schedule_scene_ticks(scene, scheduler, {}, 0);
  CHECK(idle.warp == 1);
  REQUIRE(universe.local_physics_world());

  craft.control().set_throttle(1);
  CHECK(schedule_scene_ticks(scene, scheduler, {.warp_steps = 7}, 0).warp_limited);
  REQUIRE(universe.local_physics_world());
  craft.control().set_throttle(0);
  const auto before = universe.sample_live_craft(id).value();
  const auto fast = schedule_scene_ticks(scene, scheduler, {.warp_steps = 7}, dt);
  CHECK_FALSE(fast.warp_limited);
  REQUIRE(fast.warp == 300);
  CHECK(fast.fixed_step_count == 1);
  CHECK(universe.controls().pilot_locked());
  CHECK_FALSE(universe.local_physics_world());
  CHECK(universe.ut_sec() == before.ut_sec);
  CHECK(universe.sample_live_craft(id)->state == before.state);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == handoff_momentum);
  CHECK(craft.newtonian().angular_velocity_rad_per_s() == Catch::Approx(initial_spin).margin(1e-5));

  const auto batch = simulation_batch(universe, fast.warp);
  REQUIRE(batch.tick_count == 1);
  REQUIRE_FALSE(universe.tick(batch.tick_sec).blocked);
  const auto rails = universe.sample_live_craft(id).value();
  const auto slow = schedule_scene_ticks(scene, scheduler, {.warp_steps = -1}, dt);
  CHECK(slow.warp == 100);
  CHECK(slow.fixed_step_count == 1);
  CHECK_FALSE(universe.controls().pilot_locked());
  REQUIRE(universe.local_physics_world());
  CHECK(universe.local_physics_world()->snapshot().origin.epoch == rails.ut_sec);
  CHECK(universe.sample_live_craft(id)->state == rails.state);
  CHECK(simulation_batch(universe, slow.warp).tick_count == 100);
  CHECK(
      universe.local_physics_world()->part_state(0).angular_velocity_rad_per_s ==
      Catch::Approx(initial_spin).margin(1e-5)
  );
  REQUIRE_FALSE(universe.tick(dt).blocked);
  CHECK(
      craft.newtonian().angular_momentum_kg_m2_per_s() ==
      Catch::Approx(handoff_momentum).margin(0.01)
  );
}
