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
#include "flop/craft/plugins/plugins.hpp"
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

TEST_CASE("The flight scene starts on rails with a full local physics shadow") {
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  REQUIRE(scene.craft.size() == 1);
  const auto id = scene.craft.front();
  const auto *physics = universe.local_physics_world();
  REQUIRE(physics);
  REQUIRE(physics->part_states().size() == 3);
  CHECK_FALSE(universe.local_physics_authoritative(id));
  CHECK(std::isinf(flop::app::warp_ceiling(universe)));
  const auto &craft = universe.craft(id);
  const double starting_inertia = craft.mass_properties().moment_of_inertia_kg_m2;

  universe.controls().submit(flop::world::ControlManager::SelectCraft{id});
  universe.controls().submit(flop::world::ControlManager::SetThrottle{1});
  constexpr auto dt = flop::app::TickScheduler::REAL_TIME_STEP_SEC;
  REQUIRE_FALSE(universe.tick(dt).blocked);
  CHECK(physics->snapshot().origin.epoch == universe.ut_sec());
  CHECK(universe.local_physics_authoritative(id));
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

TEST_CASE("Controllable warp repeats fixed Universe ticks through 20x") {
  using namespace flop::app;
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto reference_scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  auto &reference = *reference_scene.universe;
  constexpr double step = TickScheduler::REAL_TIME_STEP_SEC;
  TickScheduler scheduler;

  const auto id = scene.craft.front();
  for (auto *world : {&universe, &reference}) {
    world->controls().submit(flop::world::ControlManager::SelectCraft{id});
    world->controls().submit(flop::world::ControlManager::SetThrottle{1});
  }
  const auto schedule = schedule_scene_ticks(scene, scheduler, {.warp_steps = 4}, step);
  REQUIRE(schedule.fixed_step_count == 1);
  CHECK_FALSE(schedule.warp_limited);
  REQUIRE(schedule.warp == 20);
  CHECK_FALSE(universe.controls().pilot_locked());
  const auto batch = simulation_batch(schedule.warp);
  REQUIRE(batch.tick_count == 20);
  REQUIRE(batch.tick_sec == step);
  for (int tick = 0; tick < batch.tick_count; ++tick) {
    REQUIRE_FALSE(universe.tick(batch.tick_sec).blocked);
    REQUIRE_FALSE(reference.tick(step).blocked);
  }
  CHECK(universe.ut_sec() == Catch::Approx(20.0 / 60));
  CHECK(universe.sample_live_craft(id)->state == reference.sample_live_craft(id)->state);
}

TEST_CASE("The 20x warp gate uses the current physical commands") {
  using namespace flop::app;
  using Controls = flop::world::ControlManager;
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto scene = load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  auto &controls = universe.controls();
  const auto id = scene.craft.front();
  constexpr double dt = TickScheduler::REAL_TIME_STEP_SEC;
  constexpr FrameActions increase{.warp_steps = 1};
  TickScheduler scheduler;
  controls.submit(Controls::SelectCraft{id});
  REQUIRE(schedule_scene_ticks(scene, scheduler, {.warp_steps = 4}, 0).warp == 20);

  const auto turning = schedule_scene_ticks(
      scene, scheduler, increase, 0, flop::input::PilotActions{.steering = 1.0}
  );
  CHECK(turning.warp_limited);
  CHECK(turning.warp == 20);
  CHECK_FALSE(controls.pilot_locked());

  controls.submit(Controls::SetThrottle{1.0});
  const auto burning = schedule_scene_ticks(scene, scheduler, increase, 0);
  CHECK(burning.warp_limited);
  CHECK(burning.warp == 20);
  REQUIRE_FALSE(universe.tick(dt).blocked);
  CHECK_FALSE(universe.can_return_to_rails(id));

  controls.submit(Controls::SetThrottle{0.0});
  controls.submit(Controls::ToggleAutoSteer{});
  const auto &craft = universe.craft(id);
  const double target = craft.newtonian().angle_rad() + 0.5;
  controls.submit(Controls::AimAutoSteer{id, target});
  const auto before = universe.sample_live_craft(id).value();
  const double angle = craft.newtonian().angle_rad();
  const double momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  const auto fast = schedule_scene_ticks(scene, scheduler, increase, dt);
  CHECK_FALSE(fast.warp_limited);
  REQUIRE(fast.warp == 50);
  CHECK(fast.fixed_step_count == 1);
  CHECK(controls.pilot_locked());
  CHECK_FALSE(universe.local_physics_world());
  CHECK(universe.ut_sec() == before.ut_sec);
  CHECK(universe.sample_live_craft(id)->state == before.state);
  CHECK(craft.newtonian().angle_rad() == angle);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum);

  controls.submit(Controls::SetThrottle{1});
  REQUIRE(schedule_scene_ticks(scene, scheduler, {}, 0).warp == 50);
  CHECK(craft.control().throttle() == 0);
  const auto batch = simulation_batch(fast.warp);
  REQUIRE(batch.tick_count == 1);
  CHECK(batch.tick_sec == Catch::Approx(50.0 / 60));
  REQUIRE_FALSE(universe.tick(batch.tick_sec).blocked);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum);
  CHECK(craft.find_auto_steer_command()->auto_steer_target_rad() == Catch::Approx(target));

  const auto rails = universe.sample_live_craft(id).value();
  controls.submit(Controls::SetThrottle{0.3});
  const auto slow = schedule_scene_ticks(scene, scheduler, {.warp_steps = -1}, dt);
  REQUIRE(slow.warp == 20);
  CHECK_FALSE(controls.pilot_locked());
  CHECK(craft.control().throttle() == 0.3);
  REQUIRE(universe.local_physics_world());
  CHECK(universe.local_physics_world()->snapshot().origin.epoch == rails.ut_sec);
  CHECK_FALSE(universe.local_physics_authoritative(id));
  CHECK(universe.sample_live_craft(id)->state == rails.state);
  CHECK(craft.find_auto_steer_command()->auto_steer_target_rad() == Catch::Approx(target));
}

TEST_CASE("Fixed-tick autosteer follows the same trajectory at 1x and 20x") {
  using namespace flop;
  using namespace flop::app;
  const AssetResolver resolver{std::filesystem::path(FLOP_TEST_ASSET_ROOT)};
  auto normal = load_game_scene(resolver, true);
  auto fast = load_game_scene(resolver, true);
  const auto id = normal.craft.front();
  constexpr auto dt = TickScheduler::REAL_TIME_STEP_SEC;
  const double start_heading = normal.universe->craft(id).newtonian().angle_rad();
  const double requested_heading = start_heading + 0.5;
  for (auto *scene : {&normal, &fast}) {
    using Controls = world::ControlManager;
    auto &controls = scene->universe->controls();
    controls.submit(Controls::SelectCraft{id});
    controls.submit(Controls::ToggleAutoSteer{});
    controls.submit(Controls::AimAutoSteer{id, requested_heading});
    REQUIRE_FALSE(scene->universe->tick(0).blocked);
    REQUIRE(scene->universe->craft(id).find_auto_steer_command()->auto_steer_enabled());
  }

  TickScheduler fast_scheduler;
  const auto schedule = schedule_scene_ticks(fast, fast_scheduler, {.warp_steps = 4}, dt);
  REQUIRE(schedule.warp == 20);
  CHECK_FALSE(fast.universe->controls().pilot_locked());
  const auto batch = simulation_batch(schedule.warp);
  for (int index = 0; index < 5 * batch.tick_count; ++index) {
    REQUIRE_FALSE(fast.universe->tick(batch.tick_sec).blocked);
    REQUIRE_FALSE(normal.universe->tick(dt).blocked);
  }

  const auto &fixed_attitude = normal.universe->craft(id).newtonian();
  const auto &warped_attitude = fast.universe->craft(id).newtonian();
  CHECK(fast.universe->ut_sec() == normal.universe->ut_sec());
  CHECK(warped_attitude.angle_rad() == fixed_attitude.angle_rad());
  CHECK(
      warped_attitude.angular_velocity_rad_per_s() == fixed_attitude.angular_velocity_rad_per_s()
  );
  CHECK(std::abs(warped_attitude.angle_rad() - requested_heading) < 0.15);
}
