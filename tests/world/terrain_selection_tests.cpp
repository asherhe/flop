#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <ranges>
#include <string>
#include <variant>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/contact_settings.hpp"
#include "flop/view/camera.hpp"
#include "flop/view/view_state.hpp"
#include "flop/world/universe.hpp"

#include "support/part_plugin_access.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using flop::world::test::UniverseTickAccess;

CraftId add_craft(Universe &world, Vec2d position, Vec2d velocity) {
  const craft::CraftOrbitState state{"Ground", {position, velocity}, world.ut_sec()};
  const physics::PartColliders shape{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  return world.add_craft(
      {"Pod", state, {}, {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
}

class CountSettlement final : public craft::plugin::PartPlugin {
public:
  CountSettlement() : PartPlugin(true) {}
  void tick(craft::CraftContext &, const craft::plugin::StepState &) override { ++evaluations; }
  void settle_prepared(craft::CraftContext &, double dt_sec) override {
    ++settlements;
    duration_sec = dt_sec;
  }
  int evaluations{};
  int settlements{};
  double duration_sec{};
};

TEST_CASE("Landed motion follows the body analytically across long intervals", "[terrain]") {
  constexpr double day_length_sec = 8;
  Universe world({
      .bodies = {{"Ground", 1000, 8, day_length_sec, {}}},
      .physics = {.enabled = true},
  });
  const auto id = add_craft(world, {1002, 0}, {});
  const Vec2d position_meters{1002, -0.001};
  test::UniversePhysicsAccess::set_landed(
      world, id, {world.body("Ground").id(), position_meters, -0.6}
  );
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 8000000002.0).blocked);
  const auto sample = world.sample_live_craft(id, world.origin_id("Ground"));
  REQUIRE(sample);
  CHECK(sample->state.position.x == Catch::Approx(0.001).margin(1e-9));
  CHECK(sample->state.position.y == Catch::Approx(1002));
  const auto velocity_m_per_s =
      (2 * std::numbers::pi / day_length_sec) * sample->state.position.perpendicular();
  CHECK((sample->state.velocity - velocity_m_per_s).length() < 1e-10);
  const CoordFrameSnapshot frame{{world.ut_sec(), {}, world.origin_id("Ground")}};
  const auto parts = world.sample_craft_parts(id, frame);
  REQUIRE(parts.size() == 1);
  CHECK(parts.front().pose.angle_rad == Catch::Approx(std::numbers::pi / 2 - 0.6));
  CHECK_FALSE(world.predict_craft(id, world.ut_sec() + 1, 100));
  CHECK_FALSE(test::UniversePhysicsAccess::neighborhood(world, id));
}

TEST_CASE("Landed parts keep their settled poses through warp and wake", "[terrain]") {
  constexpr double radius_meters = 1000;
  constexpr double day_sec = 100;
  Universe universe({
      .bodies = {{"Ground", radius_meters, 8, day_sec, {}}},
      .physics = {.enabled = true},
  });
  TerrainProfile terrain{"Ground", radius_meters};
  const auto &body = universe.body("Ground");
  const auto origin = universe.origin_id("Ground");
  const Vec2d position_meters{radius_meters + terrain.elevation(0) + 1.5, 0};
  const physics::PartColliders shape{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  const std::array colliders{shape, shape};
  const auto id = universe.add_craft(
      {"Lander",
       craft::CraftOrbitState{
           "Ground",
           {position_meters, body.rotation().rate_rad_per_s() * position_meters.perpendicular()},
           0
       },
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}},
        {"Pod", "base", "Base", {2, 0}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  using test::UniversePhysicsAccess;
  UniversePhysicsAccess::enable(universe, id, id, colliders, {5, 4, 0.6f, 0.6f}, {100, 10}, 4);
  REQUIRE(UniversePhysicsAccess::transfer_frame(universe, id, "Ground"));
  auto &local = UniversePhysicsAccess::resident(universe, id);
  local.surface_admitted = true;
  const std::array footprint{TerrainInterval{-0.01, 0.01}};
  local.world.prepare_terrain(body.id(), terrain, footprint, footprint);
  auto snapshot = local.world.export_assembly(id);
  snapshot.parts[1].pose.position_meters += Vec2d{0.4, 0.1};
  snapshot.parts[1].pose.angle_rad += 0.2;
  for (auto &part : snapshot.parts) {
    part.velocity_m_per_s = {};
    part.angular_velocity_rad_per_s = 0;
  }
  const auto identity =
      CoordTransform::between(universe.orbital_origins(), snapshot.frame, snapshot.frame);
  local.world.import_assembly(universe.craft(id), snapshot, identity, colliders);
  const auto set_support = [&](double quiet_sec) {
    physics::ContactTiming timing;
    timing.terrain_episodes.insert_or_assign(
        std::pair{id, body.id()}, physics::TerrainContactEpisode{0, quiet_sec, true}
    );
    local.world.inherit_contact_timing(std::move(timing));
  };
  SECTION("ordinary support is too early to land") {
    set_support(physics::SUPPORT_QUIET_SEC);
    UniversePhysicsAccess::settle_supported(universe, id);
    CHECK_FALSE(universe.landed_state(id));
    return;
  }
  SECTION("opposing part motion prevents landing") {
    auto wobbling = snapshot;
    wobbling.parts[0].velocity_m_per_s = {0, -0.1};
    wobbling.parts[1].velocity_m_per_s = {0, 0.1};
    local.world.import_assembly(universe.craft(id), wobbling, identity, colliders);
    set_support(physics::LANDED_QUIET_SEC);
    UniversePhysicsAccess::settle_supported(universe, id);
    CHECK_FALSE(universe.landed_state(id));
    return;
  }
  set_support(physics::LANDED_QUIET_SEC);

  const auto sample_poses = [&] {
    return universe.sample_craft_parts(
        id,
        {{universe.ut_sec(), {}, origin},
         body.rotation().angle_rad(universe.ut_sec()),
         body.rotation().rate_rad_per_s()}
    );
  };
  const auto before = sample_poses();
  REQUIRE(before.size() == 2);
  UniversePhysicsAccess::settle_supported(universe, id);
  REQUIRE(universe.landed_state(id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 800025).blocked);
  const auto parked = sample_poses();
  REQUIRE(parked.size() == before.size());
  for (std::size_t i = 0; i < before.size(); ++i) {
    CHECK((parked[i].pose.position_meters - before[i].pose.position_meters).length() < 1e-9);
    CHECK(
        std::abs(shortest_angle_delta(parked[i].pose.angle_rad, before[i].pose.angle_rad)) < 1e-9
    );
  }

  auto representation = CollisionRepresentation::compound;
  SECTION("passive wake") {
    REQUIRE(UniversePhysicsAccess::wake_landed(universe, id));
  }
  SECTION("pilot acquisition") {
    REQUIRE(universe.open_control(id));
    representation = CollisionRepresentation::detailed;
  }
  REQUIRE_FALSE(universe.landed_state(id));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, id));
  CHECK(UniversePhysicsAccess::neighborhood(universe, id)->representation() == representation);
  const auto awake = sample_poses();
  for (std::size_t i = 0; i < before.size(); ++i) {
    CHECK((awake[i].pose.position_meters - before[i].pose.position_meters).length() < 1e-5);
    CHECK(std::abs(shortest_angle_delta(awake[i].pose.angle_rad, before[i].pose.angle_rad)) < 1e-6);
  }
}

TEST_CASE("Supported craft retire their solver and hold their position at high warp", "[terrain]") {
  constexpr double radius_meters = 1000;
  constexpr double day_length_sec = 100;
  TerrainProfile terrain{"Planet", radius_meters};
  Universe world({
      .bodies = {{"Planet", radius_meters, 8, day_length_sec, {}}},
      .physics = {.enabled = true},
  });
  const auto distance_meters = radius_meters + terrain.elevation(0) + 2;
  const auto velocity_m_per_s = Vec2d{-10, distance_meters * 2 * std::numbers::pi / day_length_sec};
  const physics::PartColliders shape{
      .polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}
  };
  const auto id = world.add_craft(
      {"Lander",
       craft::CraftOrbitState{"Planet", {{distance_meters, 0}, velocity_m_per_s}, 0},
       {},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  SECTION("passive") {}
  SECTION("controlled") {
    REQUIRE(world.open_control(id));
  }
  const auto settlement = [&](const TickFact &fact) {
    const auto *landed = std::get_if<LandedSettlement>(&fact);
    return landed && landed->craft_id == id;
  };
  const auto initial = UniverseTickAccess::tick(world, 0.23);
  REQUIRE_FALSE(initial.blocked);
  auto settlements = std::ranges::count_if(initial.facts, settlement);
  for (int i = 0; i < 600 && !world.landed_state(id); ++i) {
    const auto tick = UniverseTickAccess::tick(world, 1.0 / 60);
    INFO((tick.blocked ? tick.blocked->detail : ""));
    REQUIRE_FALSE(tick.blocked);
    settlements += std::ranges::count_if(tick.facts, settlement);
  }
  CHECK(settlements == 1);
  REQUIRE(world.landed_state(id));
  const auto site = *world.landed_state(id);
  REQUIRE_FALSE(test::UniversePhysicsAccess::neighborhood(world, id));
  world.submit(StepWarp{20});
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  CHECK(world.warp().rails_only);
  const auto parked = UniverseTickAccess::tick(world, 1e8);
  REQUIRE_FALSE(parked.blocked);
  CHECK(std::ranges::none_of(parked.facts, settlement));
  REQUIRE(world.landed_state(id));
  CHECK(world.landed_state(id)->position_meters == site.position_meters);
  CHECK(world.landed_state(id)->attitude_rad == site.attitude_rad);
  CHECK_FALSE(test::UniversePhysicsAccess::neighborhood(world, id));
  const auto live = world.sample_live_craft(id, world.origin_id("Planet"));
  REQUIRE(live);
  const auto angle_rad = world.body("Planet").rotation().angle_rad(world.ut_sec());
  CHECK((live->state.position.rotate(-angle_rad) - site.position_meters).length() < 1e-9);
}

TEST_CASE("Landing sweep settles and holds position at high warp", "[terrain]") {
  constexpr double radius_meters = 1000;
  constexpr double day_length_sec = 100;
  const double longitude_rad = GENERATE(0.0, 0.2);
  const double gravity_m_per_s2 = GENERATE(5.0, 8.0, 15.0);
  const double descent_m_per_s = GENERATE(2.0, 10.0);
  const double half_extent_meters = GENERATE(0.5, 1.0);
  INFO("longitude=" << longitude_rad << " gravity=" << gravity_m_per_s2 << " descent=" << descent_m_per_s
                   << " half_extent=" << half_extent_meters);
  TerrainProfile terrain{"Planet", radius_meters};
  Universe world({
      .bodies = {{"Planet", radius_meters, gravity_m_per_s2, day_length_sec, {}}},
      .physics = {.enabled = true},
  });
  const auto distance_meters = radius_meters + terrain.elevation(longitude_rad) + half_extent_meters + 1.5;
  const auto velocity_m_per_s =
      Vec2d{-descent_m_per_s, distance_meters * 2 * std::numbers::pi / day_length_sec}
          .rotate(longitude_rad);
  const physics::PartColliders shape{
      .polygons = {{{-half_extent_meters, -half_extent_meters},
                    {half_extent_meters, -half_extent_meters},
                    {half_extent_meters, half_extent_meters},
                    {-half_extent_meters, half_extent_meters}}}
  };
  const auto id = world.add_craft(
      {"Lander",
       craft::CraftOrbitState{
           "Planet", {Vec2d{distance_meters, 0}.rotate(longitude_rad), velocity_m_per_s}, 0
       },
       {longitude_rad, 0},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  SECTION("passive") {}
  SECTION("controlled") {
    REQUIRE(world.open_control(id));
  }
  const auto settlement = [&](const TickFact &fact) {
    const auto *landed = std::get_if<LandedSettlement>(&fact);
    return landed && landed->craft_id == id;
  };
  const auto initial = UniverseTickAccess::tick(world, 0.23);
  REQUIRE_FALSE(initial.blocked);
  auto settlements = std::ranges::count_if(initial.facts, settlement);
  for (int i = 0; i < 3600 && !world.landed_state(id); ++i) {
    const auto tick = UniverseTickAccess::tick(world, 1.0 / 60);
    INFO((tick.blocked ? tick.blocked->detail : ""));
    REQUIRE_FALSE(tick.blocked);
    settlements += std::ranges::count_if(tick.facts, settlement);
  }
  CHECK(settlements == 1);
  REQUIRE(world.landed_state(id));
  const auto site = *world.landed_state(id);
  REQUIRE_FALSE(test::UniversePhysicsAccess::neighborhood(world, id));
  world.submit(StepWarp{20});
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  CHECK(world.warp().rails_only);
  const auto parked = UniverseTickAccess::tick(world, 1e8);
  REQUIRE_FALSE(parked.blocked);
  CHECK(std::ranges::none_of(parked.facts, settlement));
  REQUIRE(world.landed_state(id));
  CHECK(world.landed_state(id)->position_meters == site.position_meters);
  CHECK(world.landed_state(id)->attitude_rad == site.attitude_rad);
  CHECK_FALSE(test::UniversePhysicsAccess::neighborhood(world, id));
  const auto live = world.sample_live_craft(id, world.origin_id("Planet"));
  REQUIRE(live);
  const auto angle_rad = world.body("Planet").rotation().angle_rad(world.ut_sec());
  CHECK((live->state.position.rotate(-angle_rad) - site.position_meters).length() < 1e-9);
}

TEST_CASE("Warp requested during surface support advances before landing", "[terrain]") {
  constexpr double radius_meters = 1000;
  constexpr double day_length_sec = 100;
  const double longitude_rad = GENERATE(0.0, 0.2);
  const double gravity_m_per_s2 = GENERATE(5.0, 8.0, 15.0);
  const double descent_m_per_s = 2.0;
  const double half_width_meters = GENERATE(0.5, 1.0);
  const double half_height_meters = half_width_meters == 0.5 ? 0.5 : 0.25;
  INFO(
      "longitude=" << longitude_rad << " gravity=" << gravity_m_per_s2
                   << " descent=" << descent_m_per_s << " half_width=" << half_width_meters
  );
  TerrainProfile terrain{"Planet", radius_meters};
  Universe world({
      .bodies = {{"Planet", radius_meters, gravity_m_per_s2, day_length_sec, {}}},
      .physics = {.enabled = true},
  });
  const auto distance_meters =
      radius_meters + terrain.elevation(longitude_rad) + half_height_meters + 1.5;
  const auto velocity_m_per_s =
      Vec2d{-descent_m_per_s, distance_meters * 2 * std::numbers::pi / day_length_sec}.rotate(
          longitude_rad
      );
  const physics::PartColliders shape{
      .polygons = {
          {{-half_height_meters, -half_width_meters},
           {half_height_meters, -half_width_meters},
           {half_height_meters, half_width_meters},
           {-half_height_meters, half_width_meters}}
      }
  };
  const auto id = world.add_craft(
      {"Lander",
       craft::CraftOrbitState{
           "Planet", {Vec2d{distance_meters, 0}.rotate(longitude_rad), velocity_m_per_s}, 0
       },
       {longitude_rad, 0},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  SECTION("passive") {}
  SECTION("controlled") {
    REQUIRE(world.open_control(id));
  }
  const auto settlement = [&](const TickFact &fact) {
    const auto *landed = std::get_if<LandedSettlement>(&fact);
    return landed && landed->craft_id == id;
  };
  bool requested_warp = false;
  int settlements = 0;
  for (int i = 0; i < 1200 && !world.landed_state(id); ++i) {
    const double before_ut_sec = world.ut_sec();
    if (requested_warp) {
      const auto step = world.step();
      INFO((step.blocked ? step.blocked->detail : ""));
      CHECK(step.advanced);
      CHECK(world.ut_sec() > before_ut_sec);
      for (const auto &fact : step.facts) {
        if (!settlement(fact)) continue;
        CHECK_FALSE(step.blocked);
        CHECK(std::get<LandedSettlement>(fact).ut_sec > before_ut_sec);
        CHECK(std::get<LandedSettlement>(fact).ut_sec <= world.ut_sec());
        ++settlements;
      }
      REQUIRE_FALSE(step.blocked);
      continue;
    }
    const auto tick = UniverseTickAccess::tick(world, 1.0 / 60);
    REQUIRE_FALSE(tick.blocked);
    REQUIRE(std::ranges::none_of(tick.facts, settlement));
    const auto *local = test::UniversePhysicsAccess::neighborhood(world, id);
    if (local && local->has_sustained_support(id)) {
      world.submit(StepWarp{20});
      const auto service = world.step(StepRequest::service);
      REQUIRE_FALSE(service.blocked);
      REQUIRE(std::ranges::none_of(service.facts, settlement));
      requested_warp = true;
    }
  }
  REQUIRE(requested_warp);
  REQUIRE(world.landed_state(id));
  CHECK(settlements == 1);
  world.submit(StepWarp{20});
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  CHECK(world.warp().rails_only);
}

TEST_CASE("Thrust wakes landed motion and settles fuel once after a failed wake", "[terrain]") {
  using namespace craft::plugin;
  constexpr double radius_meters = 1000;
  constexpr double thrust_newtons = 600;
  constexpr double dt_sec = 0.06;
  Universe world({
      .bodies = {{"Ground", radius_meters, 8, 100, {}}},
      .resources = {{"Fuel", "Fuel", 1.0, craft::ResourceFlow::stage}},
      .physics = {.enabled = true},
  });
  TerrainProfile terrain{"Ground", radius_meters};
  const Vec2d position_meters{radius_meters + terrain.elevation(0) + 1.4, 0};
  const physics::PartColliders shape{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  const auto id = world.add_craft(
      {"Lander",
       craft::CraftOrbitState{"Ground", {position_meters, {}}, 0},
       {},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, CommandConfig{}},
          {"EnginePlugin", true, EngineConfig{.isp_sec = 100.0, .thrust_newtons = thrust_newtons, .propellant_ratio = {{"Fuel", 1.0}}, .nozzle_angle_rad = std::numbers::pi / 2}},
          {"ResourceContainerPlugin",
           true,
           ResourceConfig{{{"Fuel", 5.0}}, {{"Fuel", 5.0}}, {}}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  const auto session = world.open_control(id);
  REQUIRE(session);
  test::UniversePhysicsAccess::set_landed(
      world, id, {world.body("Ground").id(), position_meters, 0}
  );
  auto &vehicle = *static_cast<CraftAccess &>(world).mutable_craft(id);
  auto observer = std::make_unique<CountSettlement>();
  const auto &counts = *observer;
  craft::test::PartPluginAccess::install(vehicle.part("pod"), std::move(observer));
  const auto *fuel = vehicle.part("pod").get_plugin<ResourcePlugin>()->find_slot("Fuel");
  REQUIRE(fuel);
  world.control(*session)->submit(SetThrottle{1});

  const CoordFrameSnapshot frame{{0, {position_meters, {}}, world.origin_id("Ground")}};
  std::vector<std::unique_ptr<physics::PhysicsNeighborhood>> occupied;
  while (!physics::PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(
        std::make_unique<physics::PhysicsNeighborhood>(world.orbital_origins(), frame)
    );
  const auto blocked = UniverseTickAccess::tick(world, dt_sec);
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->reason == TickBlockReason::world_capacity);
  CHECK(std::ranges::count_if(blocked.facts, [&](const auto &fact) {
          const auto *failure = std::get_if<LandedWakeDiagnostic>(&fact);
          return failure && failure->craft_id == id &&
                 failure->reason == LandedWakeReason::actuation;
        }) == 1);
  CHECK(world.ut_sec() == 0);
  REQUIRE(world.landed_state(id));
  CHECK(fuel->amount_units == 5);
  CHECK(counts.evaluations == 0);
  CHECK(counts.settlements == 0);
  occupied.clear();

  const auto launched = UniverseTickAccess::tick(world, dt_sec);
  INFO((launched.blocked ? launched.blocked->detail : ""));
  REQUIRE_FALSE(launched.blocked);
  CHECK(std::ranges::count_if(launched.facts, [&](const auto &fact) {
          const auto *wake = std::get_if<LandedWake>(&fact);
          return wake && wake->craft_id == id && wake->reason == LandedWakeReason::actuation &&
                 wake->ut_sec == 0 && wake->residence.position_meters == position_meters;
        }) == 1);
  CHECK(world.craft(id).control().throttle() == 1);
  CHECK_FALSE(world.landed_state(id));
  CHECK(counts.evaluations == 1);
  CHECK(counts.settlements == 1);
  CHECK(counts.duration_sec == Catch::Approx(dt_sec));
  CHECK(fuel->amount_units == Catch::Approx(5 - dt_sec * thrust_newtons / (100 * 9.8)));
  const auto sample = world.sample_live_craft(id, world.origin_id("Ground"));
  REQUIRE(sample);
  CHECK(sample->state.position.length() > position_meters.length());
}

TEST_CASE("Encounter admission wakes only the parked craft in the approach", "[terrain]") {
  constexpr double radius_meters = 1000;
  constexpr double day_length_sec = 100;
  Universe world({
      .bodies = {{"Ground", radius_meters, 8, day_length_sec, {}}},
      .physics = {.enabled = true},
  });
  TerrainProfile terrain{"Ground", radius_meters};
  const Vec2d position_meters{radius_meters + terrain.elevation(0) + 1.2, 0};
  const auto body = world.body("Ground").id();
  const auto parked = add_craft(world, position_meters, {});
  const auto neighbor = add_craft(world, position_meters.rotate(0.025), {});
  const auto distant = add_craft(world, -position_meters, {});
  test::UniversePhysicsAccess::set_landed(world, parked, {body, position_meters, 0});
  test::UniversePhysicsAccess::set_landed(
      world, neighbor, {body, position_meters.rotate(0.025), 0.025}
  );
  test::UniversePhysicsAccess::set_landed(
      world, distant, {body, -position_meters, std::numbers::pi}
  );
  const auto visitor_position = position_meters + Vec2d{5, 0};
  const auto visitor = add_craft(
      world,
      visitor_position,
      Vec2d{-12, visitor_position.x * 2 * std::numbers::pi / day_length_sec}
  );

  const auto result = UniverseTickAccess::tick(world, 0.03);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK_FALSE(world.landed_state(parked));
  CHECK(std::ranges::count_if(result.facts, [&](const auto &fact) {
          const auto *wake = std::get_if<LandedWake>(&fact);
          return wake && wake->craft_id == parked && wake->reason == LandedWakeReason::encounter;
        }) == 1);
  const auto *resident = test::UniversePhysicsAccess::neighborhood(world, parked);
  REQUIRE(resident);
  CHECK(resident == test::UniversePhysicsAccess::neighborhood(world, visitor));
  CHECK(resident->has_terrain());
  CHECK(world.landed_state(neighbor));
  CHECK(world.landed_state(distant));
  CHECK_FALSE(test::UniversePhysicsAccess::neighborhood(world, neighbor));
  CHECK_FALSE(test::UniversePhysicsAccess::neighborhood(world, distant));
}

TEST_CASE("Acquiring control wakes a parked craft at its committed pose", "[terrain]") {
  Universe world({
      .bodies = {{"Ground", 1000, 8, 100, {}}},
      .physics = {.enabled = true},
  });
  const Vec2d position_meters{1002, 0};
  const physics::PartColliders shape{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  const auto id = world.add_craft(
      {"Lander",
       craft::CraftOrbitState{"Ground", {position_meters, {}}, 0},
       {},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  test::UniversePhysicsAccess::set_landed(
      world, id, {world.body("Ground").id(), position_meters, 0.3}
  );
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 10).blocked);
  const auto before = *world.sample_live_craft(id);
  REQUIRE(world.open_control(id));
  CHECK_FALSE(world.landed_state(id));
  const auto *resident = test::UniversePhysicsAccess::neighborhood(world, id);
  REQUIRE(resident);
  CHECK(resident->has_terrain());
  const auto after = *world.sample_live_craft(id);
  CHECK(after.ut_sec == before.ut_sec);
  CHECK(after.state == before.state);
  CHECK(resident->assembly_motion(id).center_of_mass.velocity.length() < 1e-8);
  const auto is_wake = [&](const TickFact &fact) {
    const auto *wake = std::get_if<LandedWake>(&fact);
    return wake && wake->craft_id == id && wake->reason == LandedWakeReason::control_acquisition;
  };
  CHECK(std::ranges::count_if(world.step(StepRequest::service).facts, is_wake) == 1);
  CHECK(std::ranges::none_of(world.step(StepRequest::service).facts, is_wake));
}

TEST_CASE("Terrain impact commits before a later rapid craft encounter", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto falling = add_craft(world, {1020, 0}, {-100, 0});
  auto plugin = std::make_unique<CountSettlement>();
  const auto &counts = *plugin;
  auto &vehicle = *static_cast<CraftAccess &>(world).mutable_craft(falling);
  craft::test::PartPluginAccess::install(vehicle.part("pod"), std::move(plugin));
  (void)add_craft(world, {3000, 0}, {});
  (void)add_craft(world, {3400, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.5);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK(world.ut_sec() == Catch::Approx(0.5));
  CHECK(counts.evaluations == 1);
  CHECK(counts.settlements == 1);
  CHECK(counts.duration_sec == Catch::Approx(world.ut_sec()));
  const auto ground = std::ranges::find_if(result.candidates, [&](const auto &event) {
    return event.craft_id == falling && event.instant_ground;
  });
  REQUIRE(ground != result.candidates.end());
  REQUIRE(ground->terrain_contact);
  const auto craft = std::ranges::find_if(result.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact);
  });
  REQUIRE(craft != result.facts.end());
  CHECK(ground->ut_sec < std::get<PartCollision>(*craft).ut_sec);
}

TEST_CASE("Independent ground impacts commit once while a powered craft settles fuel once") {
  using namespace craft::plugin;
  constexpr double radius_meters = 1000;
  constexpr double dt_sec = 0.22;
  Universe world({
      .bodies = {{"Ground", radius_meters, 8, 1e30, {}}},
      .resources = {{"Fuel", "Fuel", 1.0, craft::ResourceFlow::stage}},
      .physics = {.enabled = true},
  });
  TerrainProfile profile{"Ground", radius_meters};
  const physics::PartColliders geometry{
      .polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}
  };
  const auto late = world.add_craft(
      {"Powered pod",
       craft::CraftOrbitState{"Ground", {{radius_meters + profile.elevation(0) + 2.4, 0}, {-8, 0}}, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {},
         {{"CommandPlugin", true, CommandConfig{}},
          {"EnginePlugin", true, EngineConfig{.isp_sec = 100.0, .thrust_newtons = 9.8, .propellant_ratio = {{"Fuel", 1.0}}, .nozzle_angle_rad = std::numbers::pi / 2}},
          {"ResourceContainerPlugin", true, ResourceConfig{{{"Fuel", 5.0}}, {{"Fuel", 5.0}}, {}}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  double early_clearance_meters = 1.4;
  double early_speed_m_per_s = 8;
  SECTION("ordinary impact") {}
  SECTION("rapid impact") {
    early_clearance_meters = 6;
    early_speed_m_per_s = 300;
  }
  const auto early = add_craft(
      world,
      {0, radius_meters + profile.elevation(std::numbers::pi / 2) + early_clearance_meters},
      {0, -early_speed_m_per_s}
  );
  const auto control = world.open_control(late);
  REQUIRE(control);
  world.control(*control)->submit(SetThrottle{1});
  auto observer = std::make_unique<CountSettlement>();
  const auto &counts = *observer;
  auto &powered = *static_cast<CraftAccess &>(world).mutable_craft(late);
  craft::test::PartPluginAccess::install(powered.part("pod"), std::move(observer));
  const auto result = UniverseTickAccess::tick(world, dt_sec);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK(counts.evaluations == 1);
  CHECK(counts.settlements == 1);
  CHECK(counts.duration_sec == Catch::Approx(dt_sec));
  const auto *tank = powered.part("pod").get_plugin<ResourcePlugin>();
  REQUIRE(tank);
  const auto *fuel = tank->find_slot("Fuel");
  REQUIRE(fuel);
  CHECK(fuel->amount_units == Catch::Approx(5.0 - dt_sec / 100).margin(1e-10));

  std::vector<const TerrainContact *> impacts;
  for (const auto &fact : result.facts)
    if (const auto *impact = std::get_if<TerrainContact>(&fact)) impacts.push_back(impact);
  std::string impact_history;
  for (const auto *impact : impacts)
    impact_history += " craft " + std::to_string(static_cast<int>(impact->part.craft)) +
                      " at " + std::to_string(impact->ut_sec) + " closing " +
                      std::to_string(impact->closing_speed_meters_per_sec);
  INFO(impact_history);
  REQUIRE(impacts.size() == 2);
  CHECK(impacts[0]->part.craft == early);
  CHECK(impacts[1]->part.craft == late);
  CHECK(impacts[0]->ut_sec < impacts[1]->ut_sec);
  for (const auto *impact : impacts) {
    CHECK(impact->first_impact);
    CHECK_FALSE(impact->sustained_support);
    CHECK(impact->terrain.body == world.body("Ground").id());
    CHECK(impact->part.part == craft::PartId("pod"));
    CHECK(impact->closing_speed_meters_per_sec > 5);
    CHECK(impact->outward_normal.length() == Catch::Approx(1).margin(1e-5));
    CHECK(impact->frame.origin.epoch == impact->ut_sec);
    CHECK(std::isinf(impact->airborne_sec));
  }
}

TEST_CASE("Orbital terrain strikes stop at the surface before the end of the step", "[terrain]") {
  constexpr double radius_meters = 1000;
  Universe world({
      .bodies = {{"Ground", radius_meters, 8, 1e30, {}}},
      .physics = {.enabled = true},
  });
  Vec2d position_meters;
  Vec2d velocity_m_per_s;
  double dt_sec;
  SECTION("direct orbital strike") {
    position_meters = {1250, 0};
    velocity_m_per_s = {-1500, 600};
    dt_sec = 0.2;
  }
  SECTION("both ends of the interval lie outside the planet") {
    position_meters = {1250, 300};
    velocity_m_per_s = {-2e7, 0};
    dt_sec = 0.000125;
    REQUIRE((position_meters + dt_sec * velocity_m_per_s).length() > radius_meters + 10);
  }
  const auto id = add_craft(world, position_meters, velocity_m_per_s);
  const auto result = UniverseTickAccess::tick(world, dt_sec);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK(world.ut_sec() == Catch::Approx(dt_sec));
  REQUIRE(std::ranges::count_if(result.candidates, &TimedEventCandidate::instant_ground) == 1);
  const auto event = std::ranges::find_if(result.candidates, &TimedEventCandidate::instant_ground);
  CHECK(event->ut_sec > 0);
  CHECK(event->ut_sec < dt_sec);
  const auto *local = test::UniversePhysicsAccess::neighborhood(world, id);
  REQUIRE(local);
  CHECK(local->has_terrain());
  const auto state = world.sample_live_craft(id, world.origin_id("Ground"))->state;
  CHECK(state.velocity.length() < 1);
  TerrainProfile terrain{"Ground", radius_meters};
  const auto longitude_rad = std::atan2(state.position.y, state.position.x);
  const auto clearance_meters =
      state.position.length() - radius_meters - terrain.elevation(longitude_rad);
  CHECK(clearance_meters > 0.5);
  CHECK(clearance_meters < 3);
}

TEST_CASE("A grazing flight strikes terrain with both endpoints above the relief", "[terrain]") {
  constexpr double radius_meters = 1000;
  TerrainProfile profile{"Ground", radius_meters};
  std::int64_t highest = 0;
  for (std::int64_t i = 1; i < profile.sample_count(); ++i)
    if (profile.sample(i) > profile.sample(highest)) highest = i;
  const auto longitude_rad = 2 * std::numbers::pi * highest / profile.sample_count();
  const auto altitude_meters = radius_meters + profile.sample(highest) - 0.25;
  const auto position = Vec2d{altitude_meters, -200}.rotate(longitude_rad);
  const auto velocity = Vec2d{0, 1600}.rotate(longitude_rad);
  Universe world({
      .bodies = {{"Ground", radius_meters, 0.01, 1e30, {}}},
      .physics = {.enabled = true},
  });
  const auto id = add_craft(world, position, velocity);
  const auto result = UniverseTickAccess::tick(world, 0.25);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  const auto event = std::ranges::find_if(result.facts, [](const auto &fact) {
    const auto *contact = std::get_if<TerrainContact>(&fact);
    return contact && contact->response == CollisionResponse::instant;
  });
  REQUIRE(event != result.facts.end());
  const auto &impact = std::get<TerrainContact>(*event);
  CHECK(impact.part.craft == id);
  CHECK(impact.incoming_m_per_s.length() == Catch::Approx(1600).margin(1));
  CHECK(impact.closing_speed_meters_per_sec < 1100);
  CHECK(world.sample_live_craft(id)->state.velocity.length() < 1);
}

TEST_CASE("A rapid terrain strike localizes across the longitude seam", "[terrain]") {
  constexpr double radius_meters = 1000;
  TerrainProfile profile{"Ground", radius_meters};
  Universe world({
      .bodies = {{"Ground", radius_meters, 0.01, 1e30, {}}},
      .physics = {.enabled = true},
  });
  (void)add_craft(world, {radius_meters + profile.elevation(0) + 20, -50}, {-1000, 2600});
  const auto result = UniverseTickAccess::tick(world, 0.025);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  const auto event = std::ranges::find_if(result.facts, [](const TickFact &fact) {
    const auto *contact = std::get_if<TerrainContact>(&fact);
    return contact && contact->response == CollisionResponse::instant;
  });
  REQUIRE(event != result.facts.end());
  const auto &impact = std::get<TerrainContact>(*event);
  CHECK(impact.terrain.index >= 0);
  CHECK(impact.terrain.index < profile.sample_count());
  CHECK((impact.terrain.index < 5 || impact.terrain.index >= profile.sample_count() - 5));
  CHECK(impact.outward_normal.length() == Catch::Approx(1));
}

TEST_CASE("A spinning craft publishes one crash for simultaneous terrain contacts", "[terrain]") {
  constexpr double radius_meters = 1000;
  TerrainProfile profile{"Ground", radius_meters};
  Universe world({
      .bodies = {{"Ground", radius_meters, 0.001, 1e30, {}}},
      .physics = {.enabled = true},
  });
  const auto id = world.add_craft(
      {"Spinning vehicle",
       craft::CraftOrbitState{"Ground", {{radius_meters + profile.elevation(0) + 1, 0}, {}}, 0},
       {},
       {{"Left", "left", "Left", {}, 0, {}, {}}, {"Right", "right", "Right", {}, 0, {}, {}}}},
      {{"Left", "Left", 10, true, {}, {}, {.polygons = {{{0, -2}, {0.1, -1}, {0, -1}}}}},
       {"Right", "Right", 10, true, {}, {}, {.polygons = {{{0, -2}, {0, -1}, {-0.1, -1}}}}}}
  );
  auto &vehicle = *static_cast<CraftAccess &>(world).mutable_craft(id);
  constexpr double spin_rad_per_s = -80;
  vehicle.newtonian().set_solved_attitude(
      0, spin_rad_per_s, spin_rad_per_s * vehicle.mass_properties().moment_of_inertia_kg_m2
  );
  const auto result = UniverseTickAccess::tick(world, 0.025);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  const auto first_impact = [](const TickFact &fact) {
    const auto *ground = std::get_if<TerrainContact>(&fact);
    return ground && ground->first_impact;
  };
  REQUIRE(std::ranges::count_if(result.facts, first_impact) == 1);
  const auto &impact = std::get<TerrainContact>(*std::ranges::find_if(result.facts, first_impact));
  CHECK(impact.response == CollisionResponse::instant);
  CHECK(std::ranges::any_of(impact.simultaneous, [&](const auto &point) {
    return point.part != impact.part.part;
  }));
  CHECK(vehicle.newtonian().angular_velocity_rad_per_s() == Catch::Approx(0).margin(0.001));
  app::GameUpdate update;
  update.facts = result.facts;
  const view::camera::State camera{id};
  CHECK(
      update.collision_announcements(world, view::ViewMode::flight, camera, {800, 600}) ==
      std::vector<std::string>{"Spinning vehicle crashed into Ground"}
  );
}

TEST_CASE("Rapid terrain contact preserves a resident assembly representation", "[terrain]") {
  constexpr double radius_meters = 1000;
  Universe world({
      .bodies = {{"Ground", radius_meters, 8, 1e30, {}}},
      .physics = {.enabled = true},
  });
  const auto id = add_craft(world, {1050, 0}, {-1200, 0});
  auto expected = CollisionRepresentation::detailed;
  SECTION("detailed with uncertain solver motion") {
    test::UniversePhysicsAccess::enable(
        world, id, id, world.craft(id).part_colliders(), {5, 4, 0.6f, 0.6f}, {100, 10}, 4
    );
    auto &vehicle = *static_cast<CraftAccess &>(world).mutable_craft(id);
    vehicle.newtonian().apply_force_at_part(0, {}, {-100, 0});
  }
  SECTION("compound") {
    expected = CollisionRepresentation::compound;
    (void)add_craft(world, {1050, 4}, {-1200, 0});
    REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.001).blocked);
  }
  const auto *before = test::UniversePhysicsAccess::neighborhood(world, id);
  REQUIRE(before);
  CHECK(before->representation() == expected);
  const auto result = UniverseTickAccess::tick(world, 0.05);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  const auto *after = test::UniversePhysicsAccess::neighborhood(world, id);
  REQUIRE(after);
  CHECK(after->has_terrain());
  CHECK(after->representation() == expected);
  if (expected == CollisionRepresentation::detailed) {
    CHECK(std::ranges::any_of(result.facts, [&](const auto &fact) {
      const auto *diagnostic = std::get_if<TerrainCollisionDiagnostic>(&fact);
      return diagnostic && diagnostic->craft_id == id &&
             diagnostic->reason == TerrainForecast::Fallback::solver_motion;
    }));
  }
}

TEST_CASE(
    "A failed second terrain handoff can retry without publishing the first strike again",
    "[terrain]"
) {
  Universe world({
      .bodies = {{"Ground", 1000, 8, 1e30, {}}},
      .physics = {.enabled = true},
  });
  const auto first = add_craft(world, {1020, 0}, {-600, 0});
  const auto second = add_craft(world, {-1060, 0}, {600, 0});
  const CoordFrameSnapshot frame{{0, {{1020, 0}, {}}, world.origin_id("Ground")}};
  std::vector<std::unique_ptr<physics::PhysicsNeighborhood>> occupied;
  while (!physics::PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(
        std::make_unique<physics::PhysicsNeighborhood>(world.orbital_origins(), frame)
    );
  REQUIRE_FALSE(occupied.empty());
  occupied.pop_back();
  const auto first_impact = [](const TickFact &fact) {
    const auto *contact = std::get_if<TerrainContact>(&fact);
    return contact && contact->first_impact;
  };
  const auto blocked = UniverseTickAccess::tick(world, 0.15);
  INFO((blocked.blocked ? blocked.blocked->detail : ""));
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->craft_id == second);
  REQUIRE(std::ranges::count_if(blocked.facts, first_impact) == 1);
  const auto &committed =
      std::get<TerrainContact>(*std::ranges::find_if(blocked.facts, first_impact));
  CHECK(committed.part.craft == first);
  CHECK(committed.ut_sec < world.ut_sec());
  occupied.clear();
  const auto retry = UniverseTickAccess::tick(world, 0.15 - world.ut_sec());
  INFO((retry.blocked ? retry.blocked->detail : ""));
  REQUIRE_FALSE(retry.blocked);
  REQUIRE(std::ranges::count_if(retry.facts, first_impact) == 1);
  const auto &retried = std::get<TerrainContact>(*std::ranges::find_if(retry.facts, first_impact));
  CHECK(retried.part.craft == second);
  CHECK(retried.ut_sec > committed.ut_sec);
}

TEST_CASE("A loaded craft carries touchdown eligibility through bounces until support") {
  Universe world({.bodies = {{"Ground", 1000, 8, 1e30, {}}}});
  const auto id = add_craft(world, {1100, 0}, {});
  const auto contacts_at = [&](double ut_sec, bool supported) {
    TerrainContact contact{};
    contact.terrain.body = world.body("Ground").id();
    contact.part = {id, craft::PartId("pod")};
    contact.ut_sec = ut_sec;
    contact.first_impact = !supported;
    contact.sustained_support = supported;
    contact.normal_impulse_newton_sec = 1;
    physics::NeighborhoodContactSample sample{};
    sample.start_ut_sec = ut_sec;
    sample.end_ut_sec = ut_sec + 0.01;
    sample.terrain.push_back(contact);
    return test::UniversePhysicsAccess::publish_contacts(world, std::move(sample));
  };
  const auto initial = contacts_at(0.3, false);
  REQUIRE(initial.size() == 1);
  CHECK(std::isinf(std::get<TerrainContact>(initial.front()).airborne_sec));
  const auto bounce = contacts_at(0.8, false);
  REQUIRE(bounce.size() == 1);
  CHECK(std::get<TerrainContact>(bounce.front()).airborne_sec == Catch::Approx(0.5));
  const auto settled = contacts_at(1.1, true);
  REQUIRE(settled.size() == 1);
  const auto &touchdown = std::get<TerrainContact>(settled.front());
  CHECK(touchdown.sustained_support);
  CHECK_FALSE(touchdown.first_impact);
  CHECK(std::isinf(touchdown.airborne_sec));
  CHECK(touchdown.ut_sec == Catch::Approx(1.11));
  CHECK(contacts_at(1.2, true).empty());
}

TEST_CASE("Terrain already requiring attention blocks without repeating advancement", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}});
  const auto craft = add_craft(world, {990, 0}, {10, 0});
  for (int attempt = 0; attempt < 2; ++attempt) {
    const auto result = UniverseTickAccess::tick(world, 1);
    REQUIRE(result.blocked);
    CHECK(result.blocked->reason == TickBlockReason::terrain_unresolved);
    CHECK(result.blocked->craft_id == craft);
    CHECK(world.ut_sec() == 0);
    CHECK(result.facts.empty());
    CHECK(std::ranges::any_of(result.candidates, [](const TimedEventCandidate &event) {
      return event.reason == TimedEventReason::coverage_limit && event.ut_sec == 0;
    }));
  }
}

TEST_CASE("An instant craft impulse exposes a new terrain candidate", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {1040, 0}, {10, 0});
  const auto striker = add_craft(world, {1065, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.2);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  auto contacts = result.facts | std::views::filter([](const TickFact &fact) {
                    const auto *collision = std::get_if<PartCollision>(&fact);
                    return collision && collision->response == CollisionResponse::instant;
                  });
  CHECK(std::ranges::distance(contacts) == 1);
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return (event.craft_id == target || event.craft_id == striker) && event.body &&
           event.reason == TimedEventReason::localized_collision;
  }));
}

TEST_CASE("An outward impulse at a terrain limit exposes a new craft candidate", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto approaching = add_craft(world, {1020, 0}, {-100, 0});
  const auto peer = add_craft(world, {1100, 0}, {});
  const CoordFrameSnapshot frame{{0, {{1020, 0}, {}}, world.origin_id("Ground")}};
  std::vector<std::unique_ptr<physics::PhysicsNeighborhood>> occupied;
  while (!physics::PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(
        std::make_unique<physics::PhysicsNeighborhood>(world.orbital_origins(), frame)
    );
  REQUIRE(UniverseTickAccess::tick(world, 0.5).blocked);
  occupied.clear();
  const auto before = world.sample_live_craft(approaching).value();
  UniverseTickAccess::install_seed(
      world,
      approaching,
      {world.ut_sec(),
       {before.state.position + Vec2d{0.001, 0}, {1000, 0}},
       before.output_origin_id}
  );
  UniverseTickAccess::publish_at_current_ut(world);
  const auto response = UniverseTickAccess::tick(world, 0.12);
  REQUIRE_FALSE(response.blocked);
  CHECK(std::ranges::any_of(response.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == approaching && event.peer == peer &&
           event.reason == TimedEventReason::localized_collision;
  }));
}

TEST_CASE("Equal-time contacts on one craft remain visible together", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {3000, 0}, {});
  const auto first = add_craft(world, {3000, 400}, {0, -1000});
  const auto second = add_craft(world, {3000, -400}, {0, 1000});
  const auto result = UniverseTickAccess::tick(world, 0.43);
  REQUIRE_FALSE(result.blocked);
  auto events =
      result.candidates | std::views::filter([&](const TimedEventCandidate &event) {
        return event.craft_id == target && event.reason == TimedEventReason::localized_collision;
      });
  REQUIRE(std::ranges::distance(events) == 2);
  CHECK((*events.begin()).peer == first);
  CHECK((*std::next(events.begin())).peer == second);
  CHECK((*events.begin()).ut_sec == (*std::next(events.begin())).ut_sec);
}

TEST_CASE("A current terrain contact stays visible with a rapid craft contact", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {990, 0}, {});
  const auto striker = add_craft(world, {992, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.1);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK(world.ut_sec() == Catch::Approx(0.1));
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == target && event.body && event.terrain_contact && event.ut_sec == 0;
  }));
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == target && event.peer == striker &&
           event.reason == TimedEventReason::localized_collision && event.ut_sec == 0;
  }));
  CHECK(std::ranges::count_if(result.facts, [](const TickFact &fact) {
          const auto *collision = std::get_if<PartCollision>(&fact);
          return collision && collision->contact_phase == ContactPhase::first_impact;
        }) == 1);
}

} // namespace
