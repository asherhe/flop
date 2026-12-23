#include <chrono>
#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/world/atmospheric_motion.hpp"
#include "flop/world/universe.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using flop::world::test::UniversePhysicsAccess;
using flop::world::test::UniverseTickAccess;

constexpr double radius_meters = 3e6;
constexpr double extent_meters = 80000;
constexpr double day_sec = 86400;
constexpr double gravity_m_per_s2 = 9.8;
constexpr double mu = gravity_m_per_s2 * radius_meters * radius_meters;

Universe make_universe(bool physics = false) {
  return Universe{{
      .bodies =
          {{"Hamswell",
            radius_meters,
            gravity_m_per_s2,
            day_sec,
            {},
            false,
            AtmosphereConfig{101325, 5000, extent_meters}}},
      .resources = {{"Fuel", "Fuel", 1.0, craft::ResourceFlow::stage}},
      .physics = {.enabled = physics},
  }};
}

CraftId add_capsule(
    Universe &universe,
    orbit::StateVectors state,
    double angle_rad = 0,
    double momentum_kg_m2_per_s = 0,
    bool stable = true,
    bool controlled = false
) {
  craft::PartTypeConfig pod{"Pod", "Pod", 800, true, {}, {}};
  pod.colliders.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
  pod.aero = {{0, 1}, 0.2, 0.8, 1.4, {0, stable ? -0.8 : 0.8}, 0.2};
  craft::CraftConfig config{
      "Capsule",
      craft::CraftOrbitState{"Hamswell", state, universe.ut_sec()},
      {angle_rad, momentum_kg_m2_per_s},
      {{"Pod", "pod", "Pod", {}, 0, {}, {}}},
  };
  config.plugins_resolved = true;
  if (controlled)
    config.parts.front().plugins.push_back({"CommandPlugin", true, craft::plugin::CommandConfig{}});
  return universe.add_craft(std::move(config), {pod});
}

CraftId add_rocket(
    Universe &universe, double angle_rad = -std::numbers::pi / 2, bool stable = true
) {
  const auto box = [](double half_height_meters) {
    return physics::PartColliders{
        .polygons = {
            {{-1, -half_height_meters},
             {1, -half_height_meters},
             {1, half_height_meters},
             {-1, half_height_meters}}
        },
    };
  };
  std::vector<craft::PartTypeConfig> types{
      {"Pod",
       "Pod",
       800,
       true,
       {{"bottom", {0, -1}}},
       {},
       box(1),
       {{0, 1}, 0.24, 0.65, 0.60, {}, 0.12}},
      {"Tank",
       "Tank",
       600,
       true,
       {{"top", {0, 1}}, {"bottom", {0, -1}}},
       {},
       box(1),
       {{0, 1}, 0.09, 0.18, 1.30, {}, 0.20}},
      {"Engine",
       "Engine",
       1200,
       true,
       {{"top", {0, 0.75}}},
       {},
       box(0.75),
       {{0, 1}, 0.12, 0.85, 2.60, {0, -0.50}, 0.60}},
  };
  if (!stable) std::swap(types.front().aero.transverse_m2, types.back().aero.transverse_m2);
  TerrainProfile terrain("Hamswell", radius_meters);
  const auto distance = radius_meters + terrain.elevation(0) + 2.6;
  const auto &body = universe.body("Hamswell");
  const Vec2d position{distance, 0};
  craft::CraftConfig config{
      "Rocket",
      craft::CraftOrbitState{"Hamswell", {position, body.air_velocity_m_per_s(position)}, 0},
      {angle_rad, 0},
      {
          {"Pod",
           "pod",
           "Pod",
           {},
           0,
           {{"bottom", "tank", "top"}},
           {{"CommandPlugin", true, craft::plugin::CommandConfig{}},
            {"ReactionWheelPlugin", true, craft::plugin::ReactionWheelConfig{5000}}}},
          {"Tank",
           "tank",
           "Tank",
           {0, -2},
           0,
           {{"top", "pod", "bottom"}, {"bottom", "engine", "top"}},
           {{"ResourceContainerPlugin",
             true,
             craft::plugin::ResourceConfig{{{"Fuel", 6000}}, {{"Fuel", 6000}}, {}}}}},
          {"Engine",
           "engine",
           "Engine",
           {0, -3.75},
           0,
           {{"top", "tank", "bottom"}},
           {{"EnginePlugin",
             true,
             craft::plugin::EngineConfig{1000, 100000, {0, 1}, {{"Fuel", 1}}}}}},
      },
  };
  config.plugins_resolved = true;
  return universe.add_craft(std::move(config), types);
}

orbit::OrbitPatchSegments nominal(const Universe &universe, CraftId id, double end_ut) {
  const auto seed = universe.craft(id).orbit_state();
  return {{{seed, universe.ut_sec(), end_ut}}, end_ut};
}

} // namespace

TEST_CASE("Passive atmospheric advancement agrees with predicted tumbling motion", "[atmosphere]") {
  auto universe = make_universe();
  const auto id = add_capsule(universe, {{radius_meters + 32000, 0}, {-25, 2600}}, 0.2, 20);
  constexpr double end_ut = 30;
  const auto prediction = universe.predict_atmosphere(id, nominal(universe, id, end_ut), end_ut);
  REQUIRE(prediction);
  REQUIRE(prediction->passage.back().epoch == end_ut);
  const auto result = UniverseTickAccess::tick(universe, end_ut);
  REQUIRE_FALSE(result.blocked);
  CHECK(universe.ut_sec() == end_ut);
  const auto actual = universe.sample_live_craft(id).value();
  CHECK(actual.state.position.approx(prediction->passage.back().state.position, 0, 0.5));
  CHECK(actual.state.velocity.approx(prediction->passage.back().state.velocity, 0, 0.05));
  CHECK(std::abs(universe.craft(id).newtonian().angular_momentum_kg_m2_per_s() - 20) > 1);
}

TEST_CASE(
    "Atmospheric aerocapture connects the outgoing orbit at the common state", "[atmosphere]"
) {
  auto universe = make_universe();
  const double shell = radius_meters + extent_meters;
  const double escape_speed_m_per_s = std::sqrt(2 * mu / shell) + 0.15;
  const double tangential_speed_m_per_s =
      std::sqrt(escape_speed_m_per_s * escape_speed_m_per_s - 520 * 520);
  const auto id = add_capsule(universe, {{shell, 0}, {-520, tangential_speed_m_per_s}}, 0.0);
  const auto &seed = universe.craft(id).orbit_state();
  CHECK(std::isinf(orbit::geometry(mu, seed).apoapsis));
  constexpr double end_ut = 1000;
  const auto prediction = universe.predict_atmosphere(id, nominal(universe, id, end_ut), end_ut);
  REQUIRE(prediction);
  REQUIRE_FALSE(prediction->outgoing.patches.empty());
  const auto &last = prediction->passage.back();
  CHECK(last == prediction->outgoing.patches.front().orbit);
  CHECK(std::abs(last.state.position.length() - shell) < 1e-3);
  CHECK(last.state.position.dot(last.state.velocity) > 0);
  CHECK(std::isfinite(orbit::geometry(mu, last).apoapsis));
  const auto result = UniverseTickAccess::tick(universe, last.epoch + 1);
  REQUIRE_FALSE(result.blocked);
  const auto actual = universe.sample_live_craft(id).value();
  const auto expected = orbit::UniversalPropagator(mu, last).state_at(actual.ut_sec);
  CHECK(actual.state.position.approx(expected.position, 0, 1));
  CHECK(actual.state.velocity.approx(expected.velocity, 0, 0.1));
  CHECK(
      orbit::geometry(mu, {actual.ut_sec, actual.state, actual.output_origin_id}).apoapsis ==
      Catch::Approx(orbit::geometry(mu, last).apoapsis).epsilon(0.02)
  );
}

TEST_CASE("Controlled entry clamps rails warp at Hamswell's atmospheric boundary", "[atmosphere]") {
  auto universe = make_universe(true);
  const auto shell = radius_meters + extent_meters;
  const auto id = add_capsule(universe, {{shell + 1000, 0}, {-260, 224}}, 0, 0, true, true);
  REQUIRE(universe.open_control(id));
  const auto seed = universe.craft(id).orbit_state();
  const auto crossing = atmospheric_entry_ut(universe.body("Hamswell"), seed, 0, 10);
  REQUIRE(crossing);
  universe.submit(StepWarp{8});
  const auto result = universe.step(StepRequest::due);
  REQUIRE_FALSE(result.blocked);
  CHECK(universe.warp().warp == 20);
  CHECK(universe.ut_sec() == Catch::Approx(*crossing).margin(1e-6));
  const auto actual = universe.sample_live_craft(id).value();
  CHECK(actual.state.approx(orbit::UniversalPropagator(mu, seed).state_at(*crossing)));
  REQUIRE_FALSE(universe.step(StepRequest::due).blocked);
  CHECK(UniversePhysicsAccess::neighborhood(universe, id));
}

TEST_CASE("Bound craft lose orbital energy on successive atmospheric passes", "[atmosphere]") {
  auto universe = make_universe();
  const auto shell = radius_meters + extent_meters;
  const auto id = add_capsule(universe, {{shell, 0}, {-60, 5530}});
  const auto &body = universe.body("Hamswell");
  const auto before = universe.craft(id).orbit_state();
  const auto orbital_energy = [](const orbit::StateVectors &state) {
    return state.velocity.dot(state.velocity) / 2 - mu / state.position.length();
  };
  const auto motion = universe.predict_atmosphere(id, nominal(universe, id, 1000), 1000);
  REQUIRE(motion);
  REQUIRE_FALSE(motion->outgoing.patches.empty());
  const auto first_exit = motion->passage.back().epoch;
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, first_exit + 1).blocked);
  const auto first = universe.sample_live_craft(id).value();
  CHECK(orbital_energy(first.state) < orbital_energy(before.state));
  const auto next = atmospheric_entry_ut(
      body, {first.ut_sec, first.state, first.output_origin_id}, first.ut_sec, first.ut_sec + 7000
  );
  REQUIRE(next);
  CHECK(*next > first_exit + 500);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, *next + 80 - universe.ut_sec()).blocked);
  CHECK(orbital_energy(universe.sample_live_craft(id)->state) < orbital_energy(first.state));
}

TEST_CASE("A disposal forecast terminates at Hamswell terrain", "[atmosphere]") {
  auto universe = make_universe(true);
  const auto id = add_capsule(universe, {{radius_meters + 2500, 0}, {-65, 215}}, 0);
  constexpr double end_ut = 180;
  const auto prediction = universe.predict_atmosphere(id, nominal(universe, id, end_ut), end_ut);
  REQUIRE(prediction);
  REQUIRE(prediction->outgoing.patches.empty());
  const auto hit = prediction->passage.back();
  REQUIRE(hit.epoch < end_ut);
  TerrainProfile terrain("Hamswell", radius_meters);
  const double longitude = std::atan2(hit.state.position.y, hit.state.position.x) -
                           universe.body("Hamswell").rotation().angle_rad(hit.epoch);
  CHECK(
      hit.state.position.length() - radius_meters ==
      Catch::Approx(terrain.elevation(longitude)).margin(0.01)
  );
  const auto result = UniverseTickAccess::tick(universe, hit.epoch + 3);
  REQUIRE_FALSE(result.blocked);
  CHECK(universe.landed_state(id));
}

TEST_CASE(
    "A piloted rocket launches through Hamswell air and raises its periapsis", "[atmosphere]"
) {
  auto universe = make_universe(true);
  const auto id = add_rocket(universe);
  const auto session = universe.open_control(id);
  REQUIRE(session);
  const auto body = universe.body("Hamswell").id();
  const auto start = universe.sample_live_craft(id).value().state.position;
  UniversePhysicsAccess::set_landed(universe, id, {body, start, -std::numbers::pi / 2});
  bool cleared_atmosphere = false;
  double highest_altitude_meters = 0;
  for (int i = 0; i < 12000; ++i) {
    const auto &craft = universe.craft(id);
    const auto sample = universe.sample_live_craft(id).value();
    const auto position = sample.state.position;
    const auto altitude = position.length() - radius_meters;
    highest_altitude_meters = std::max(highest_altitude_meters, altitude);
    const auto geometry =
        orbit::geometry(mu, {sample.ut_sec, sample.state, sample.output_origin_id});
    cleared_atmosphere |= altitude >= extent_meters;
    if (cleared_atmosphere && geometry.periapsis > radius_meters + extent_meters &&
        std::isfinite(geometry.apoapsis)) {
      CAPTURE(sample.ut_sec, altitude, geometry.periapsis, geometry.apoapsis);
      CHECK_FALSE(universe.landed_state(id));
      constexpr double initial_mass_kg = 8600;
      constexpr double propellant_flow_kg_per_s = 100000.0 / (1000.0 * gravity_m_per_s2);
      CHECK(
          craft.mass_properties().total_mass_kg ==
          Catch::Approx(initial_mass_kg - sample.ut_sec * propellant_flow_kg_per_s).margin(0.01)
      );
      return;
    }
    const auto radial_heading = std::atan2(position.y, position.x);
    const auto radial_speed = position.dot(sample.state.velocity) / position.length();
    const auto tangential_speed = position.cross(sample.state.velocity) / position.length();
    const auto target_radial_speed = std::clamp((126000 - altitude) / 120, -50.0, 600.0);
    const auto gravity_loss =
        mu / position.dot(position) - tangential_speed * tangential_speed / position.length();
    const auto thrust_acceleration = 100000 / craft.mass_properties().total_mass_kg;
    const auto pitch = std::acos(
        std::clamp(
            (gravity_loss + (target_radial_speed - radial_speed) / 60) / thrust_acceleration,
            -0.2,
            1.0
        )
    );
    const auto attitude = radial_heading + pitch - std::numbers::pi / 2;
    const auto error =
        std::remainder(attitude - craft.newtonian().angle_rad(), 2 * std::numbers::pi);
    const auto steering =
        std::clamp(5 * error - 2 * craft.newtonian().angular_velocity_rad_per_s(), -1.0, 1.0);
    universe.control(*session)->hold(HeldInput{1.0, 0, steering});
    const auto result = UniverseTickAccess::interval(universe, 0.1, false, true);
    if (result.blocked) {
      INFO(
          "ut=" << sample.ut_sec << " altitude=" << altitude << " pitch=" << pitch
                << " error=" << error
      );
      REQUIRE_FALSE(result.blocked);
    }
  }
  CAPTURE(highest_altitude_meters);
  FAIL("The launch did not reach a bound orbit above the atmosphere");
}

TEST_CASE(
    "The launch stack weathercocks with aft drag and diverges with forward drag", "[atmosphere]"
) {
  const auto angle_to_airflow = [](bool stable) {
    auto universe = make_universe(true);
    const auto &body = universe.body("Hamswell");
    const auto id = add_rocket(universe, -std::numbers::pi / 2 + 0.08, stable);
    const Vec2d position{radius_meters + 6500, 0};
    UniverseTickAccess::install_seed(
        universe,
        id,
        {0,
         {position, body.air_velocity_m_per_s(position) + Vec2d{270, 0}},
         universe.origin_id(body.name())}
    );
    UniverseTickAccess::publish_at_current_ut(universe);
    REQUIRE(universe.open_control(id));
    for (int i = 0; i < 90; ++i)
      REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0 / 60).blocked);
    const auto state = universe.sample_live_craft(id)->state;
    const auto flow = state.velocity - body.air_velocity_m_per_s(state.position);
    return std::abs(
        std::remainder(
            universe.craft(id).newtonian().angle_rad() + std::numbers::pi / 2 -
                std::atan2(flow.y, flow.x),
            2 * std::numbers::pi
        )
    );
  };
  const auto stable_angle = angle_to_airflow(true);
  const auto unstable_angle = angle_to_airflow(false);
  CHECK(stable_angle < 0.15);
  CHECK(unstable_angle > stable_angle + 0.15);
}

TEST_CASE("Controlled descent reaches ordinary terrain support in Hamswell air", "[atmosphere]") {
  auto universe = make_universe(true);
  const auto &body = universe.body("Hamswell");
  TerrainProfile terrain(body.name(), radius_meters);
  const Vec2d position{radius_meters + terrain.elevation(0) + 8, 0};
  const auto id = add_capsule(
      universe,
      {position, body.air_velocity_m_per_s(position) + Vec2d{-3, 0}},
      -std::numbers::pi / 2,
      0,
      true,
      true
  );
  REQUIRE(universe.open_control(id));
  for (int i = 0; i < 240; ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0 / 60).blocked);
    if (universe.landed_state(id)) break;
  }
  CHECK((universe.landed_state(id) || universe.craft_has_sustained_support(id)));
}

TEST_CASE("Live atmospheric flight distinguishes stable and unstable trim", "[atmosphere]") {
  const auto fly = [](bool stable) {
    auto universe = make_universe(true);
    const auto id =
        add_capsule(universe, {{radius_meters + 3000, 0}, {0, 355}}, 0.07, 0, stable, true);
    REQUIRE(universe.open_control(id));
    const auto geometry = universe.craft(id).part_colliders();
    UniversePhysicsAccess::enable(universe, id, id, geometry, {5, 4, 0.6f, 0.6f}, {100, 10}, 4);
    const auto warp = universe.step(StepRequest::service);
    REQUIRE_FALSE(warp.blocked);
    CHECK(std::ranges::any_of(universe.warp().limits, [](const auto &limit) {
      return limit.reason == WarpLimitReason::atmosphere && limit.ceiling == 20;
    }));
    for (int i = 0; i < 60; ++i)
      REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0 / 60).blocked);
    REQUIRE(universe.ut_sec() == Catch::Approx(1));
    const auto &craft = universe.craft(id);
    return std::abs(craft.newtonian().angle_rad());
  };
  CHECK(fly(true) < fly(false));
}

TEST_CASE(
    "Atmospheric prediction reports churn and simultaneous integration cost", "[atmosphere]"
) {
  auto universe = make_universe();
  const orbit::StateVectors state{{radius_meters + 42000, 0}, {-75, 4700}};
  const auto first = add_capsule(universe, state, 0.01);
  const auto nearby =
      add_capsule(universe, {state.position, state.velocity + Vec2d{0.01, 0}}, 0.01001);
  constexpr double end_ut = 45;
  const auto before_prediction = std::chrono::steady_clock::now();
  const auto baseline =
      universe.predict_atmosphere(first, nominal(universe, first, end_ut), end_ut);
  const auto perturbed =
      universe.predict_atmosphere(nearby, nominal(universe, nearby, end_ut), end_ut);
  const auto prediction_time = std::chrono::steady_clock::now() - before_prediction;
  REQUIRE(baseline);
  REQUIRE(perturbed);
  REQUIRE(baseline->passage.back().epoch == perturbed->passage.back().epoch);
  const auto displacement =
      (baseline->passage.back().state.position - perturbed->passage.back().state.position).length();
  CHECK(displacement < 2);
  // separate simultaneous examples enough to keep the encounter broadphase clear
  auto fleet = make_universe();
  for (int i = 0; i < 16; ++i) {
    const double longitude = i * 2 * std::numbers::pi / 16;
    add_capsule(
        fleet, {state.position.rotate(longitude), state.velocity.rotate(longitude)}, longitude
    );
  }
  const auto before_fleet = std::chrono::steady_clock::now();
  REQUIRE_FALSE(UniverseTickAccess::tick(fleet, end_ut).blocked);
  const auto fleet_time = std::chrono::steady_clock::now() - before_fleet;
  const auto prediction_ms = std::chrono::duration<double, std::milli>(prediction_time).count();
  const auto fleet_ms = std::chrono::duration<double, std::milli>(fleet_time).count();
  CAPTURE(displacement, prediction_ms, fleet_ms);
  CHECK(fleet.ut_sec() == end_ut);
}
