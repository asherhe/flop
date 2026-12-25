#include <chrono>
#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/view/map_scene.hpp"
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
    bool controlled = false,
    double mass_kg = 800,
    double collider_half_width_meters = 1,
    double angular_damping_m5_per_s = 0.2,
    std::optional<Vec2d> application_point_meters = {}
) {
  craft::PartTypeConfig pod{"Pod", "Pod", mass_kg, true, {}, {}};
  const auto r = collider_half_width_meters;
  pod.colliders.polygons = {{{-r, -r}, {r, -r}, {r, r}, {-r, r}}};
  pod.aero = {
      {0, 1},
      0.2,
      0.8,
      1.4,
      application_point_meters.value_or(Vec2d{0, stable ? -0.8 : 0.8}),
      angular_damping_m5_per_s
  };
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
             craft::plugin::EngineConfig{.isp_sec = 1000, .thrust_newtons = 100000, .propellant_ratio = {{"Fuel", 1}}, .nozzle_angle_rad = std::numbers::pi}}}},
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

TEST_CASE("Map and interaction searches follow the same passive overtaking pass", "[atmosphere]") {
  auto universe = make_universe();
  constexpr double distance_meters = radius_meters + 12000;
  const auto rear =
      add_capsule(universe, {{distance_meters, 0}, {0, 1500}}, 0, 0, true, false, 8000);
  const auto front =
      add_capsule(universe, {{distance_meters, 300}, {0, 1500}}, 0, 0, true, false, 100);
  constexpr double limit_sec = 5;
  constexpr double combined_meters = 4;
  const auto partial =
      universe.predict_craft_interaction(rear, front, combined_meters, limit_sec, 1);
  CHECK_FALSE(partial.complete);
  CHECK_FALSE(partial.encounter);
  const auto pair = universe.predict_craft_interaction(front, rear, combined_meters, limit_sec);
  REQUIRE(pair.complete);
  REQUIRE(pair.encounter);
  REQUIRE(pair.entry_ut_sec);
  CHECK(*pair.entry_ut_sec < pair.encounter->ut_sec);
  CHECK_FALSE(pair.time_to_impact_sec);

  view::MapTrajectory map;
  const auto paths = map.update(universe, rear);
  REQUIRE_FALSE(paths.empty());
  REQUIRE(paths.front().atmospheric);
  const auto events = map.encounters(universe, view::Focus{front});
  REQUIRE_FALSE(events.empty());
  const auto event = events.front();
  CHECK(event.ut_sec == Catch::Approx(pair.encounter->ut_sec));
  CHECK(event.separation_meters == Catch::Approx(pair.encounter->distance_meters).margin(1e-5));
  CHECK_FALSE(event.target_orbit_point);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, *pair.entry_ut_sec).blocked);
  const auto gap_meters = [&] {
    return (universe.sample_live_craft(rear)->state.position -
            universe.sample_live_craft(front)->state.position)
        .length();
  };
  CHECK(gap_meters() == Catch::Approx(combined_meters).margin(0.01));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, event.ut_sec - universe.ut_sec()).blocked);
  CHECK(gap_meters() == Catch::Approx(event.separation_meters).margin(0.01));
}

TEST_CASE("Sampled approaches resolve minima between knots without extrapolation", "[atmosphere]") {
  const auto universe = make_universe();
  const auto &origins = universe.orbital_origins();
  const auto origin = universe.origin_id("Hamswell");
  const std::vector<orbit::OrbitState> samples{
      {0, {{radius_meters, -1}, {0, 2}}, origin}, {1, {{radius_meters, 1}, {0, 2}}, origin}
  };
  const orbit::EncounterArc path{samples.front(), samples};
  const orbit::EncounterArc target{{0, {{radius_meters, 0}, {}}, origin}, {}, 0.0};
  const auto search = orbit::search_encounter_arcs(origins, path, target, 0, 1);
  REQUIRE(search.encounters.size() == 1);
  CHECK(search.encounters.front().ut == 0.5);
  CHECK(orbit::search_encounter_arcs(origins, path, target, 0.5, 1).encounters.empty());
  CHECK(orbit::search_encounter_arcs(origins, path, target, 0, 1, 0).searched_through == 0);
  CHECK_THROWS_AS(path.state_at(origins, -1), std::domain_error);
  CHECK_THROWS_AS(path.state_at(origins, 2), std::domain_error);
}

TEST_CASE("Drag can prevent a ballistic encounter", "[atmosphere]") {
  auto universe = make_universe();
  constexpr double distance_meters = radius_meters + 12000;
  const auto rear =
      add_capsule(universe, {{distance_meters, 0}, {0, 1600}}, 0, 0, true, false, 100);
  const auto front =
      add_capsule(universe, {{distance_meters, 300}, {0, 1500}}, 0, 0, true, false, 8000);
  const auto pair = universe.predict_craft_interaction(rear, front, 4, 5);
  REQUIRE(pair.complete);
  REQUIRE(pair.time_to_impact_sec);
  CHECK(*pair.time_to_impact_sec < 5);
  CHECK_FALSE(pair.encounter);
  CHECK_FALSE(pair.entry_ut_sec);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 3).blocked);
  CHECK(
      (universe.sample_live_craft(rear)->state.position -
       universe.sample_live_craft(front)->state.position)
          .length() > 300
  );
}

TEST_CASE("Passive atmospheric advancement agrees with predicted tumbling motion", "[atmosphere]") {
  auto universe = make_universe();
  const auto id = add_capsule(universe, {{radius_meters + 32000, 0}, {-25, 2600}}, 0.2, 20);
  constexpr double end_ut = 30;
  const auto prediction = universe.predict_atmosphere(id, nominal(universe, id, end_ut), end_ut);
  REQUIRE(prediction->passage.size() >= 2);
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
  REQUIRE(prediction->passage.size() >= 2);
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
  const auto crossing =
      search_atmospheric_entry(universe.body("Hamswell"), seed, 0, 10).crossing_ut;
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
  REQUIRE(motion->passage.size() >= 2);
  REQUIRE_FALSE(motion->outgoing.patches.empty());
  const auto first_exit = motion->passage.back().epoch;
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, first_exit + 1).blocked);
  const auto first = universe.sample_live_craft(id).value();
  CHECK(orbital_energy(first.state) < orbital_energy(before.state));
  const auto next = search_atmospheric_entry(
                        body,
                        {first.ut_sec, first.state, first.output_origin_id},
                        first.ut_sec,
                        first.ut_sec + 7000
  )
                        .crossing_ut;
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
  REQUIRE(prediction->passage.size() >= 2);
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
  // independent flight on the far side must not require coverage beyond touchdown
  add_capsule(universe, {{-radius_meters - 120000, 0}, {0, -5300}});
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
    "Atmospheric forecasts share immutable coverage only for matching inputs", "[atmosphere]"
) {
  auto universe = make_universe();
  const auto id = add_capsule(universe, {{radius_meters + 42000, 0}, {-75, 4700}});
  const auto arc = nominal(universe, id, 45);
  const auto first = universe.predict_atmosphere(id, arc, 45);
  REQUIRE(first->passage.size() > 2);
  CHECK(first == universe.predict_atmosphere(id, nominal(universe, id, 45), 45));
  const auto shorter = universe.predict_atmosphere(id, arc, 12);
  REQUIRE_FALSE(shorter->passage.empty());
  CHECK(shorter->passage.back().epoch == 12);
  CHECK(first->passage.back().epoch == 45);
  CHECK(first == universe.predict_atmosphere(id, arc, 45));
  auto reference = make_universe();
  const auto peer = add_capsule(reference, universe.craft(id).orbit_state().state);
  CHECK(shorter->passage == reference.predict_atmosphere(peer, arc, 12)->passage);
  CHECK(first->passage == reference.predict_atmosphere(peer, arc, 45)->passage);
  auto changed = arc;
  changed.patches.front().orbit.state.velocity.x += 1;
  const auto revised = universe.predict_atmosphere(id, changed, 12);
  REQUIRE_FALSE(revised->passage.empty());
  CHECK(revised->passage.front() != shorter->passage.front());
  CHECK(revised != universe.predict_atmosphere(id, changed, 12, 0));
  CHECK(first->passage == universe.predict_atmosphere(id, arc, 45)->passage);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1).blocked);
  const auto later = universe.predict_atmosphere(id, nominal(universe, id, 45), 45);
  REQUIRE_FALSE(later->passage.empty());
  CHECK(later->passage.front().epoch == universe.ut_sec());
  CHECK(later != first);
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
  REQUIRE(baseline->passage.size() >= 2);
  REQUIRE(perturbed->passage.size() >= 2);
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

TEST_CASE("Atmospheric entry retries and retains exhausted search coverage", "[atmosphere]") {
  auto universe = make_universe();
  const auto id = add_capsule(universe, {{radius_meters + 2 * extent_meters, 0}, {-100, 4000}});
  const auto &body = universe.body("Hamswell");
  const auto seed = universe.craft(id).orbit_state();
  const double shell_meters = radius_meters + extent_meters;
  const double end_ut_sec = 1500;
  const auto first = orbit::first_radius_entry(mu, seed, shell_meters, 0, end_ut_sec, 1);
  const auto retry = search_atmospheric_entry(body, seed, 0, end_ut_sec, 1);
  REQUIRE_FALSE(first.crossing_ut);
  REQUIRE_FALSE(retry.crossing_ut);
  REQUIRE(retry.searched_through > first.searched_through);
  REQUIRE(retry.searched_through < end_ut_sec);
  const auto short_retry = search_atmospheric_entry(body, seed, 0, retry.searched_through, 1);
  CHECK_FALSE(short_retry.crossing_ut);
  CHECK(short_retry.searched_through == retry.searched_through);
  REQUIRE(search_atmospheric_entry(body, seed, 0, end_ut_sec).crossing_ut);
  const auto tick = UniverseTickAccess::atmospheric_interval(universe, end_ut_sec, 1);
  REQUIRE(tick.blocked);
  CHECK(tick.blocked->reason == TickBlockReason::incomplete_coverage);
  CHECK(tick.blocked->searched_through == retry.searched_through);
  CHECK(universe.ut_sec() == retry.searched_through);
  const auto actual = universe.sample_live_craft(id).value();
  CHECK(actual.state.approx(orbit::UniversalPropagator(mu, seed).state_at(universe.ut_sec())));
}

TEST_CASE("An unrepresentable atmospheric step retains the last committed motion", "[atmosphere]") {
  auto universe = make_universe();
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 100).blocked);
  const auto id = add_capsule(
      universe, {{radius_meters + 3000, 0}, {-10, 220}}, 0, 1, true, false, 800, 1, 1e30
  );
  const auto start = universe.sample_live_craft(id).value();
  const auto tick = UniverseTickAccess::atmospheric_interval(universe, 1, 100);
  REQUIRE(tick.blocked);
  CHECK(tick.blocked->reason == TickBlockReason::atmospheric_integration_failed);
  CHECK(universe.ut_sec() == start.ut_sec);
  CHECK(universe.sample_live_craft(id)->state == start.state);
  CHECK(universe.craft(id).newtonian().angular_momentum_kg_m2_per_s() == 1);
  CHECK_FALSE(universe.craft_is_frozen(id));
}

TEST_CASE("Passive atmospheric damping converges against fine steps", "[atmosphere]") {
  auto universe = make_universe();
  double mass_kg = 800;
  double half_width_meters = 1;
  double angular_damping_m5_per_s = 0.2;
  double altitude_meters = 4000;
  double airspeed_m_per_s = 150;
  SECTION("high damping near corotation") {
    angular_damping_m5_per_s = 100000;
    airspeed_m_per_s = 0;
  }
  SECTION("low inertia") {
    half_width_meters = 0.04;
    angular_damping_m5_per_s = 60;
  }
  SECTION("low mass") {
    mass_kg = 0.5;
  }
  SECTION("dense atmosphere") {
    altitude_meters = 10;
    angular_damping_m5_per_s = 3000;
  }
  SECTION("high speed") {
    airspeed_m_per_s = 8500;
    angular_damping_m5_per_s = 300;
  }
  const auto &body = universe.body("Hamswell");
  const Vec2d position_meters{radius_meters + altitude_meters, 0};
  const auto spin_rad_per_s = body.rotation().rate_rad_per_s() + 1e-5;
  const auto id = add_capsule(
      universe,
      {position_meters, body.air_velocity_m_per_s(position_meters) + Vec2d{0, airspeed_m_per_s}},
      0.1,
      0,
      true,
      false,
      mass_kg,
      half_width_meters,
      angular_damping_m5_per_s,
      Vec2d{}
  );
  const auto &vehicle = universe.craft(id);
  const AtmosphericState start{vehicle.orbit_state(), 0.1, spin_rad_per_s};
  const auto end = advance_atmosphere(body, vehicle, start, 0.08);
  const auto fine = advance_atmosphere(body, vehicle, start, 0.08, nullptr, {}, 1e-5);
  CHECK(end.orbit.epoch == fine.orbit.epoch);
  CHECK(end.orbit.state.position.approx(fine.orbit.state.position, 0, 0.001));
  CHECK(end.orbit.state.velocity.approx(fine.orbit.state.velocity, 0, 0.01));
  CHECK(end.angle_rad == Catch::Approx(fine.angle_rad).margin(1e-7));
  CHECK(
      end.angular_velocity_rad_per_s == Catch::Approx(fine.angular_velocity_rad_per_s).margin(1e-7)
  );
}

TEST_CASE("A blocked tick still clamps a controlled craft at atmospheric ingress", "[atmosphere]") {
  auto universe = make_universe(true);
  const auto shell_meters = radius_meters + extent_meters;
  const auto id = add_capsule(universe, {{shell_meters + 1000, 0}, {-260, 224}}, 0, 0, true, true);
  REQUIRE(universe.open_control(id));
  universe.submit(StepWarp{8});
  const auto step =
      UniverseTickAccess::step(universe, [](Universe &world, double, bool locked, bool held) {
        const auto id = world.craft_ids().front();
        const auto &seed = world.craft(id).orbit_state();
        const auto entry =
            search_atmospheric_entry(world.body("Hamswell"), seed, 0, 10).crossing_ut;
        REQUIRE(entry);
        auto tick = UniverseTickAccess::interval(world, *entry, locked, held);
        REQUIRE_FALSE(tick.blocked);
        tick.blocked = BlockedTick{
            id, 10, world.ut_sec(), TickBlockReason::terrain_unresolved, "blocked after ingress"
        };
        return tick;
      });
  REQUIRE(step.blocked);
  REQUIRE(step.advanced);
  CHECK(in_atmosphere(universe.body("Hamswell"), universe.sample_live_craft(id)->state));
  CHECK_FALSE(universe.warp().rails_only);
  CHECK(universe.warp().warp == 20);
}

TEST_CASE("Atmospheric predictions distinguish four outcomes without a passage", "[atmosphere]") {
  using Status = AtmosphericPredictionStatus;
  auto universe = make_universe();
  const auto shell_meters = radius_meters + extent_meters;
  const auto clear = add_capsule(universe, {{shell_meters + 1000, 0}, {200, 5600}});
  const auto incoming = add_capsule(universe, {{shell_meters + 1000, 0}, {-200, 220}});
  TerrainProfile terrain("Hamswell", radius_meters);
  const auto contact =
      add_capsule(universe, {{radius_meters + terrain.elevation(0) - 1, 0}, {-2, 220}});
  constexpr double end_ut_sec = 10;
  CHECK(
      universe.predict_atmosphere(clear, nominal(universe, clear, end_ut_sec), end_ut_sec)->status ==
      Status::no_passage
  );
  const auto immediate =
      universe.predict_atmosphere(contact, nominal(universe, contact, end_ut_sec), end_ut_sec);
  CHECK(immediate->status == Status::immediate_contact);
  CHECK(immediate->passage.size() == 1);
  CHECK(immediate->outgoing.patches.empty());
  const auto partial =
      universe.predict_atmosphere(incoming, nominal(universe, incoming, end_ut_sec), end_ut_sec, 0);
  CHECK(partial->status == Status::incomplete_coverage);
  CHECK(partial->incoming.searched_through == 0);
  CHECK(partial->outgoing.patches.empty());
  auto invalid = nominal(universe, incoming, end_ut_sec);
  invalid.patches.front().orbit.state.position = {};
  CHECK(universe.predict_atmosphere(incoming, invalid, end_ut_sec)->status == Status::failed);
}

TEST_CASE("Terrain torque bounds include aerodynamic points outside the hull", "[atmosphere]") {
  auto universe = make_universe(true);
  const Vec2d point_meters{100, 0};
  const auto id = add_capsule(
      universe, {{radius_meters + 3000, 0}, {0, 350}}, 0, 0, true, false, 800, 1, 0, point_meters
  );
  const auto &vehicle = universe.craft(id);
  const auto &body = universe.body("Hamswell");
  const auto state = vehicle.orbit_state().state;
  const auto mass = vehicle.mass_properties();
  const auto spin_rad_per_s = -body.rotation().rate_rad_per_s();
  const auto airspeed_m_per_s = state.velocity - body.air_velocity_m_per_s(state.position) +
                                spin_rad_per_s * point_meters.perpendicular();
  const auto density_kg_per_m3 = body.atmosphere()->density_kg_per_m3(3000);
  const auto load = craft::aerodynamic_load(
      vehicle.parts().front().aero, density_kg_per_m3, airspeed_m_per_s, spin_rad_per_s
  );
  const auto &plan = UniversePhysicsAccess::terrain_plan(universe, id, body.id(), 0.01);
  CHECK(plan.motion.extent_m < 2);
  CHECK(
      plan.motion.max_angular_acceleration_rad_per_s2 >=
      std::abs(point_meters.cross(load.force_newtons)) / mass.moment_of_inertia_kg_m2
  );
}
