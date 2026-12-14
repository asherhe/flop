#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/physics/local_physics_world.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/craft_interaction.hpp"
#include "flop/world/universe.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::craft::CraftConfig;
using flop::physics::PartColliders;
using flop::world::CraftId;
using flop::world::interaction_radius_meters;
using flop::world::Universe;

constexpr double DT_SEC = 1.0 / 60;
constexpr flop::physics::WeldSettings WELD{5, 4, 0.6f, 0.6f};
const std::vector<PartColliders> BOX{{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}};

CraftConfig pod(Vec2d position, Vec2d velocity) {
  return {
      "Pod",
      flop::craft::CraftOrbitState{"Root", {position, velocity}, 0},
      {},
      {{"Pod", "pod", "Pod", {}, 0, {}, {}}}
  };
}

CraftId add(Universe &universe, CraftConfig config) {
  return universe.add_craft(std::move(config), {{"Pod", "Pod", 10, true, {}}});
}

struct Pair {
  Universe universe{{{"Root", 3e6, 9.8, 86400, {}}}};
  CraftId first = add(universe, pod({3e6, 0}, {0, 5000}));
  CraftId second;

  Pair(Vec2d offset, Vec2d velocity) :
      second(add(universe, pod(Vec2d{3e6, 0} + offset, Vec2d{0, 5000} + velocity))) {}

  auto query(double end_ut_sec, double radius = 3) {
    return universe.predict_craft_interaction(first, second, radius, end_ut_sec);
  }

  const flop::physics::LocalPhysicsWorld &track() {
    universe.enable_local_physics(
        first, first, BOX, WELD, {100, 10}, 4, flop::world::LocalPhysicsPolicy::event_driven
    );
    universe.track_local_physics_craft(second, BOX, WELD);
    return *universe.local_physics_world();
  }
};

} // namespace

TEST_CASE("interaction radius encloses every rotated polygon about the orbital center") {
  Universe universe({{"Root", 3e6, 9.8, 86400, {}}});
  auto config = pod({3e6, 0}, {0, 5000});
  config.parts.front().position_meters = {10, 1};
  config.parts.push_back({"Pod", "other", "Other", {14, 1}, std::numbers::pi / 2, {}, {}});
  const auto &craft = universe.craft(add(universe, std::move(config)));
  std::vector<PartColliders> shape{
      {.polygons = {{{0, 0}, {1, 0}, {0, 1}}}},
      {.polygons = {{{0, 0}, {1, 0}, {0, 1}}, {{0, 0}, {0, -3}, {1, -2}}}}
  };
  CHECK(interaction_radius_meters(craft, shape) == Approx(5));
  shape.back().polygons.back().front().x = std::numeric_limits<double>::infinity();
  CHECK_THROWS_AS(interaction_radius_meters(craft, shape), std::invalid_argument);
  shape.pop_back();
  CHECK_THROWS_AS(interaction_radius_meters(craft, shape), std::invalid_argument);
}

TEST_CASE("proximity uses the combined radius plus two meters regardless of closing speed") {
  Pair stationary({5, 0}, {});
  const auto near = stationary.query(0);
  CHECK(near.within_baseline);
  CHECK_FALSE(near.time_to_impact_sec);
  CHECK(near.complete);
  Pair separating({5.01, 0}, {1, 0});
  const auto away = separating.query(0);
  CHECK_FALSE(away.within_baseline);
  CHECK_FALSE(away.time_to_impact_sec);
  Pair overlap({2, 0}, {20, 0});
  CHECK(overlap.query(0).time_to_impact_sec == 0);
}

TEST_CASE("linear impact estimates distinguish first contact, grazing and a fast miss") {
  Pair head_on({100, 0}, {-20, 0});
  const auto closing = head_on.query(0);
  REQUIRE(closing.time_to_impact_sec);
  CHECK(*closing.time_to_impact_sec == Approx(4.85));
  CHECK_FALSE(closing.within_baseline);
  Pair tangent({100, 3}, {-20, 0});
  const auto grazing = tangent.query(0);
  REQUIRE(grazing.time_to_impact_sec);
  CHECK(*grazing.time_to_impact_sec == Approx(5).margin(1e-12).epsilon(0));
  Pair miss({100, 3.01}, {-2000, 0});
  CHECK_FALSE(miss.query(0).time_to_impact_sec);
}

TEST_CASE("forecast reuses pair minima across query order, radius and coasting ticks") {
  Pair pair({1, 100}, {0, -20});
  const auto narrow = pair.query(8, 0.5);
  REQUIRE(narrow.complete);
  CHECK_FALSE(narrow.encounter);
  auto &universe = pair.universe;
  REQUIRE_FALSE(universe.tick(1).blocked);
  const auto wider = universe.predict_craft_interaction(pair.second, pair.first, 3, 8, 0);
  REQUIRE(wider.complete);
  REQUIRE(wider.encounter);
  CHECK(wider.encounter->ut_sec == Approx(5).margin(0.001));
  CHECK(wider.encounter->distance_meters == Approx(1).margin(0.001));
  CHECK_FALSE(pair.query(3).encounter);
  const auto entering = pair.query(4.95);
  REQUIRE(entering.encounter);
  CHECK(entering.encounter->ut_sec == 4.95);
  REQUIRE_FALSE(universe.tick(5).blocked);
  CHECK_FALSE(pair.query(8).encounter);
  CHECK(universe.local_physics_world() == nullptr);
}

TEST_CASE("a partial search can resume and an orbital kick discards the old minimum") {
  Pair pair({1, 100}, {0, -20});
  auto &universe = pair.universe;
  const auto partial = universe.predict_craft_interaction(pair.first, pair.second, 3, 8, 0);
  CHECK_FALSE(partial.complete);
  CHECK(partial.searched_through_ut_sec == 0);
  REQUIRE(pair.query(8).encounter);
  auto crafts = universe.crafts();
  SECTION("first orbit changes") {
    (*crafts.begin()).newtonian().apply_force_at_part(0, {}, {100, 0});
  }
  SECTION("second orbit changes") {
    auto it = crafts.begin();
    ++it;
    (*it).newtonian().apply_force_at_part(0, {}, {100, 0});
  }
  REQUIRE_FALSE(universe.tick(1).blocked);
  const auto changed = pair.query(8);
  CHECK(changed.complete);
  CHECK_FALSE(changed.encounter);
}

TEST_CASE("interaction queries translate different origins and follow orbital transitions") {
  Universe universe(
      {{"Root", 1000, 100, 100, {}},
       {"Moon", 100, 5, 100, flop::world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}}
  );
  const auto first = add(universe, pod({10075, -600}, {0, 140}));
  auto orbiter = pod({75, 0}, {0, 25});
  orbiter.orbit->parent_name = "Moon";
  const auto second = add(universe, std::move(orbiter));
  const auto result = universe.predict_craft_interaction(first, second, 3, 10);
  CHECK(result.distance_meters == Approx(600));
  REQUIRE(universe.craft(first).forecast().segments.patches.size() > 1);
  CHECK(result.complete);
  CHECK(result.searched_through_ut_sec == 10);
  CHECK(universe.ut_sec() == 0);
}

TEST_CASE("an approaching neighbor joins as a shadow and promotes only on contact") {
  Pair pair({6, 0}, {-16, 0});
  auto &universe = pair.universe;
  const auto other = add(universe, pod({3e6 + 30, 0}, {0, 5000}));
  const auto &world = pair.track();
  universe.track_local_physics_craft(other, BOX, WELD);
  REQUIRE_FALSE(universe.tick(0).blocked);
  CHECK_FALSE(world.contains(pair.second));
  const auto seed = universe.craft(pair.second).orbit_state();
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE(world.contains(pair.second));
  CHECK_FALSE(universe.local_physics_authoritative(pair.second));
  CHECK(universe.craft(pair.second).orbit_state() == seed);
  for (int i = 0; i < 20 && !world.had_contact_impulse(pair.first); ++i) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  CHECK(world.had_contact_impulse(pair.first));
  CHECK(world.had_contact_impulse(pair.second));
  CHECK(universe.local_physics_authoritative(pair.first));
  CHECK(universe.local_physics_authoritative(pair.second));
  CHECK_FALSE(world.contains(other));
}

TEST_CASE("coasting neighbors reuse forecast coverage without entering the solver early") {
  Pair pair({10, 0}, {-20, 0});
  const auto &world = pair.track();
  auto &universe = pair.universe;
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  const auto &forecast = universe.craft(pair.second).forecast();
  const auto revision = forecast.forecast_revision;
  REQUIRE(forecast.segments.searched_through >= 0.5);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(forecast.forecast_revision == revision);
  CHECK_FALSE(world.contains(pair.second));
  for (int i = 0; i < 5; ++i)
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK_FALSE(universe.local_physics_authoritative(pair.second));
}

TEST_CASE("tracked neighbors retain spin while crossing the release margin and rejoining") {
  Pair pair({4.8, 0}, {10, 0});
  auto &universe = pair.universe;
  auto crafts = universe.crafts();
  auto &neighbor = *std::next(crafts.begin());
  neighbor.newtonian().set_solved_attitude(0, 0, 2);
  const auto &world = pair.track();
  const double spin = neighbor.newtonian().angular_velocity_rad_per_s();
  REQUIRE(spin > 0);
  const auto seed = neighbor.orbit_state();
  for (int tick = 0; tick < 6; ++tick) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    REQUIRE(world.contains(pair.second));
  }
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  CHECK(world.contains(pair.first));
  CHECK(neighbor.orbit_state() == seed);
  CHECK(neighbor.newtonian().angular_velocity_rad_per_s() == spin);
  CHECK(neighbor.newtonian().angle_rad() == Approx(8 * DT_SEC * spin));
  neighbor.newtonian().apply_force_at_part(0, {}, Vec2d{-18000, 0}.rotate(-spin * 9 * DT_SEC));
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK_FALSE(universe.local_physics_authoritative(pair.second));
  CHECK(neighbor.newtonian().angular_velocity_rad_per_s() == spin);
}

TEST_CASE("a departing neighbor remains in physics until its loads and quiet period end") {
  Pair pair({4, 0}, {20, 0});
  auto &universe = pair.universe;
  const auto &world = pair.track();
  auto crafts = universe.crafts();
  auto &neighbor = *std::next(crafts.begin());
  neighbor.newtonian().apply_force_at_part(0, {}, {60, 0});
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE(universe.local_physics_authoritative(pair.second));
  for (int i = 0; i < 10; ++i)
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK(universe.local_physics_authoritative(pair.second));
  for (int i = 0; i < 15; ++i)
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  CHECK_FALSE(universe.local_physics_authoritative(pair.second));
}

TEST_CASE("a fast miss stays on rails and only valid, distinct craft can be tracked") {
  Pair pair({100, 4}, {-500, 0});
  auto &universe = pair.universe;
  CHECK_THROWS_AS(universe.track_local_physics_craft(pair.second, BOX, WELD), std::logic_error);
  const auto &world = pair.track();
  CHECK_THROWS_AS(universe.track_local_physics_craft(pair.first, BOX, WELD), std::invalid_argument);
  CHECK_THROWS_AS(
      universe.track_local_physics_craft(pair.second, BOX, WELD), std::invalid_argument
  );
  CHECK_THROWS_AS(universe.add_local_physics_craft(pair.second, BOX, WELD), std::invalid_argument);
  const auto third = add(universe, pod({3e6, 40}, {0, 5000}));
  CHECK_THROWS_AS(universe.track_local_physics_craft(third, {}, WELD), std::invalid_argument);
  universe.add_local_physics_craft(third, BOX, WELD, flop::world::LocalPhysicsPolicy::event_driven);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  CHECK(world.contains(third));
}

TEST_CASE("a warped coast catches a head-on crossing between clear endpoints") {
  Pair pair({100, 0}, {-100, 0});
  auto &universe = pair.universe;
  pair.track();
  REQUIRE(universe.return_to_rails_for_warp());
  const auto first_before = universe.craft(pair.first).orbit_state();
  const auto second_before = universe.craft(pair.second).orbit_state();
  const auto tick = universe.tick(2);
  REQUIRE_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 1);
  const auto &hit = std::get<flop::world::AppliedCraftCollision>(tick.facts.front());
  CHECK(hit.first == pair.first);
  CHECK(hit.second == pair.second);
  CHECK(hit.ut_sec == Approx(0.98).margin(0.001));
  CHECK(hit.impulse_on_second_newton_sec.x == Approx(500).margin(0.1));
  CHECK(universe.ut_sec() == 2);
  CHECK_FALSE(universe.local_physics_world());
  const auto a = universe.craft(pair.first).orbit_state();
  const auto b = universe.craft(pair.second).orbit_state();
  REQUIRE(a.epoch == hit.ut_sec);
  REQUIRE(b.epoch == hit.ut_sec);
  const auto mu = universe.orbital_origins().origin(a.origin_id).gravitational_parameter;
  const auto before_a = flop::orbit::UniversalPropagator(mu, first_before).state_at(hit.ut_sec);
  const auto before_b = flop::orbit::UniversalPropagator(mu, second_before).state_at(hit.ut_sec);
  CHECK((a.state.velocity + b.state.velocity).approx(before_a.velocity + before_b.velocity));
  CHECK((b.state.velocity - a.state.velocity).length() < 0.001);
  CHECK(universe.sample_live_craft(pair.first)->state == universe.craft(pair.first).state_at(2));
}

TEST_CASE("warped bounding-circle overlap alone never changes an orbit") {
  Pair pair({100, 2.5}, {-100, 0});
  pair.track();
  auto &universe = pair.universe;
  REQUIRE(universe.return_to_rails_for_warp());
  REQUIRE(pair.query(2, 2 * std::sqrt(2.)).encounter);
  const auto a = universe.craft(pair.first).orbit_state();
  const auto b = universe.craft(pair.second).orbit_state();
  const auto tick = universe.tick(2);
  REQUIRE_FALSE(tick.blocked);
  CHECK(tick.facts.empty());
  CHECK(universe.craft(pair.first).orbit_state() == a);
  CHECK(universe.craft(pair.second).orbit_state() == b);
  CHECK(universe.ut_sec() == 2);
}

TEST_CASE("warped contact handles an initially close pair and transfers off-center spin") {
  Pair pair({2.2, 0.75}, {-20, 0});
  pair.track();
  auto &universe = pair.universe;
  REQUIRE(universe.return_to_rails_for_warp());
  const auto tick = universe.tick(0.04);
  REQUIRE_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 1);
  const auto &hit = std::get<flop::world::AppliedCraftCollision>(tick.facts.front());
  CHECK(hit.ut_sec == Approx(0.01).margin(0.001));
  const auto &a = universe.craft(pair.first);
  const auto &b = universe.craft(pair.second);
  const auto offset = b.orbit_state().state.position - a.orbit_state().state.position;
  const double spin =
      a.newtonian().angular_momentum_kg_m2_per_s() + b.newtonian().angular_momentum_kg_m2_per_s();
  CHECK(std::abs(spin) > 1);
  CHECK(spin == Approx(-offset.cross(hit.impulse_on_second_newton_sec)));
}

TEST_CASE("warped events are ordered by time and a hit invalidates later contacts") {
  Pair pair({80, 0}, {-100, 0});
  auto &universe = pair.universe;
  pair.track();
  const auto incoming = add(universe, pod({3e6, 40}, {0, 4900}));
  universe.track_local_physics_craft(incoming, BOX, WELD);
  REQUIRE(universe.return_to_rails_for_warp());
  const auto before = universe.craft(pair.second).orbit_state();
  const auto tick = universe.tick(1);
  REQUIRE_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 1);
  const auto &hit = std::get<flop::world::AppliedCraftCollision>(tick.facts.front());
  CHECK(hit.second == incoming);
  CHECK(hit.ut_sec == Approx(0.38).margin(0.001));
  CHECK(universe.craft(pair.second).orbit_state() == before);
}

TEST_CASE("interaction queries reject invalid pairs and bounds") {
  Pair pair({100, 0}, {});
  CHECK_THROWS_AS(pair.query(-1), std::invalid_argument);
  CHECK_THROWS_AS(pair.query(0, 0), std::invalid_argument);
  CHECK_THROWS_AS(
      pair.universe.predict_craft_interaction(pair.first, pair.first, 2, 1), std::invalid_argument
  );
  CHECK_THROWS_AS(
      pair.universe.predict_craft_interaction(pair.first, CraftId::invalid, 2, 1), std::out_of_range
  );
}
