#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/physics/local_physics_world.hpp"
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
