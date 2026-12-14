#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"

namespace {

using flop::orbit::OrbitState;
using flop::orbit::OriginDefinition;
using flop::orbit::OriginHierarchy;
using flop::orbit::OriginId;

constexpr double ROOT_MU = 100;
const OriginDefinition ROOT{"root", ROOT_MU, {}, {}, std::numeric_limits<double>::infinity()};
const OriginDefinition REGION{"region", 4, "root", OrbitState{100, {{4, 0}, {0, 5}}}, 1};

} // namespace

TEST_CASE("Moving origin offsets use the parent's gravity and the requested UT") {
  const OriginHierarchy origins({REGION, ROOT});
  const auto root_id = origins.origin_id("root");
  const auto region_id = origins.origin_id("region");
  const double quarter_turn = 100 + 4 * std::numbers::pi / 10;
  const auto forward = origins.offset(region_id, root_id, quarter_turn);
  const auto reverse = origins.offset(root_id, region_id, quarter_turn);
  CHECK(forward.approx({{0, 4}, {-5, 0}}));
  CHECK((reverse.position + forward.position).length() == 0);
  CHECK((reverse.velocity + forward.velocity).length() == 0);

  const auto same = origins.offset(region_id, region_id, quarter_turn);
  CHECK(same.position.length() == 0);
  CHECK(same.velocity.length() == 0);
}

TEST_CASE("Origin offsets cancel a distant shared ancestor before summing") {
  constexpr double DISTANT = 1e17;
  const OrbitState outer{0, {{DISTANT, 0}, {0, std::sqrt(ROOT_MU / DISTANT)}}};
  const OriginHierarchy origins({
      {"local", 1, "region", OrbitState{0, {{1, 0}, {0, 10}}}, 0.01},
      {"sibling", 1, "region", OrbitState{0, {{2, 0}, {0, 7}}}, 0.01},
      ROOT,
      {"region", 100, "root", outer, 1000},
  });
  const auto local_id = origins.origin_id("local");
  const auto region_id = origins.origin_id("region");
  const auto sibling_id = origins.origin_id("sibling");
  const auto relative_to_parent = origins.offset(local_id, region_id, 0);
  CHECK(relative_to_parent.position.x == 1);
  CHECK(relative_to_parent.velocity.y == 10);

  const auto relative_to_sibling = origins.offset(local_id, sibling_id, 0);
  CHECK(relative_to_sibling.position.x == -1);
  CHECK(relative_to_sibling.velocity.y == 3);
}

TEST_CASE("Origin hierarchies assign IDs and resolve parent names in any input order") {
  const OriginHierarchy original({ROOT, REGION});
  auto region = REGION;
  region.orbit_about_parent = original.origin(original.origin_id("region")).orbit_about_parent;
  const OriginHierarchy origins({region, ROOT});
  const auto root_id = origins.origin_id("root");
  const auto region_id = origins.origin_id("region");
  CHECK(root_id != region_id);
  CHECK(root_id != OriginId{});
  CHECK(region_id != OriginId{});
  REQUIRE(origins.origins().size() == 2);
  CHECK(origins.origin(root_id).name == "root");
  CHECK_FALSE(origins.origin(root_id).parent.has_value());
  const auto &region_origin = origins.origin(region_id);
  CHECK(region_origin.id == region_id);
  CHECK(region_origin.name == "region");
  CHECK(region_origin.parent == root_id);
  REQUIRE(region_origin.orbit_about_parent.has_value());
  CHECK(region_origin.orbit_about_parent->origin_id == root_id);
  REQUIRE(region.orbit_about_parent.has_value());
  CHECK(region.orbit_about_parent->origin_id == original.origin_id("root"));
}

TEST_CASE("Origin hierarchies reject invalid topology and child orbits") {
  OriginDefinition child = REGION;
  SECTION("multiple roots") {
    child.parent_name.reset();
    child.orbit_about_parent.reset();
  }
  SECTION("duplicate names") {
    child.name = "root";
  }
  SECTION("empty name") {
    child.name.clear();
  }
  SECTION("unknown parent") {
    child.parent_name = "missing";
  }
  SECTION("cycle") {
    child.parent_name = child.name;
  }
  SECTION("missing orbit") {
    child.orbit_about_parent.reset();
  }
  SECTION("invalid origin gravity") {
    child.gravitational_parameter = 0;
  }
  SECTION("invalid sphere of influence") {
    child.sphere_of_influence_radius = 0;
  }
  SECTION("invalid orbit seed") {
    child.orbit_about_parent->state.position = {};
  }
  CHECK_THROWS_AS(OriginHierarchy({ROOT, child}), std::invalid_argument);
}

TEST_CASE("Origin queries reject unknown IDs and nonfinite UT") {
  const OriginHierarchy origins({ROOT, REGION});
  const auto root_id = origins.origin_id("root");
  const OriginId unknown_id{std::numeric_limits<std::uint32_t>::max()};
  CHECK_THROWS_AS(origins.origin_id("missing"), std::invalid_argument);
  CHECK_THROWS_AS(origins.origin(OriginId{}), std::invalid_argument);
  CHECK_THROWS_AS(origins.origin(unknown_id), std::invalid_argument);
  CHECK_THROWS_AS(origins.offset(root_id, unknown_id, 0), std::invalid_argument);
  CHECK_THROWS_AS(
      origins.offset(root_id, root_id, std::numeric_limits<double>::infinity()),
      std::invalid_argument
  );
}
