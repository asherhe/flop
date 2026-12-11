#include <catch2/catch_test_macros.hpp>

#include "flop/app/maneuver_planner.hpp"

using namespace flop;
using namespace flop::app;

TEST_CASE("Maneuver time edits carry local components and reset delivered delta-v") {
  ManeuverNode node{1, {}, {100, {}, {{10, 0}, {0, 4}}}, {}, {1, 2}};
  REQUIRE(node.set_components({3, -2}));
  CHECK(node.planned_delta_v == Vec2d{-2, 3});
  CHECK(node.remaining_delta_v() == Vec2d{-3, 1});
  REQUIRE(node.move_to({120, {}, {{0, 10}, {-4, 0}}}));
  CHECK(node.components() == Vec2d{3, -2});
  CHECK(node.planned_delta_v == Vec2d{-3, -2});
  CHECK(node.delivered_delta_v == Vec2d{});
}

TEST_CASE("Maneuver ordering is independent of insertion order except for equal times") {
  ManeuverPlanner planner;
  const auto late = planner.add({}, {200, {}, {}});
  const auto early = planner.add({}, {100, {}, {}});
  planner.add({}, {100, {}, {}});
  REQUIRE(planner.earliest({}));
  CHECK(planner.earliest({})->id == early);
  CHECK(planner.find(late)->id == late);
}
