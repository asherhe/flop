#include <cmath>

#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/view/maneuver_map.hpp"
#include "flop/view/map_scene.hpp"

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

TEST_CASE("Maneuver N prioritizes the edit, node, label, and timed arc") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto now = universe.ut_sec();
  REQUIRE(universe.sample_live_craft(craft));
  const auto frame = universe.sample_live_craft(craft)->output_frame_id;
  MapTrajectory trajectory;
  (void)trajectory.update(universe);
  REQUIRE(verified_maneuver_site(universe, craft, now + 10));
  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  const MapLabelId label = OrbitMarkerId{craft, frame, OrbitMarkerKind::periapsis, now};
  map.labels.push_back({label, {45, 45, 10, 10}, {}});
  map.maneuver.labels.push_back({label, now});
  map.maneuver.arcs.push_back({frame, frame, {{{40, 50}, now + 5}, {{60, 50}, now + 15}}});

  ManeuverPlanner planner;
  ManeuverMap editor;
  const auto press = [&](Vec2d point) {
    return editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner, universe);
  };
  REQUIRE(press({50, 50}));
  REQUIRE(planner.nodes().size() == 1);
  CHECK(planner.nodes()[0].site.ut_sec == now);
  REQUIRE(press({58, 50}));
  CHECK(planner.nodes().size() == 1);
  map.maneuver.grips.push_back({planner.nodes()[0].id, frame, {50, 50}, {}, 0, 5});
  REQUIRE(press({50, 50}));
  CHECK(planner.nodes().size() == 1);
  REQUIRE(press({58, 50}));
  REQUIRE(press({58, 50}));
  REQUIRE(planner.nodes().size() == 2);
  CHECK(planner.nodes()[1].site.ut_sec == now + 14);
}

TEST_CASE("A stationary displacement keeps changing maneuver delta-v in real time") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);

  ManeuverPlanner planner;
  ManeuverMap editor;
  const auto node = planner.add(craft, *site);
  constexpr Viewport viewport{120, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.maneuver.grips.push_back({node, site->frame, {50, 50}, {1, 0}, 1, 8});

  REQUIRE(editor.route(
      PointerEdge{PointerButton::left, {50, 50}, true}, &map, Vec2d{50, 50}, true, planner, universe
  ));
  REQUIRE(
      editor.route(PointerMotion{{60, 50}, {10, 0}}, &map, Vec2d{60, 50}, true, planner, universe)
  );
  editor.advance_drag(0.25);
  editor.advance_drag(0.75);

  REQUIRE(
      editor.route(PointerMotion{{50, 50}, {-10, 0}}, &map, Vec2d{50, 50}, true, planner, universe)
  );
  editor.advance_drag(2.0);
  REQUIRE(editor.route(
      PointerEdge{PointerButton::left, {50, 50}, false},
      &map,
      Vec2d{50, 50},
      true,
      planner,
      universe
  ));
  CHECK(planner.find(node)->components().approx({10, 0}));
  CHECK(universe.ut_sec() == site->ut_sec);
}

TEST_CASE("An overdue maneuver preview keeps its original burn position and time") {
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  ManeuverNode node{1, craft, *site, {}, {}};
  REQUIRE(node.set_components({20, 0}));

  REQUIRE_FALSE(universe.tick(60).blocked);
  const auto live = universe.sample_live_craft(craft);
  REQUIRE(live);
  REQUIRE(live->state.position != site->state.position);
  node.refresh_site(universe);
  const auto preview = maneuver_preview_seed(universe, node);
  REQUIRE(preview);
  CHECK(preview->epoch == site->ut_sec);
  CHECK(preview->state.position == site->state.position);
  CHECK(preview->state.velocity == site->state.velocity + node.planned_delta_v);
}

TEST_CASE("A focused maneuver keeps full-size grips when the orbit is too small to pick") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  MapTrajectory trajectory;
  (void)trajectory.update(universe);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec() + 10);
  REQUIRE(site);

  ManeuverPlanner planner;
  ManeuverMap editor;
  planner.add(craft, *site);
  constexpr Viewport drawable{640, 480};
  const auto viewport = MapViewport::full(drawable, drawable);
  PresentedMap map{viewport, drawable, {drawable, 1}, {}};
  REQUIRE(editor.route(KeyInput{InputKey::n, true}, &map, std::nullopt, true, planner, universe));

  auto camera = make_map_camera(universe, drawable);
  camera.lens_span_meters *= 1e6;
  auto snapshot = build_map_frame(universe, camera, drawable);
  REQUIRE(snapshot.maneuver.arcs.empty());
  editor.draw(snapshot, viewport, camera, planner, universe, {});
  CHECK(snapshot.maneuver.grips.size() == 5);
  REQUIRE_FALSE(snapshot.draw.maneuver_shapes.empty());
  CHECK(snapshot.draw.maneuver_shapes.front().width == 16);
}

TEST_CASE("Periodic hover and labels pick a verified UT on the next pass") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto start = universe.ut_sec();
  const auto seed = universe.craft(craft).orbit_state();
  const auto mu = universe.reference_frames().frame(seed.frame_id).gravitational_parameter;
  const double period = orbit::geometry(mu, seed).period;
  REQUIRE(period > 20);
  MapTrajectory trajectory;
  (void)trajectory.update(universe);
  REQUIRE_FALSE(universe.tick(20).blocked);
  const auto now = universe.ut_sec();

  ManeuverPlanner planner;
  ManeuverMap editor;
  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.maneuver.arcs.push_back(
      {seed.frame_id,
       seed.frame_id,
       {{{40, 50}, start + 5}, {{60, 50}, start + 15}},
       seed.epoch,
       craft_trajectory_color,
       period}
  );
  const auto press = [&](Vec2d point) {
    return editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner, universe);
  };
  REQUIRE_FALSE(verified_maneuver_site(universe, craft, start + period + 10));
  REQUIRE(press({50, 65}));
  REQUIRE(planner.nodes().size() == 1);
  const double arc_ut = planner.nodes()[0].site.ut_sec;
  CHECK(arc_ut > now);
  CHECK(arc_ut < now + period);
  CHECK(std::abs(arc_ut - (start + period + 10)) < 1e-6);

  REQUIRE(press({50, 65}));
  const MapLabelId label =
      OrbitMarkerId{craft, seed.frame_id, OrbitMarkerKind::periapsis, seed.epoch};
  map.labels.push_back({label, {10, 10, 10, 10}, {}});
  map.maneuver.labels.push_back({label, now, period});
  REQUIRE(press({15, 15}));
  REQUIRE(planner.nodes().size() == 2);
  CHECK(planner.nodes()[1].site.ut_sec == now + period);
}
