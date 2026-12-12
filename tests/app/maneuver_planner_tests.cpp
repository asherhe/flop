#include <algorithm>
#include <array>
#include <cmath>

#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/view/input_router.hpp"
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
  CHECK(planner.find(node)->components().approx(
      {2000 * std::expm1(10 / 1101.4535850411492) / std::expm1(1.0), 0}
  ));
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
  CHECK(snapshot.draw.maneuver_shapes.back().width == 12);
  CHECK(std::ranges::count(snapshot.draw.maneuver_shapes, 12.0, &MapManeuverShape::width) == 5);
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

TEST_CASE("The map maneuver editor captures numeric fields and wheel steps") {
  using namespace flop::platform;
  using namespace flop::view;
  using enum ManeuverField;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  MapTrajectory trajectory;
  (void)trajectory.update(universe);

  ManeuverPlanner planner;
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec() + 120);
  REQUIRE(site);
  const auto node = planner.add(craft, *site);
  ManeuverMap editor;
  InputRouter router;
  constexpr Viewport drawable{800, 600};
  const auto viewport = MapViewport::full(drawable, drawable);
  const auto camera = make_map_camera(universe, drawable);
  PresentedMap map{viewport, drawable, {drawable, 1}, {}};

  const auto route = [&](std::initializer_list<InputEvent> events) {
    return router.route(
        {events.begin(), events.size()},
        {.active = ViewMode::map,
         .logical = drawable,
         .drawable = drawable,
         .presented_map = &map,
         .maneuver_map = &editor,
         .maneuvers = &planner,
         .universe = &universe}
    );
  };
  const auto publish_editor = [&](bool show = true) {
    (void)editor.update_preview(planner, universe);
    auto snapshot = build_map_frame(universe, camera, drawable);
    editor.draw(snapshot, viewport, camera, planner, universe, {}, show);
    map.maneuver = std::move(snapshot.maneuver);
  };
  const auto control_at = [&](ManeuverField field, int step) {
    REQUIRE(map.maneuver.editor);
    const auto &controls = map.maneuver.editor->controls;
    const auto match = std::ranges::find_if(controls, [&](const auto &control) {
      return control.field == field && control.step == step;
    });
    REQUIRE(match != controls.end());
    const auto &rect = match->rect;
    return Vec2d{rect.x + rect.width * 0.5, rect.y + rect.height * 0.5};
  };
  const auto click = [&](ManeuverField field, int step) {
    const auto point = control_at(field, step);
    const auto input = route(
        {PointerEdge{PointerButton::left, point, true},
         PointerEdge{PointerButton::left, point, false}}
    );
    CHECK(input.picks.empty());
  };

  (void)route({KeyInput{InputKey::n, true}});
  publish_editor();
  REQUIRE(map.maneuver.editor);
  click(prograde, 0);
  const auto typing = route(
      {TextInput{"-"},
       KeyInput{InputKey::enter, true},
       KeyInput{InputKey::n, true},
       KeyInput{InputKey::z, true}}
  );
  CHECK(typing.commands.empty());
  CHECK(editor.typing());
  CHECK(planner.find(node)->components() == Vec2d{});
  (void)route({TextInput{"12.501"}, KeyInput{InputKey::enter, true}});
  CHECK_FALSE(editor.typing());
  CHECK(planner.find(node)->components().approx({-12.51, 0}));

  click(delta_v_step, 1);
  const auto cursor = control_at(prograde, 0);
  const auto scroll = route({PointerWheel{cursor, 0.5}, PointerWheel{cursor, 0.5}});
  CHECK(scroll.camera.empty());
  CHECK(planner.find(node)->components().approx({-7.51, 0}));
  publish_editor();
  REQUIRE(map.maneuver.editor);
  const auto &controls = map.maneuver.editor->controls;
  const auto radial_value = std::ranges::find_if(controls, [](const auto &control) {
    return control.field == radial && control.step == 0;
  });
  REQUIRE(radial_value != controls.end());
  CHECK(radial_value->text == "+0.00");
  CHECK(planner.find(node)->site.ut_sec == site->ut_sec);

  planner.find(node)->delivered_delta_v = {2, 3};
  click(time, 1);
  publish_editor();
  CHECK(planner.find(node)->site.ut_sec == site->ut_sec + 10);
  CHECK(planner.find(node)->delivered_delta_v == Vec2d{});
  CHECK(planner.find(node)->components().approx({-7.51, 0}));

  click(time, 0);
  (void)route({TextInput{"-10"}, KeyInput{InputKey::enter, true}});
  REQUIRE(editor.typing());
  const auto escape = route({KeyInput{InputKey::escape, true}});
  CHECK_FALSE(escape.scheduler.toggle_pause);
  CHECK_FALSE(editor.typing());
  CHECK(planner.find(node)->site.ut_sec == site->ut_sec + 10);

  publish_editor(false);
  CHECK_FALSE(map.maneuver.editor);
  publish_editor();
  click(erase, 0);
  CHECK(planner.nodes().empty());
  publish_editor();
  CHECK_FALSE(map.maneuver.editor);
}

TEST_CASE("A hyperbolic maneuver preview reaches the SOI beyond one hour") {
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
  const auto id = planner.add(craft, *site);
  REQUIRE(planner.find(id)->set_components({4000, 0}));
  const auto paths = editor.update_preview(planner, universe);
  REQUIRE_FALSE(paths.empty());
  const auto &departure = paths.front();
  REQUIRE(departure.frame == site->frame);
  CHECK_FALSE(departure.closed);
  const auto capture =
      std::ranges::find(departure.markers, OrbitMarkerKind::soi_capture, &TrajectoryMarker::kind);
  REQUIRE(capture != departure.markers.end());
  CHECK(capture->sample.ut_sec == departure.samples.back().ut_sec);
  CHECK(capture->sample.ut_sec > site->ut_sec + 3600);

  const auto escape = std::ranges::find_if(paths, [&](const auto &path) {
    return path.frame == site->frame &&
           std::ranges::find(path.markers, OrbitMarkerKind::soi_escape, &TrajectoryMarker::kind) !=
               path.markers.end();
  });
  REQUIRE(escape != paths.end());
  const auto radius = universe.reference_frames().frame(site->frame).sphere_of_influence_radius;
  CHECK(std::abs(escape->samples.back().position_meters.length() - radius) < 1.0);

  constexpr Viewport viewport{960, 640};
  auto camera = make_map_camera(universe, viewport);
  const auto frame = build_map_frame(universe, camera, viewport, {}, {}, {}, {}, nullptr, paths);
  CHECK(frame.maneuver.arcs.empty());
  CHECK(std::ranges::any_of(frame.draw.trajectory_strips, [](const auto &strip) {
    if (strip.color.r != preview_trajectory_color.srgb_to_linear().r ||
        strip.vertex_opacity.empty())
      return false;
    CHECK(strip.vertices.size() >= 4);
    CHECK(strip.vertex_opacity.size() == strip.vertices.size());
    return true;
  }));
  CHECK(std::ranges::any_of(frame.draw.orbit_markers, [](const auto &marker) {
    return marker.id.preview && marker.kind == OrbitMarkerKind::soi_capture;
  }));
  CHECK(std::ranges::any_of(frame.draw.orbit_markers, [](const auto &marker) {
    return marker.id.preview && marker.kind == OrbitMarkerKind::periapsis;
  }));
}

TEST_CASE("Three maneuver forecasts seed each burn from its predecessor") {
  using namespace flop::view;
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  world.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(world.tick(0).blocked);
  MapTrajectory live;
  (void)live.update(world);

  ManeuverPlanner planner;
  std::array<ManeuverId, 3> ids;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto site = verified_maneuver_site(world, craft, world.ut_sec() + 60 * (i + 1));
    REQUIRE(site);
    ids[i] = planner.add(craft, *site);
    REQUIRE(planner.find(ids[i])->set_components({100, 10}));
  }

  ManeuverMap map;
  auto paths = map.update_preview(planner, world);
  const auto &frames = world.reference_frames();
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto *node = planner.find(ids[i]);
    const auto path = std::ranges::find_if(paths, [&](const auto &path) {
      return path.maneuver_source && path.maneuver_source->node == node->id;
    });
    REQUIRE(path != paths.end());
    REQUIRE(path->seed);
    CHECK(path->seed->state.velocity.approx(node->site.state.velocity + node->planned_delta_v));
    if (i + 1 < ids.size()) {
      const auto *next = planner.find(ids[i + 1]);
      CHECK(path->samples.back().ut_sec == next->site.ut_sec);
      CHECK(
          orbit::sample_conic(frames, *path->seed, next->site.ut_sec).state.approx(next->site.state)
      );
    }
  }
  const auto old_second_site = planner.find(ids[1])->site.state;
  const auto old_third_site = planner.find(ids[2])->site.state;
  const auto third_delta_v = planner.find(ids[2])->planned_delta_v;
  REQUIRE(planner.find(ids[0])->set_components({200, 0}));
  (void)map.update_preview(planner, world);
  CHECK_FALSE(planner.find(ids[1])->site.state.approx(old_second_site));
  CHECK_FALSE(planner.find(ids[2])->site.state.approx(old_third_site));
  CHECK(planner.find(ids[2])->planned_delta_v == third_delta_v);
}