#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/craft/plugins/plugins.hpp"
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

TEST_CASE("Burn windows use local orbital angle at both ends of the scheduled pass") {
  const auto check = [](double radius) {
    constexpr double mu = 1.0e14;
    const orbit::OrbitState reference{1.0e8, {{radius, 0}, {0, std::sqrt(mu / radius)}}, {}};
    const auto period = orbit::geometry(mu, reference).period;
    const auto angular_time = [period](double degrees) { return period * degrees / 360; };
    const auto position = [radius](double degrees) {
      return Vec2d{radius, 0}.rotate(degrees * std::numbers::pi / 180);
    };
    const ManeuverBurnWindow window{
        reference,
        mu,
        period,
        reference.epoch - angular_time(1),
        reference.epoch + angular_time(1),
        position(-1),
        position(1),
        1
    };
    for (const auto offset : {-15.0, 0.0, 15.0}) {
      CHECK(window.covers_time(reference.epoch + angular_time(offset)));
      CHECK(window.covers_position(position(offset)));
    }
    for (const auto offset : {-180.0, -17.0, 17.0, 180.0}) {
      CHECK_FALSE(window.covers_time(reference.epoch + angular_time(offset)));
      CHECK_FALSE(window.covers_position(position(offset)));
    }
    CHECK_FALSE(window.covers_time(reference.epoch - 2 * period));
    CHECK_FALSE(window.covers_time(reference.epoch + period));
  };
  check(1.0e6);
  check(1.0e8);
}

TEST_CASE("Only committed impulses in the scheduled burn window change the remainder") {
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  const auto *vehicle = universe.find_craft(craft);
  REQUIRE(vehicle);
  ManeuverPlanner planner;
  const auto first = planner.add(craft, *site);
  auto later = *site;
  later.ut_sec += 120;
  const auto second = planner.add(craft, later);
  REQUIRE(planner.find(first)->set_components({20, 0}));
  REQUIRE(planner.find(second)->set_components({25, 0}));
  const auto burn = planner.next_burn(*vehicle, universe);
  REQUIRE(burn);
  REQUIRE(burn->node == first);

  REQUIRE(vehicle->control().throttle() == 0);
  const auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);
  const auto impulse = 1.25 * planner.find(first)->planned_delta_v;
  auto event = world::AppliedDeltaV{
      craft,
      site->ut_sec - 1.0e6,
      impulse,
      site->frame,
      site->state,
      {site->state.position, site->state.velocity + impulse}
  };
  planner.record_burns(burns, universe, {{{event}}});
  CHECK(planner.find(first)->delivered_delta_v == Vec2d{});
  event.ut_sec = site->ut_sec;
  planner.record_burns(burns, universe, {{{event}}});
  CHECK(planner.find(first)->delivered_delta_v == impulse);
  CHECK(
      planner.find(first)->remaining_delta_v().approx(-0.25 * planner.find(first)->planned_delta_v)
  );
  CHECK(planner.find(second)->delivered_delta_v == Vec2d{});
  REQUIRE(planner.find(first)->execution);
  CHECK(planner.find(first)->execution->entry.state == event.before);
  later.ut_sec = site->ut_sec + 10;
  CHECK_FALSE(planner.find(first)->move_to(later));
  CHECK_FALSE(planner.find(first)->set_components({10, 0}));
  CHECK_FALSE(planner.finish_burn(second, universe));
  CHECK(planner.find(first)->delivered_delta_v == impulse);
}

TEST_CASE("An executing burn holds the chain steady and Done rebases from the actual orbit") {
  using namespace flop::platform;
  using namespace flop::view;
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const double now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 120));

  ManeuverPlanner planner;
  ManeuverMap map;
  const auto start = verified_maneuver_site(universe, craft, now);
  const auto next = verified_maneuver_site(universe, craft, now + 60);
  const auto last = verified_maneuver_site(universe, craft, now + 120);
  REQUIRE(start);
  REQUIRE(next);
  REQUIRE(last);
  const auto a = planner.add(craft, *start);
  const auto b = planner.add(craft, *next);
  const auto c = planner.add(craft, *last);
  REQUIRE(planner.find(a)->set_components({100, 15}));
  REQUIRE(planner.find(b)->set_components({40, 0}));
  REQUIRE(planner.find(c)->set_components({80, 20}));
  const auto b_delta_v = planner.find(b)->planned_delta_v;
  const auto c_delta_v = planner.find(c)->planned_delta_v;
  const auto original = map.update_preview(planner, universe);
  REQUIRE_FALSE(original.empty());
  REQUIRE(original.front().seed);
  const auto planned_exit = *original.front().seed;
  const auto planned_b = planner.find(b)->site.state;
  const auto planned_c = planner.find(c)->site.state;

  universe.controls().submit(world::ControlManager::SetThrottle{0.5});
  for (int i = 0; i < 2; ++i) {
    const auto burns = planner.prepare_burns(universe);
    const auto tick = universe.tick(0.1);
    REQUIRE_FALSE(tick.blocked);
    REQUIRE_FALSE(tick.facts.empty());
    planner.record_burns(burns, universe, tick);
    const auto preview = map.update_preview(planner, universe);
    REQUIRE_FALSE(preview.empty());
    CHECK(preview.front().seed == planned_exit);
    CHECK(planner.find(b)->site.state == planned_b);
    CHECK(planner.find(c)->site.state == planned_c);
  }
  REQUIRE(planner.find(a)->execution);
  CHECK(planner.find(a)->delivered_delta_v != Vec2d{});
  CHECK_FALSE(planner.find(a)->burn_satisfied());
  const auto actual = universe.sample_live_craft(craft);
  REQUIRE(actual);
  auto old_site = *start;
  old_site.ut_sec = now + 0.15;
  const auto missed = planner.add(craft, old_site);

  constexpr Viewport size{960, 640};
  const auto viewport = MapViewport::full(size, size);
  const auto camera = make_map_camera(universe, size);
  PresentedMap presented{viewport, size, {size, 1}, {}};
  REQUIRE(map.route(KeyInput{InputKey::n, true}, &presented, {}, true, planner, universe));
  auto frame = build_map_frame(universe, camera, size);
  map.draw(frame, viewport, camera, planner, universe, {}, true);
  presented.maneuver = std::move(frame.maneuver);
  REQUIRE(presented.maneuver.editor);
  const auto &controls = presented.maneuver.editor->controls;
  const auto done = std::ranges::find(controls, ManeuverField::done, &ManeuverEditorControl::field);
  REQUIRE(done != controls.end());
  const Vec2d point{done->rect.x + 4.0, done->rect.y + 4.0};
  REQUIRE(map.route(
      PointerEdge{PointerButton::left, point, true}, &presented, point, true, planner, universe
  ));
  REQUIRE(map.route(
      PointerEdge{PointerButton::left, point, false}, &presented, point, true, planner, universe
  ));
  CHECK_FALSE(planner.find(a));
  REQUIRE(planner.find(missed));
  CHECK(planner.missed_at_handoff(*planner.find(missed)));
  const auto *completed = planner.last_burn(craft);
  REQUIRE(completed);
  CHECK(
      completed->actual_exit ==
      orbit::OrbitState{actual->ut_sec, actual->state, actual->output_frame_id}
  );

  const auto rebased = map.update_preview(planner, universe);
  REQUIRE_FALSE(rebased.empty());
  REQUIRE(rebased.front().maneuver_source);
  CHECK(rebased.front().maneuver_source->node == b);
  REQUIRE(rebased.front().seed);
  const auto actual_b = verified_maneuver_site(universe, craft, next->ut_sec);
  REQUIRE(actual_b);
  CHECK(planner.find(b)->site.state == actual_b->state);
  CHECK(planner.find(b)->site.ut_sec == next->ut_sec);
  CHECK(planner.find(b)->planned_delta_v == b_delta_v);
  CHECK(planner.find(c)->site.ut_sec == last->ut_sec);
  CHECK(planner.find(c)->planned_delta_v == c_delta_v);
  CHECK(planner.find(c)->site.state.approx(
      orbit::sample_conic(universe.reference_frames(), *rebased.front().seed, last->ut_sec).state
  ));
}

TEST_CASE("Burn completion clamps the remaining delta-v tolerance across burn sizes") {
  const auto check = [](double planned, double inside, double outside) {
    ManeuverNode node{1, {}, {}, {planned, 0}, {planned, inside}};
    CHECK(node.burn_satisfied());
    node.delivered_delta_v.y = outside;
    CHECK_FALSE(node.burn_satisfied());
  };
  check(0.05, 0.004, 0.006);
  check(1, 0.009, 0.011);
  check(10, 0.049, 0.051);
  check(1000, 0.99, 1.01);
}

TEST_CASE("A satisfied burn hands off only after applied delta-v goes quiet") {
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  ManeuverPlanner planner;
  const auto id = planner.add(craft, *site);
  REQUIRE(planner.find(id)->set_components({10, 0}));
  const auto impulse = 0.996 * planner.find(id)->planned_delta_v;
  const auto event = world::AppliedDeltaV{
      craft,
      site->ut_sec,
      impulse,
      site->frame,
      site->state,
      {site->state.position, site->state.velocity + impulse}
  };
  const auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);
  planner.record_burns(burns, universe, {{{event}}});
  REQUIRE(planner.find(id)->burn_satisfied());
  REQUIRE(planner.find(id)->execution);
  auto *command = (*universe.crafts().begin()).find_auto_steer_command();
  REQUIRE(command);
  command->set_auto_steer_enabled(true, 0);
  command->set_auto_steer_mode(craft::AutoSteerMode::maneuver);
  planner.update_maneuver_holds(universe);
  CHECK(command->auto_steer_mode() == craft::AutoSteerMode::maneuver);
  auto tick = universe.tick(0.1);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick);
  REQUIRE(planner.find(id));
  tick = universe.tick(0.2);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick);
  CHECK_FALSE(planner.find(id));
  CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
  REQUIRE(planner.last_burn(craft));
  CHECK(planner.last_burn(craft)->actual_exit.epoch == universe.ut_sec());
}

TEST_CASE("Map maneuver hold follows the remaining burn vector while throttle stays manual") {
  using craft::AutoSteerMode;
  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{id});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto site = verified_maneuver_site(universe, id, universe.ut_sec());
  REQUIRE(site);
  auto vehicles = universe.crafts();
  const auto selected = std::ranges::find(vehicles, id, [](const auto &craft) {
    return static_cast<world::CraftId>(craft.runtime_id());
  });
  REQUIRE(selected != vehicles.end());
  auto &craft = *selected;
  auto *command = craft.find_auto_steer_command();
  REQUIRE(command);
  command->set_auto_steer_enabled(true, 0.0);
  craft.control().set_throttle(0.25);

  ManeuverPlanner planner;
  const auto first = planner.add(id, *site);
  REQUIRE(planner.find(first)->set_components({60, -12}));
  const auto direction = planner.steering_direction(craft, universe);
  REQUIRE(direction);
  const auto hud = view::build_map_hud(universe, 0.0, direction);
  REQUIRE(hud.auto_steer);
  REQUIRE(hud.auto_steer->maneuver);
  CHECK(hud.auto_steer->maneuver->approx({direction->x, -direction->y}));
  universe.controls().submit(
      world::ControlManager::SelectAutoSteerHold{
          id, AutoSteerMode::maneuver, std::atan2(direction->y, direction->x) - std::numbers::pi / 2
      }
  );
  REQUIRE_FALSE(universe.tick(0).blocked);
  universe.controls().advance_auto_steer(0.1);
  planner.update_maneuver_holds(universe);
  CHECK(command->auto_steer_mode() == AutoSteerMode::maneuver);
  CHECK(Vec2d{0, 1}.rotate(command->auto_steer_target_rad()).approx(*direction));

  auto *node = planner.find(first);
  node->delivered_delta_v = node->planned_delta_v - Vec2d{-5, 8};
  planner.update_maneuver_holds(universe);
  CHECK(
      Vec2d{0, 1}.rotate(command->auto_steer_target_rad()).approx(Vec2d{-5, 8} / std::hypot(5, 8))
  );
  node->delivered_delta_v = node->planned_delta_v;
  planner.update_maneuver_holds(universe);
  CHECK_FALSE(planner.steering_direction(craft, universe));
  CHECK(command->auto_steer_mode() == AutoSteerMode::manual);
  CHECK(craft.control().throttle() == 0.25);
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
  REQUIRE(planner.nodes().size() == 1);
  REQUIRE(press({58, 50}));
  planner.erase(planner.nodes().front().id);
  map.maneuver.grips.clear();
  REQUIRE(press({58, 50}));
  REQUIRE(planner.nodes().size() == 1);
  CHECK(planner.nodes().front().site.ut_sec == now + 14);
}

TEST_CASE("Maneuver picking uses the source forecast and respects its branch cutoff") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto now = universe.ut_sec();
  const auto site = verified_maneuver_site(universe, craft, now);
  REQUIRE(site);
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));

  ManeuverMap editor;
  ManeuverPlanner planner;
  const auto first = planner.add(craft, *site);
  REQUIRE(planner.find(first)->set_components({100, 0}));
  const auto previews = editor.update_preview(planner, universe);
  REQUIRE_FALSE(previews.empty());
  const auto seed = previews.front().seed;
  REQUIRE(seed);
  const auto source = previews.front().maneuver_source;
  REQUIRE(source);

  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  const MapArcPick live{site->frame, site->frame, {{{40, 50}, now + 30}, {{60, 50}, now + 50}}};
  auto predicted = live;
  predicted.maneuver_source = source;
  map.maneuver.arcs = {live};
  const auto press = [&](Vec2d point) {
    return editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner, universe);
  };
  REQUIRE(press({50, 50}));
  REQUIRE(planner.nodes().size() == 1);
  REQUIRE(press({50, 50})); // Leave earliest-node editing.

  map.maneuver.arcs.push_back(predicted);
  SECTION("Picking overlapping arcs uses the eligible predicted arc") {
    REQUIRE(press({50, 50}));
  }
  SECTION("A forecast label can take priority over a nearby arc") {
    OrbitMarkerId marker{craft, site->frame, OrbitMarkerKind::periapsis, now + 40};
    marker.preview = true;
    marker.maneuver_source = source;
    map.labels.push_back({marker, {45, 45, 10, 10}, {}});
    map.maneuver.labels.push_back({marker, now + 40});
    REQUIRE(press({54, 50}));
  }
  SECTION("An earlier frame's route cannot place past the new cutoff") {
    const auto cutoff_site = verified_maneuver_site(universe, craft, now + 20);
    REQUIRE(cutoff_site);
    planner.add(craft, *cutoff_site);
    REQUIRE(press({50, 50}));
    REQUIRE(planner.nodes().size() == 2);
    CHECK(planner.nodes().back().site.ut_sec == now + 20);
    return;
  }
  SECTION("A stale forecast revision cannot place a maneuver") {
    ++map.maneuver.arcs.back().maneuver_source->revision;
    REQUIRE(press({50, 50}));
    CHECK(planner.nodes().size() == 1);
    return;
  }
  REQUIRE(planner.nodes().size() == 2);
  const auto &second = planner.nodes().back().site;
  CHECK(second.ut_sec == now + 40);
  const auto expected = orbit::sample_conic(universe.reference_frames(), *seed, second.ut_sec);
  CHECK(second.state.approx(expected.state));
  const auto live_site = verified_maneuver_site(universe, craft, second.ut_sec);
  REQUIRE(live_site);
  CHECK_FALSE(second.state.velocity.approx(live_site->state.velocity));
}

TEST_CASE("Predicted maneuver times can move along their incoming forecast") {
  using namespace flop::platform;
  using namespace flop::view;
  using enum ManeuverField;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const double now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));
  const auto initial = verified_maneuver_site(universe, craft, now);
  const auto original = verified_maneuver_site(universe, craft, now + 60);
  REQUIRE(initial);
  REQUIRE(original);

  ManeuverPlanner planner;
  const auto first = planner.add(craft, *initial);
  REQUIRE(planner.find(first)->set_components({100, 0}));
  const auto second = planner.add(craft, *original);
  ManeuverMap editor;
  constexpr Viewport size{960, 640};
  const auto viewport = MapViewport::full(size, size);
  const auto camera = make_map_camera(universe, size);
  PresentedMap map{viewport, size, {size, 1}, {}};
  map.maneuver.grips.push_back({second, original->frame, {50, 50}, {}, 0, 5});
  const auto route = [&](const InputEvent &event, std::optional<Vec2d> point, bool pane = true) {
    return editor.route(event, &map, point, true, planner, universe, pane);
  };
  REQUIRE(route(KeyInput{InputKey::n, true}, Vec2d{50, 50}));

  const auto publish = [&] {
    const auto preview = editor.update_preview(planner, universe);
    auto frame = build_map_frame(
        universe, camera, size, {}, {}, {}, {}, &viewport, preview, {}, editor.time_edit_paths()
    );
    editor.draw(frame, viewport, camera, planner, universe, {}, true);
    map.maneuver = std::move(frame.maneuver);
    REQUIRE(map.maneuver.editor);
  };
  publish();
  const auto control_for = [&](ManeuverField field, int step) {
    const auto &controls = map.maneuver.editor->controls;
    const auto found = std::ranges::find_if(controls, [&](const auto &control) {
      return control.field == field && control.step == step;
    });
    REQUIRE(found != controls.end());
    REQUIRE(found->enabled);
    return Vec2d{found->rect.x + found->rect.width * 0.5, found->rect.y + found->rect.height * 0.5};
  };
  double expected_ut = now + 70;
  SECTION("The time field can step forward or backward") {
    const auto point = control_for(time, 0);
    REQUIRE(route(PointerWheel{point, -1}, point));
    publish();
    CHECK(planner.find(second)->site.ut_sec == now + 50);
    REQUIRE(route(PointerWheel{point, 2}, point));
  }
  SECTION("Typing across the next burn leaves the time unchanged") {
    const auto next = verified_maneuver_site(universe, craft, now + 90);
    REQUIRE(next);
    planner.add(craft, *next);
    const auto point = control_for(time, 0);
    REQUIRE(route(PointerEdge{PointerButton::left, point, true}, point));
    REQUIRE(route(TextInput{std::to_string(now + 95)}, {}));
    REQUIRE(route(KeyInput{InputKey::enter, true}, {}));
    publish();
    const auto &labels = map.maneuver.editor->labels;
    CHECK(
        std::ranges::find(labels, "Time crosses another maneuver", &ManeuverEditorLabel::text) !=
        labels.end()
    );
    CHECK(planner.find(second)->site.ut_sec == now + 60);
    return;
  }
  SECTION("The orbit button uses the incoming conic period") {
    const orbit::OrbitState seed{
        now,
        {initial->state.position, initial->state.velocity + planner.find(first)->planned_delta_v},
        initial->frame
    };
    const double mu = universe.reference_frames().frame(seed.frame_id).gravitational_parameter;
    expected_ut = now + 60 + orbit::geometry(mu, seed).period;
    const auto point = control_for(orbit, 1);
    REQUIRE(route(PointerEdge{PointerButton::left, point, true}, point));
    REQUIRE(route(PointerEdge{PointerButton::left, point, false}, point));
  }
  SECTION("Dragging later follows the incoming conic beyond the visible branch") {
    REQUIRE_FALSE(map.maneuver.time_edit_arcs.empty());
    const auto incoming = map.maneuver.time_edit_arcs.front().maneuver_source;
    REQUIRE(incoming);
    map.maneuver.time_edit_arcs = {
        {original->frame,
         original->frame,
         {{{50, 50}, now + 60}, {{90, 50}, now + 80}},
         0,
         {},
         {},
         incoming}
    };
    map.maneuver.grips = {{second, original->frame, {50, 50}, {}, 0, 5}};
    REQUIRE(route(PointerEdge{PointerButton::left, {50, 50}, true}, Vec2d{50, 50}, false));
    REQUIRE(route(PointerMotion{{70, 50}, {20, 0}}, Vec2d{70, 50}, false));
    REQUIRE(route(PointerEdge{PointerButton::left, {70, 50}, false}, Vec2d{70, 50}, false));
  }
  publish();
  const auto &site = planner.find(second)->site;
  CHECK(std::abs(site.ut_sec - expected_ut) < 1e-6);
  const orbit::OrbitState seed{
      now,
      {initial->state.position, initial->state.velocity + planner.find(first)->planned_delta_v},
      initial->frame
  };
  CHECK(
      site.state.approx(orbit::sample_conic(universe.reference_frames(), seed, site.ut_sec).state)
  );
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
  REQUIRE(planner.find(node)->set_components({0, 10}));
  const auto *vehicle = universe.find_craft(craft);
  REQUIRE(vehicle);
  const auto original_direction = planner.steering_direction(*vehicle, universe);
  REQUIRE(original_direction);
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
  REQUIRE(editor.draft());
  const auto draft_direction = planner.steering_direction(*vehicle, universe, editor.draft());
  REQUIRE(draft_direction);
  CHECK_FALSE(draft_direction->approx(*original_direction));
  CHECK(draft_direction->approx(
      editor.draft()->remaining_delta_v() / editor.draft()->remaining_delta_v().length()
  ));
  const auto committed = planner.steering_direction(*vehicle, universe);
  REQUIRE(committed);
  CHECK(committed->approx(*original_direction));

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
      {4000 * std::expm1(10 / 1101.4535850411492) / std::expm1(1.0), 10}
  ));
  CHECK_FALSE(editor.draft());
  const auto released_direction = planner.steering_direction(*vehicle, universe);
  REQUIRE(released_direction);
  CHECK(released_direction->approx(*draft_direction));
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
  REQUIRE(request_maneuver_coverage(universe, craft, start + period));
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
  planner.erase(planner.nodes().front().id);
  const MapLabelId label =
      OrbitMarkerId{craft, seed.frame_id, OrbitMarkerKind::periapsis, seed.epoch};
  map.labels.push_back({label, {10, 10, 10, 10}, {}});
  map.maneuver.labels.push_back({label, now, period});
  REQUIRE(press({15, 15}));
  REQUIRE(planner.nodes().size() == 1);
  CHECK(planner.nodes().front().site.ut_sec == now + period);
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
  CHECK(escape + 1 == paths.end());
  const auto radius = universe.reference_frames().frame(site->frame).sphere_of_influence_radius;
  CHECK(std::abs(escape->samples.back().position_meters.length() - radius) < 1.0);

  constexpr Viewport viewport{960, 640};
  auto camera = make_map_camera(universe, viewport);
  const auto frame = build_map_frame(universe, camera, viewport, {}, {}, {}, {}, nullptr, paths);
  CHECK(std::ranges::any_of(frame.maneuver.arcs, [&](const auto &arc) {
    return arc.maneuver_source == departure.maneuver_source && arc.points.size() > 1;
  }));
  CHECK(std::ranges::any_of(frame.draw.trajectory_strips, [](const auto &strip) {
    if (strip.color.r != maneuver_trajectory_palette[1].srgb_to_linear().r ||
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

TEST_CASE("The first maneuver preview includes the arc after escape") {
  using namespace flop::view;
  world::Universe universe(
      {{"Sun", 3e6, 9.8, 86400, {}},
       {"Planet", 1000, 5, 86400, world::BodyOrbitConfig{"Sun", 2e9, 0, 0, 0, 0}}}
  );
  constexpr double radius = 5000;
  const double speed = std::sqrt(universe.body("Planet").gravitational_parameter() / radius);
  const auto craft = universe.add_craft(
      {"Probe",
       craft::CraftOrbitState{"Planet", {{radius, 0}, {0, speed}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  REQUIRE(request_maneuver_coverage(universe, craft, 0));
  const auto site = verified_maneuver_site(universe, craft, 0);
  REQUIRE(site);

  ManeuverPlanner planner;
  const auto node = planner.add(craft, *site);
  REQUIRE(planner.find(node)->set_components({55 - speed, 0}));
  ManeuverMap map;
  const auto paths = map.update_preview(planner, universe);
  REQUIRE(paths.size() >= 2);
  CHECK(paths.front().frame == universe.frame_id("Planet"));
  CHECK(paths[1].frame == universe.frame_id("Sun"));
  CHECK(paths.front().samples.back().ut_sec == paths[1].samples.front().ut_sec);
  CHECK(paths[1].samples.back().ut_sec > paths[1].samples.front().ut_sec);
  REQUIRE(paths.front().maneuver_source);
  CHECK(paths.front().maneuver_source->node == node);
  CHECK(paths[1].maneuver_source == paths.front().maneuver_source);
}

TEST_CASE("A later maneuver keeps its verified site beyond the visible pass") {
  using namespace flop::view;
  world::Universe universe({{"Root", 1000, 100, 86400, {}}});
  constexpr double radius = 9000;
  const double mu = universe.body("Root").gravitational_parameter();
  const double speed = std::sqrt(mu / radius);
  const double period = 2 * std::numbers::pi * radius / speed;
  const auto craft = universe.add_craft(
      {"Probe",
       craft::CraftOrbitState{"Root", {{radius, 0}, {0, speed}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto first = verified_maneuver_site(universe, craft, 0);
  REQUIRE(first);
  const double later_ut = 3.25 * period;
  REQUIRE(request_maneuver_coverage(universe, craft, later_ut));
  const auto second = verified_maneuver_site(universe, craft, later_ut);
  REQUIRE(second);

  ManeuverPlanner planner;
  const auto first_id = planner.add(craft, *first);
  const auto second_id = planner.add(craft, *second);
  ManeuverMap map;
  const auto paths = map.update_preview(planner, universe);
  REQUIRE(paths.size() == 2);
  REQUIRE(paths.front().maneuver_source);
  CHECK(paths.front().maneuver_source->node == first_id);
  CHECK(paths.front().verified_end_ut < 1.01 * period);
  CHECK(planner.find(second_id)->site.ut_sec == later_ut);
  CHECK(paths.back().samples.front().ut_sec == later_ut);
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
  const auto live_paths = live.update(world);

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
  constexpr Viewport viewport{960, 640};
  const auto camera = make_map_camera(world, viewport);
  const auto &last_path = paths.back();
  const auto &last_sample = last_path.samples.back();
  OrbitMarkerId approach_id{craft, last_path.frame, OrbitMarkerKind::encounter, last_sample.ut_sec};
  approach_id.maneuver_source = last_path.maneuver_source;
  const std::array approaches{MapEncounter{
      approach_id,
      last_sample.position_meters,
      last_sample.position_meters,
      0,
      last_sample.ut_sec,
      {last_path.samples.front().ut_sec, last_sample.ut_sec}
  }};
  const auto frame =
      build_map_frame(world, camera, viewport, live_paths, {}, {}, {}, nullptr, paths, approaches);
  const auto same_rgb = [](Color first, Color second) {
    return first.r == second.r && first.g == second.g && first.b == second.b;
  };
  for (const auto &arc : frame.maneuver.arcs) {
    if (!arc.maneuver_source) CHECK(same_rgb(arc.color, craft_trajectory_color.srgb_to_linear()));
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto arc = std::ranges::find_if(frame.maneuver.arcs, [&](const auto &arc) {
      return arc.maneuver_source && arc.maneuver_source->node == ids[i];
    });
    REQUIRE(arc != frame.maneuver.arcs.end());
    CHECK(same_rgb(arc->color, maneuver_trajectory_palette[i + 1].srgb_to_linear()));
  }
  REQUIRE(frame.draw.approach_connectors.size() == 1);
  const auto connector_color = frame.draw.approach_connectors.front().forecast_color;
  REQUIRE(connector_color);
  CHECK(same_rgb(*connector_color, maneuver_trajectory_palette[3].srgb_to_linear()));
  for (const auto &marker : frame.draw.orbit_markers) {
    if (marker.kind != OrbitMarkerKind::encounter) continue;
    REQUIRE(marker.forecast_color);
    CHECK(same_rgb(*marker.forecast_color, *connector_color));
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
TEST_CASE("Maneuver context menus use the captured trajectory point or node") {
  using namespace flop::platform;
  using namespace flop::view;

  auto scene = load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  universe.controls().submit(world::ControlManager::SelectCraft{craft});
  REQUIRE_FALSE(universe.tick(0).blocked);
  const auto now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));
  const auto early = verified_maneuver_site(universe, craft, now + 20);
  REQUIRE(early);

  constexpr Viewport size{640, 400};
  PresentedMap map{MapViewport::full(size, size), size, {size, 1}, {}};
  map.maneuver.arcs = {
      {early->frame, early->frame, {{{100, 120}, now + 30}, {{140, 120}, now + 50}}}
  };
  ManeuverPlanner planner;
  ManeuverMap editor;
  InputRouter router;
  const InputRouteContext context{
      .active = ViewMode::map,
      .logical = size,
      .drawable = size,
      .presented_map = &map,
      .maneuver_map = &editor,
      .maneuvers = &planner,
      .universe = &universe
  };
  const auto input = [&](std::initializer_list<InputEvent> events) {
    return router.route({events.begin(), events.size()}, context);
  };
  const PointerEdge open{PointerButton::right, {120, 120}, true};
  const KeyInput select{InputKey::n, true};

  SECTION("The hover shortcut adds a maneuver at the same trajectory point") {
    const auto added = input({PointerMotion{open.pixels, {}}, select});
    CHECK_FALSE(added.context_menu);
    REQUIRE(planner.nodes().size() == 1);
    CHECK(planner.nodes().front().site.ut_sec == now + 40);
  }

  SECTION("Keyboard activation uses the picked UT even after the pointer moves") {
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    CHECK(menu.context_menu->rows.front().text == "[N] Add maneuver");
    CHECK(menu.context_menu->rows.front().enabled);
    CHECK_FALSE(input({PointerMotion{{420, 300}, {}}, select}).context_menu);
    REQUIRE(planner.nodes().size() == 1);
    CHECK(planner.nodes().front().site.ut_sec == now + 40);
  }

  SECTION("A click edits the exact existing node without adding another") {
    const auto other = planner.add(craft, *early);
    const auto later = verified_maneuver_site(universe, craft, now + 60);
    REQUIRE(later);
    const auto wanted = planner.add(craft, *later);
    map.maneuver.grips = {
        {other, early->frame, {420, 100}, {}, 0, 5}, {wanted, later->frame, {120, 120}, {}, 0, 5}
    };
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    CHECK(menu.context_menu->rows.front().text == "[N] Edit maneuver");
    CHECK(menu.context_menu->rows.front().enabled);
    const auto edited = input(
        {PointerEdge{PointerButton::left, {130, 130}, true},
         PointerEdge{PointerButton::left, {130, 130}, false}}
    );
    CHECK_FALSE(edited.context_menu);
    REQUIRE(planner.nodes().size() == 2);
    view::CameraState camera{craft};
    auto frame = build_map_frame(universe, camera, size);
    editor.draw(frame, map.viewport, camera, planner, universe, {}, true);
    REQUIRE(frame.maneuver.editor);
    CHECK(frame.maneuver.editor->node == wanted);
  }

  SECTION("A route invalidated while the menu is open disables both activation paths") {
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    REQUIRE(menu.context_menu->rows.front().enabled);
    planner.add(craft, *early);

    const auto keyed = input({select});
    REQUIRE(keyed.context_menu);
    CHECK_FALSE(keyed.context_menu->rows.front().enabled);
    const auto clicked = input(
        {PointerEdge{PointerButton::left, {130, 130}, true},
         PointerEdge{PointerButton::left, {130, 130}, false}}
    );
    REQUIRE(clicked.context_menu);
    CHECK_FALSE(clicked.context_menu->rows.front().enabled);
    CHECK(clicked.picks.empty());
    CHECK(planner.nodes().size() == 1);
  }

  SECTION("A past point opens a disabled action instead of snapping to a nearby future point") {
    auto &points = map.maneuver.arcs.front().points;
    points = {{{100, 120}, now - 20}, {{140, 120}, now + 20}};
    const auto hovered = input({PointerMotion{{112, 120}, {}}, select});
    CHECK_FALSE(hovered.context_menu);
    CHECK(planner.nodes().empty());
    const auto menu = input({PointerEdge{PointerButton::right, {112, 120}, true}});
    REQUIRE(menu.context_menu);
    CHECK(menu.context_menu->rows.front().text == "[N] Add maneuver");
    CHECK_FALSE(menu.context_menu->rows.front().enabled);
    CHECK(planner.nodes().empty());
  }
}
