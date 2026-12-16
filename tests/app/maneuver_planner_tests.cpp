#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <tuple>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game.hpp"
#include "flop/app/game_scene.hpp"
#include "flop/app/maneuver_planner.hpp"
#include "flop/craft/config.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/view/input_router.hpp"
#include "flop/view/maneuver_map.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/screen.hpp"
#include "flop/world/universe.hpp"

#include "fixtures/flyby-v1.hpp"
#include "support/orbital_scene.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

using namespace flop;
using namespace flop::app;

namespace {
world::CraftId add_bound_probe(world::Universe &universe) {
  return universe.add_craft(
      {"Probe",
       craft::CraftOrbitState{"Hamswell", {{3300000, 0}, {0, 5300}}, 0},
       {},
       {{"Pod", "probe", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 800, true, {}, {}}}
  );
}

bool set_components(ManeuverPlanner &planner, ManeuverId id, Vec2d value) {
  auto draft = *planner.find(id);
  return draft.set_components(value) && planner.commit_edit(draft);
}

// A craft whose single engine thrusts along local +y through the centerline, so a
// straight burn applies no torque and completes deterministically. The attitude angle
// rotates the whole craft, so the thrust direction is predictable but need not be prograde.
craft::CraftConfig aligned_burn_craft(double attitude_rad = 0.0) {
  using craft::CraftOrbitState;
  using craft::plugin::CommandConfig;
  using craft::plugin::EngineConfig;
  using craft::plugin::ResourceConfig;
  craft::CraftConfig config{
      "Aligned",
      CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {attitude_rad, 0.0},
      {
          {"Pod", "pod", "Pod", {0, 0}, 0, {}, {{"CommandPlugin", true, CommandConfig{}}}},
          {"Engine",
           "engine",
           "Engine",
           {0, -2},
           0,
           {},
           {{"EnginePlugin", true, EngineConfig{100.0, 980.0, {0, 1}, {{"NTO", 1.0}}}},
            {"ResourceContainerPlugin",
             true,
             ResourceConfig{{{"NTO", 100.0}}, {{"NTO", 100.0}}, {}}}}},
      },
  };
  config.plugins_resolved = true;
  return config;
}

std::vector<craft::ResourceTypeConfig> aligned_resources() {
  return {{"NTO", "N2O4", 1.0, craft::ResourceFlow::stage}};
}

std::vector<craft::PartTypeConfig> aligned_part_types() {
  return {{"Pod", "Pod", 400, true, {}}, {"Engine", "Engine", 200, true, {}}};
}

// Open (or reuse) a session on a craft and submit one command through it, as a pilot would.
template <class Command>
void submit_command(world::Universe &universe, world::CraftId craft, Command command) {
  auto id = universe.session_for_craft(craft);
  if (id == world::ControlSessionId::invalid) {
    const auto opened = universe.open_control(craft);
    REQUIRE(opened);
    id = *opened;
  }
  universe.control(id)->submit(std::move(command));
}

// Compute maneuver guidance and forward it through each craft's session, as the app does,
// then drain so it applies before the next step.
void apply_guidance(world::Universe &universe, const ManeuverPlanner &planner) {
  for (const auto &entry : planner.maneuver_guidance(universe)) {
    const auto id = universe.session_for_craft(entry.craft);
    if (id != world::ControlSessionId::invalid)
      universe.control(id)->submit(world::SetManeuverGuidance{entry.direction});
  }
  (void)universe.step(flop::world::StepRequest::service).commands;
}
} // namespace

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
  // A non-torquing craft already pointed prograde burns straight, so burn progress is
  // deterministic. Progress is the remaining velocity to the planned post-burn orbit,
  // measured at the maneuver's scheduled UT; a far-future node never picks it up.
  std::vector<world::BodyConfig> bodies{{"Hamswell", 3.0e6, 9.8, 86400, {}}};
  world::Universe universe({.bodies = bodies, .resources = aligned_resources()});
  const auto craft = universe.add_craft(aligned_burn_craft(), aligned_part_types());
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  const auto *vehicle = universe.find_craft(craft);
  REQUIRE(vehicle);
  ManeuverPlanner planner;
  const auto first = planner.add(craft, *site);
  auto later = *site;
  later.ut_sec += 120;
  const auto second = planner.add(craft, later);
  REQUIRE(set_components(planner, first, {20, 0}));
  REQUIRE(set_components(planner, second, {25, 0}));
  const auto target_velocity = site->state.velocity + planner.find(first)->planned_delta_v;
  const auto burn = planner.next_burn(*vehicle, universe);
  REQUIRE(burn);
  REQUIRE(burn->node == first);

  REQUIRE(vehicle->control().throttle() == 0);
  submit_command(universe, craft, world::SetThrottle{1.0});
  const auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);
  REQUIRE(burns.front().node == first);
  const auto tick = UniverseTickAccess::tick(universe, 0.1);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick.blocked.has_value());

  // delivered = planned - remaining, where remaining is target velocity at the site minus
  // the craft's current state coasted back to the site (the metric's t_ref).
  const auto after = universe.sample_live_craft(craft);
  REQUIRE(after);
  const orbit::OrbitState current{after->ut_sec, after->state, after->output_origin_id};
  const auto at_ref = orbit::sample_conic(universe.orbital_origins(), current, site->ut_sec);
  const auto remaining = target_velocity - at_ref.state.velocity;
  const auto delivered = planner.find(first)->delivered_delta_v;
  CHECK(delivered != Vec2d{});
  CHECK(planner.find(first)->remaining_delta_v().approx(remaining, 1e-6, 1e-9));
  CHECK(delivered.approx(planner.find(first)->planned_delta_v - remaining, 1e-6, 1e-9));
  // The straight prograde burn makes real progress toward the target.
  CHECK(delivered.x > 0);
  CHECK(
      planner.find(first)->remaining_delta_v().length() <
      planner.find(first)->planned_delta_v.length()
  );
  // The far-future node is outside its own window and never accrues progress.
  CHECK(planner.find(second)->delivered_delta_v == Vec2d{});
  REQUIRE(planner.find(first)->execution);

  // The executing node locks: it cannot be moved, re-timed or re-aimed.
  later.ut_sec = site->ut_sec + 10;
  auto locked = *planner.find(first);
  CHECK_FALSE(locked.move_to(later));
  CHECK_FALSE(planner.commit_edit(locked));
  CHECK_FALSE(set_components(planner, first, {10, 0}));
  CHECK_FALSE(planner.finish_burn(second, universe));
  CHECK(planner.find(first)->delivered_delta_v == delivered);
}

TEST_CASE("A nominal step ending outside the burn window logs no delta-v") {
  Game game;
  game.scene.universe = std::make_unique<world::Universe>(world::UniverseConfig{
      .bodies = {{"Hamswell", 3.0e6, 9.8, 86400, {}}}, .resources = aligned_resources()
  });
  auto &universe = *game.scene.universe;
  const auto craft = universe.add_craft(aligned_burn_craft(), aligned_part_types());
  const auto site = verified_maneuver_site(universe, craft, 0).value();
  const auto node = game.maneuvers.add(craft, site);
  REQUIRE(set_components(game.maneuvers, node, {20, 0}));
  const auto window = game.maneuvers.next_burn(universe.craft(craft), universe).value().window;
  double inside = 0;
  double outside = window.period / 2;
  for (int i = 0; i < 64; ++i) {
    const double mid = std::midpoint(inside, outside);
    if (window.covers_time(mid)) inside = mid;
    else outside = mid;
  }
  const double start = inside - 0.10;
  REQUIRE(window.covers_time(start + world::NOMINAL_STEP_SEC));
  REQUIRE_FALSE(window.covers_time(start + 20 * world::NOMINAL_STEP_SEC));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, start).blocked);
  const auto &ship = universe.craft(craft);
  const auto *tank = ship.part("engine").get_plugin<craft::plugin::ResourcePlugin>();
  REQUIRE(tank);
  const double before = tank->find_slot("NTO")->amount_units;
  submit_command(universe, craft, world::SetThrottle{0.5});
  universe.submit(world::StepWarp{4});

  const auto step = game.advance(world::NOMINAL_STEP_SEC, false);
  REQUIRE_FALSE(step.blocked);
  CHECK(step.completed_steps == 1);
  CHECK(universe.warp().warp == 20);
  CHECK(universe.ut_sec() - start == Catch::Approx(20 * world::NOMINAL_STEP_SEC));
  CHECK(tank->find_slot("NTO")->amount_units < before);
  REQUIRE(game.maneuvers.find(node));
  CHECK_FALSE(game.maneuvers.find(node)->execution);
  CHECK(game.maneuvers.find(node)->delivered_delta_v == Vec2d{});
}

TEST_CASE("Burn progress measures remaining-to-target regardless of thrust direction") {
  // delivered is derived as planned minus the remaining velocity to the target orbit at
  // the scheduled UT, so progress is defined relative to the target. An off-axis burn
  // still reports delivered == planned - remaining exactly.
  std::vector<world::BodyConfig> bodies{{"Hamswell", 3.0e6, 9.8, 86400, {}}};
  world::Universe universe({.bodies = bodies, .resources = aligned_resources()});
  // Rotate the craft a quarter turn so its straight burn is not along the planned vector.
  const auto craft =
      universe.add_craft(aligned_burn_craft(std::numbers::pi / 2), aligned_part_types());
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  ManeuverPlanner planner;
  const auto id = planner.add(craft, *site);
  REQUIRE(set_components(planner, id, {20, 0}));
  const auto planned = planner.find(id)->planned_delta_v;
  const auto target_velocity = site->state.velocity + planned;

  submit_command(universe, craft, world::SetThrottle{1.0});
  const auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);
  const auto tick = UniverseTickAccess::tick(universe, 0.2);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick.blocked.has_value());

  const auto after = universe.sample_live_craft(craft);
  REQUIRE(after);
  REQUIRE(planner.find(id)->execution);
  // Remaining is target velocity minus the craft's current state coasted to the site.
  const orbit::OrbitState current{after->ut_sec, after->state, after->output_origin_id};
  const auto at_ref = orbit::sample_conic(universe.orbital_origins(), current, site->ut_sec);
  const auto remaining = target_velocity - at_ref.state.velocity;
  CHECK(planner.find(id)->remaining_delta_v().approx(remaining, 1e-6, 1e-9));
  CHECK(planner.find(id)->delivered_delta_v.approx(planned - remaining, 1e-6, 1e-9));
  // Thrust was off-axis, so delivered is not parallel to the planned vector: part of it
  // went into a direction the plan never asked for.
  const auto planned_dir = planned / planned.length();
  const auto delivered = planner.find(id)->delivered_delta_v;
  REQUIRE(delivered.length() > 1e-3);
  CHECK(std::abs(delivered.cross(planned_dir)) > 1e-3);
}

TEST_CASE("An executing burn holds the chain steady and Done rebases from the actual orbit") {
  using namespace flop::platform;
  using namespace flop::view;
  auto scene = flop::test::orbital_scene();
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  const double now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 120));

  ManeuverPlanner planner;
  ManeuverMap map{craft};
  const auto start = verified_maneuver_site(universe, craft, now);
  const auto next = verified_maneuver_site(universe, craft, now + 60);
  const auto last = verified_maneuver_site(universe, craft, now + 120);
  REQUIRE(start);
  REQUIRE(next);
  REQUIRE(last);
  const auto a = planner.add(craft, *start);
  const auto b = planner.add(craft, *next);
  const auto c = planner.add(craft, *last);
  REQUIRE(set_components(planner, a, {100, 15}));
  REQUIRE(set_components(planner, b, {40, 0}));
  REQUIRE(set_components(planner, c, {80, 20}));
  const auto b_delta_v = planner.find(b)->planned_delta_v;
  const auto c_delta_v = planner.find(c)->planned_delta_v;
  planner.update_plans(universe);
  const auto original = map.update_preview(planner, universe);
  REQUIRE_FALSE(original.empty());
  REQUIRE(original.front().seed);
  const auto planned_exit = *original.front().seed;
  const auto planned_b = planner.find(b)->site.state;
  const auto planned_c = planner.find(c)->site.state;

  submit_command(universe, craft, world::SetThrottle{0.5});
  for (int i = 0; i < 2; ++i) {
    const auto burns = planner.prepare_burns(universe);
    const auto tick = UniverseTickAccess::tick(universe, 0.1);
    REQUIRE_FALSE(tick.blocked);
    planner.record_burns(burns, universe, tick.blocked.has_value());
    planner.update_plans(universe);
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
  const auto camera = make_map_camera(universe, craft, size);
  PresentedMap presented{viewport, size, {size, 1}, {}};
  presented.subject = craft;
  REQUIRE(map.route(KeyInput{InputKey::n, true}, &presented, {}, true, planner.input(), universe));
  auto frame = build_map_view({universe, craft, camera, size});
  map.draw(frame, viewport, camera, planner, universe, {}, true);
  presented.maneuver = std::move(frame.maneuver);
  REQUIRE(presented.maneuver.editor);
  const auto &controls = presented.maneuver.editor->controls;
  const auto done = std::ranges::find(controls, ManeuverField::done, &ManeuverEditorControl::field);
  REQUIRE(done != controls.end());
  const Vec2d point{done->rect.x + 4.0, done->rect.y + 4.0};
  REQUIRE(map.route(
      PointerEdge{PointerButton::left, point, true},
      &presented,
      point,
      true,
      planner.input(),
      universe
  ));
  REQUIRE(map.route(
      PointerEdge{PointerButton::left, point, false},
      &presented,
      point,
      true,
      planner.input(),
      universe
  ));
  // Finishing is a planner request. Routing does not change craft state.
  REQUIRE(planner.find(a));
  planner.update_plans(universe);
  CHECK_FALSE(planner.find(a));
  REQUIRE(planner.find(missed));
  CHECK(planner.missed_at_handoff(*planner.find(missed)));
  const auto *completed = planner.last_burn(craft);
  REQUIRE(completed);
  CHECK(
      completed->actual_exit ==
      orbit::OrbitState{actual->ut_sec, actual->state, actual->output_origin_id}
  );

  planner.update_plans(universe);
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
      orbit::sample_conic(universe.orbital_origins(), *rebased.front().seed, last->ut_sec).state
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
  // A non-torquing craft already pointed prograde burns straight, so the planner can
  // observe the burn to completion from committed state without steering transients.
  std::vector<world::BodyConfig> bodies{{"Hamswell", 3.0e6, 9.8, 86400, {}}};
  world::Universe universe({.bodies = bodies, .resources = aligned_resources()});
  const auto craft = universe.add_craft(aligned_burn_craft(), aligned_part_types());
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  ManeuverPlanner planner;
  const auto id = planner.add(craft, *site);
  REQUIRE(set_components(planner, id, {10, 0}));

  submit_command(universe, craft, world::SetThrottle{1.0});
  for (int step = 0; step < 400 && planner.find(id) && !planner.find(id)->burn_satisfied();
       ++step) {
    const auto burns = planner.prepare_burns(universe);
    const auto tick = UniverseTickAccess::tick(universe, 0.1);
    REQUIRE_FALSE(tick.blocked);
    planner.record_burns(burns, universe, tick.blocked.has_value());
  }
  REQUIRE(planner.find(id));
  REQUIRE(planner.find(id)->burn_satisfied());
  REQUIRE(planner.find(id)->execution);

  // Cut thrust, then confirm handoff waits for the quiet settle window to elapse.
  submit_command(universe, craft, world::SetThrottle{0});
  auto burns = planner.prepare_burns(universe);
  auto tick = UniverseTickAccess::tick(universe, 0.1);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick.blocked.has_value());
  REQUIRE(planner.find(id));
  burns = planner.prepare_burns(universe);
  tick = UniverseTickAccess::tick(universe, 0.2);
  REQUIRE_FALSE(tick.blocked);
  planner.record_burns(burns, universe, tick.blocked.has_value());
  CHECK_FALSE(planner.find(id));
  REQUIRE(planner.last_burn(craft));
  CHECK(planner.last_burn(craft)->actual_exit.epoch == universe.ut_sec());
}

TEST_CASE("A burn completes after thrust goes quiet at controllable warp") {
  Game game;
  game.scene.universe = std::make_unique<world::Universe>(world::UniverseConfig{
      .bodies = {{"Hamswell", 3.0e6, 9.8, 86400, {}}}, .resources = aligned_resources()
  });
  auto &universe = *game.scene.universe;
  auto config = aligned_burn_craft();
  auto &plugins = config.parts.front().plugins;
  auto &engine_plugins = config.parts.back().plugins;
  plugins.insert(
      plugins.end(),
      std::make_move_iterator(engine_plugins.begin()),
      std::make_move_iterator(engine_plugins.end())
  );
  config.parts.pop_back();
  const std::vector<physics::PartColliders> colliders{
      {.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}
  };
  auto types = aligned_part_types();
  for (auto &type : types)
    if (type.type_id == config.parts.front().type_id) type.colliders = colliders.front();
  const auto craft = universe.add_craft(std::move(config), std::move(types));
  UniversePhysicsAccess::enable(universe, craft, craft, colliders, {8, 6, 1, 1}, {100, 10}, 4);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  const auto node = game.maneuvers.add(craft, *site);
  REQUIRE(set_components(game.maneuvers, node, {1, 0}));
  const auto session = universe.open_control(craft).value();
  universe.submit(world::StepWarp{4});
  universe.control(session)->submit(world::SetThrottle{0.5});

  // Adjust manual throttle based on the previous committed progress, as a pilot can do.
  double throttle = 0.5;
  for (int step = 0;
       step < 100 && game.maneuvers.find(node) && !game.maneuvers.find(node)->burn_satisfied();
       ++step) {
    const auto before = game.maneuvers.find(node)->delivered_delta_v;
    const auto update = game.advance(world::NOMINAL_STEP_SEC, false);
    REQUIRE_FALSE(update.blocked);
    REQUIRE(update.completed_steps == 1);
    REQUIRE(universe.warp().warp == 20);
    REQUIRE_FALSE(universe.warp().rails_only);
    REQUIRE(game.maneuvers.find(node));
    const auto *burn = game.maneuvers.find(node);
    const double delivered = (burn->delivered_delta_v - before).length();
    if (delivered > 1e-6 && !burn->burn_satisfied()) {
      throttle = std::clamp(throttle * burn->remaining_delta_v().length() / delivered, 0.0, 1.0);
      universe.control(session)->submit(world::SetThrottle{throttle});
    }
  }
  REQUIRE(game.maneuvers.find(node));
  REQUIRE(game.maneuvers.find(node)->execution);
  REQUIRE(game.maneuvers.find(node)->burn_satisfied());
  CHECK_FALSE(game.maneuvers.last_burn(craft));
  CHECK(universe.craft(craft).control().throttle() > 0);
  const double cutoff_ut = universe.ut_sec();
  universe.control(session)->submit(world::SetThrottle{0});
  const auto update = game.advance(world::NOMINAL_STEP_SEC, false);
  REQUIRE_FALSE(update.blocked);
  REQUIRE(update.completed_steps == 1);
  CHECK(universe.ut_sec() - cutoff_ut == Catch::Approx(20 * world::NOMINAL_STEP_SEC));
  CHECK_FALSE(game.maneuvers.find(node));
  CHECK(universe.craft(craft).control().throttle() == 0);
  REQUIRE(game.maneuvers.last_burn(craft));
  CHECK(game.maneuvers.last_burn(craft)->actual_exit.epoch == universe.ut_sec());
}

TEST_CASE("Map maneuver hold follows the remaining burn vector while throttle stays manual") {
  using craft::AutoSteerMode;
  auto scene = flop::test::orbital_scene();
  auto &universe = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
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
  REQUIRE(set_components(planner, first, {60, -12}));
  const auto direction = planner.steering_direction(craft, universe);
  REQUIRE(direction);
  const auto hud = view::build_map_hud(universe, id, 0.0, direction);
  REQUIRE(hud.auto_steer);
  REQUIRE(hud.auto_steer->maneuver);
  CHECK(hud.auto_steer->maneuver->approx({direction->x, -direction->y}));
  submit_command(
      universe,
      id,
      world::SelectAutoSteerHold{
          AutoSteerMode::maneuver, std::atan2(direction->y, direction->x) - std::numbers::pi / 2
      }
  );
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
  apply_guidance(universe, planner);
  CHECK(command->auto_steer_mode() == AutoSteerMode::maneuver);
  CHECK(Vec2d{0, 1}.rotate(command->auto_steer_target_rad()).approx(*direction));

  const auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);

  // Deliver part of the burn through real physics, then confirm the hold tracks the
  // remaining vector observed from committed state.
  craft.control().set_throttle(1.0);
  bool partial = false;
  for (int step = 0; step < 50; ++step) {
    const auto stepped = planner.prepare_burns(universe);
    const auto tick = UniverseTickAccess::tick(universe, 0.02);
    REQUIRE_FALSE(tick.blocked);
    planner.record_burns(stepped, universe, tick.blocked.has_value());
    if (!planner.find(first)) break;
    if (planner.find(first)->delivered_delta_v != Vec2d{} &&
        !planner.find(first)->burn_satisfied()) {
      partial = true;
      break;
    }
  }
  REQUIRE(partial);
  REQUIRE(planner.find(first));
  const auto remaining = planner.find(first)->remaining_delta_v();
  REQUIRE(remaining.length() > 0);
  apply_guidance(universe, planner);
  CHECK(command->auto_steer_mode() == AutoSteerMode::maneuver);
  CHECK(
      Vec2d{0, 1}
          .rotate(command->auto_steer_target_rad())
          .approx(remaining / remaining.length(), 1e-6, 1e-9)
  );

  // Finishing clears guidance only: autosteer holds its current target in maneuver mode and
  // guidance never touched throttle.
  const auto held_target = command->auto_steer_target_rad();
  craft.control().set_throttle(0.25);
  REQUIRE(planner.finish_burn(first, universe));
  apply_guidance(universe, planner);
  CHECK_FALSE(planner.steering_direction(craft, universe));
  CHECK(command->auto_steer_mode() == AutoSteerMode::maneuver);
  CHECK(command->auto_steer_target_rad() == held_target);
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

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto now = universe.ut_sec();
  REQUIRE(universe.sample_live_craft(craft));
  const auto frame = universe.sample_live_craft(craft)->output_origin_id;
  MapTrajectory trajectory;
  (void)trajectory.update(universe, craft);
  REQUIRE(request_maneuver_coverage(universe, craft, universe.ut_sec() + 120));
  REQUIRE(verified_maneuver_site(universe, craft, now + 10));
  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.subject = craft;
  const MapLabelId label = OrbitMarkerId{craft, frame, OrbitMarkerKind::periapsis, now};
  map.labels.push_back({label, {45, 45, 10, 10}, {}});
  map.maneuver.labels.push_back({label, now});
  map.maneuver.arcs.push_back({frame, frame, {{{40, 50}, now + 5}, {{60, 50}, now + 15}}});

  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  const auto press = [&](Vec2d point) {
    const bool handled =
        editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner.input(), universe);
    planner.update_plans(universe);
    return handled;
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

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto now = universe.ut_sec();
  const auto site = verified_maneuver_site(universe, craft, now);
  REQUIRE(site);
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));

  ManeuverMap editor{craft};
  ManeuverPlanner planner;
  const auto first = planner.add(craft, *site);
  REQUIRE(set_components(planner, first, {100, 0}));
  planner.update_plans(universe);
  const auto previews = editor.update_preview(planner, universe);
  REQUIRE_FALSE(previews.empty());
  const auto seed = previews.front().seed;
  REQUIRE(seed);
  const auto source = previews.front().maneuver_source;
  REQUIRE(source);

  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.subject = craft;
  const MapArcPick live{
      site->origin_id, site->origin_id, {{{40, 50}, now + 30}, {{60, 50}, now + 50}}
  };
  auto predicted = live;
  predicted.maneuver_source = source;
  map.maneuver.arcs = {live};
  const auto press = [&](Vec2d point) {
    const bool handled =
        editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner.input(), universe);
    planner.update_plans(universe);
    return handled;
  };
  REQUIRE(press({50, 50}));
  REQUIRE(planner.nodes().size() == 1);
  REQUIRE(press({50, 50})); // Leave earliest-node editing.

  map.maneuver.arcs.push_back(predicted);
  SECTION("Picking overlapping arcs uses the eligible predicted arc") {
    REQUIRE(press({50, 50}));
  }
  SECTION("A forecast label can take priority over a nearby arc") {
    OrbitMarkerId marker{craft, site->origin_id, OrbitMarkerKind::periapsis, now + 40};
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
  const auto expected = orbit::sample_conic(universe.orbital_origins(), *seed, second.ut_sec);
  CHECK(second.state.approx(expected.state));
  const auto live_site = verified_maneuver_site(universe, craft, second.ut_sec);
  REQUIRE(live_site);
  CHECK_FALSE(second.state.velocity.approx(live_site->state.velocity));
}

TEST_CASE("Predicted maneuver times can move along their incoming forecast") {
  using namespace flop::platform;
  using namespace flop::view;
  using enum ManeuverField;

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const double now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));
  const auto initial = verified_maneuver_site(universe, craft, now);
  const auto original = verified_maneuver_site(universe, craft, now + 60);
  REQUIRE(initial);
  REQUIRE(original);

  ManeuverPlanner planner;
  const auto first = planner.add(craft, *initial);
  REQUIRE(set_components(planner, first, {100, 0}));
  const auto second = planner.add(craft, *original);
  ManeuverMap editor{craft};
  constexpr Viewport size{960, 640};
  const auto viewport = MapViewport::full(size, size);
  const auto camera = make_map_camera(universe, craft, size);
  PresentedMap map{viewport, size, {size, 1}, {}};
  map.subject = craft;
  map.maneuver.grips.push_back({second, original->origin_id, {50, 50}, {}, 0, 5});
  const auto route = [&](const InputEvent &event, std::optional<Vec2d> point, bool pane = true) {
    return editor.route(event, &map, point, true, planner.input(), universe, pane);
  };
  REQUIRE(route(KeyInput{InputKey::n, true}, Vec2d{50, 50}));

  const auto publish = [&] {
    planner.update_plans(universe);
    const auto preview = editor.update_preview(planner, universe);
    auto frame = build_map_view(
        {universe,
         craft,
         camera,
         size,
         {},
         {},
         {},
         {},
         &viewport,
         preview,
         {},
         editor.time_edit_paths()}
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
        initial->origin_id
    };
    const double mu = universe.orbital_origins().origin(seed.origin_id).gravitational_parameter;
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
        {original->origin_id,
         original->origin_id,
         {{{50, 50}, now + 60}, {{90, 50}, now + 80}},
         0,
         {},
         {},
         incoming}
    };
    map.maneuver.grips = {{second, original->origin_id, {50, 50}, {}, 0, 5}};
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
      initial->origin_id
  };
  CHECK(
      site.state.approx(orbit::sample_conic(universe.orbital_origins(), seed, site.ut_sec).state)
  );
}

TEST_CASE("A stationary displacement keeps changing maneuver delta-v in real time") {
  using namespace flop::platform;
  using namespace flop::view;

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);

  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  const auto node = planner.add(craft, *site);
  REQUIRE(set_components(planner, node, {0, 10}));
  const auto *vehicle = universe.find_craft(craft);
  REQUIRE(vehicle);
  const auto original_direction = planner.steering_direction(*vehicle, universe);
  REQUIRE(original_direction);
  constexpr Viewport viewport{120, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.subject = craft;
  map.maneuver.grips.push_back({node, site->origin_id, {50, 50}, {1, 0}, 1, 8});

  REQUIRE(editor.route(
      PointerEdge{PointerButton::left, {50, 50}, true},
      &map,
      Vec2d{50, 50},
      true,
      planner.input(),
      universe
  ));
  REQUIRE(editor.route(
      PointerMotion{{60, 50}, {10, 0}}, &map, Vec2d{60, 50}, true, planner.input(), universe
  ));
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

  REQUIRE(editor.route(
      PointerMotion{{50, 50}, {-10, 0}}, &map, Vec2d{50, 50}, true, planner.input(), universe
  ));
  editor.advance_drag(2.0);
  REQUIRE(editor.route(
      PointerEdge{PointerButton::left, {50, 50}, false},
      &map,
      Vec2d{50, 50},
      true,
      planner.input(),
      universe
  ));
  CHECK(planner.find(node)->components().approx({0, 10}));
  planner.update_plans(universe);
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
  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);
  ManeuverNode node{1, craft, *site, {}, {}};
  REQUIRE(node.set_components({20, 0}));

  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 60).blocked);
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

TEST_CASE("A focused maneuver retains grips when its orbit is too small to pick") {
  using namespace flop::platform;
  using namespace flop::view;

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  MapTrajectory trajectory;
  (void)trajectory.update(universe, craft);
  REQUIRE(request_maneuver_coverage(universe, craft, universe.ut_sec() + 120));
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec() + 10);
  REQUIRE(site);

  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  planner.add(craft, *site);
  constexpr Viewport drawable{640, 480};
  const auto viewport = MapViewport::full(drawable, drawable);
  PresentedMap map{viewport, drawable, {drawable, 1}, {}};
  map.subject = craft;
  REQUIRE(
      editor.route(KeyInput{InputKey::n, true}, &map, std::nullopt, true, planner.input(), universe)
  );

  auto camera = make_map_camera(universe, craft, drawable);
  camera.lens_span_meters *= 1e6;
  auto snapshot = build_map_view({universe, craft, camera, drawable});
  REQUIRE(snapshot.maneuver.arcs.empty());
  editor.draw(snapshot, viewport, camera, planner, universe, {});
  CHECK(snapshot.maneuver.grips.size() == 5);
  REQUIRE_FALSE(snapshot.draw.maneuver_shapes.empty());
}

TEST_CASE("Periodic hover and labels pick a verified UT on the next pass") {
  using namespace flop::platform;
  using namespace flop::view;

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto start = universe.ut_sec();
  const auto seed = universe.craft(craft).orbit_state();
  const auto mu = universe.orbital_origins().origin(seed.origin_id).gravitational_parameter;
  const double period = orbit::geometry(mu, seed).period;
  REQUIRE(period > 20);
  REQUIRE(request_maneuver_coverage(universe, craft, start + period));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 20).blocked);
  const auto now = universe.ut_sec();

  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  constexpr Viewport viewport{100, 100};
  PresentedMap map{MapViewport::full(viewport, viewport), viewport, {viewport, 1}, {}};
  map.subject = craft;
  map.maneuver.arcs.push_back(
      {seed.origin_id,
       seed.origin_id,
       {{{40, 50}, start + 5}, {{60, 50}, start + 15}},
       seed.epoch,
       craft_trajectory_color,
       period}
  );
  const auto press = [&](Vec2d point) {
    const bool handled =
        editor.route(KeyInput{InputKey::n, true}, &map, point, true, planner.input(), universe);
    planner.update_plans(universe);
    return handled;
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
      OrbitMarkerId{craft, seed.origin_id, OrbitMarkerKind::periapsis, seed.epoch};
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

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  MapTrajectory trajectory;
  (void)trajectory.update(universe, craft);
  REQUIRE(request_maneuver_coverage(universe, craft, universe.ut_sec() + 120));

  ManeuverPlanner planner;
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec() + 120);
  REQUIRE(site);
  const auto node = planner.add(craft, *site);
  ManeuverMap editor{craft};
  InputRouter router;
  constexpr Viewport drawable{800, 600};
  const auto viewport = MapViewport::full(drawable, drawable);
  const auto camera = make_map_camera(universe, craft, drawable);
  PresentedMap map{viewport, drawable, {drawable, 1}, {}};
  map.subject = craft;
  auto pilot = craft;

  const auto route = [&](std::initializer_list<InputEvent> events) {
    return router.route(
        {events.begin(), events.size()},
        {.active = ViewMode::map,
         .logical = drawable,
         .drawable = drawable,
         .presented_map = &map,
         .maneuver_map = &editor,
         .maneuvers = planner.input(),
         .universe = &universe,
         .pilot = pilot}
    );
  };
  const auto publish_editor = [&](bool show = true) {
    planner.update_plans(universe);
    (void)editor.update_preview(planner, universe);
    auto snapshot = build_map_view({universe, craft, camera, drawable});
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
  SECTION("Changing pilot cancels typed input even without an event") {
    REQUIRE(editor.typing());
    pilot = world::CraftId::invalid;
    (void)route({});
    CHECK_FALSE(editor.typing());
    publish_editor();
    CHECK_FALSE(map.maneuver.editor);
    REQUIRE(planner.find(node));
    CHECK(planner.find(node)->components() == Vec2d{});
  }
  SECTION("A newer edit from another screen wins over unfinished text") {
    (void)route({TextInput{"42"}});
    auto other = *planner.find(node);
    REQUIRE(other.set_components({7, 0}));
    planner.input().requests.edit(other);
    publish_editor();
    REQUIRE(editor.typing());
    (void)route({KeyInput{InputKey::enter, true}});
    publish_editor();
    CHECK_FALSE(editor.typing());
    CHECK(planner.find(node)->components().approx({7, 0}));
    const auto &labels = map.maneuver.editor->labels;
    CHECK(
        std::ranges::find(labels, "Maneuver changed. Edit again", &ManeuverEditorLabel::text) !=
        labels.end()
    );
  }
  SECTION("The pilot can edit the selected maneuver") {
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
    CHECK(planner.find(node)->components() == Vec2d{});
    planner.update_plans(universe);
    CHECK(planner.find(node)->components().approx({-12.51, 0}));

    click(delta_v_step, 1);
    const auto cursor = control_at(prograde, 0);
    const auto scroll = route(
        {PointerWheel{cursor, 0.5},
         PointerWheel{cursor, 0.5},
         PointerWheel{cursor, 1},
         PointerWheel{cursor, -1}}
    );
    CHECK(scroll.camera.empty());
    CHECK(planner.find(node)->components().approx({-12.51, 0}));
    publish_editor();
    CHECK(planner.find(node)->components().approx({-7.51, 0}));
    REQUIRE(map.maneuver.editor);
    const auto &controls = map.maneuver.editor->controls;
    const auto radial_value = std::ranges::find_if(controls, [](const auto &control) {
      return control.field == radial && control.step == 0;
    });
    REQUIRE(radial_value != controls.end());
    CHECK(planner.find(node)->site.ut_sec == site->ut_sec);

    click(time, 1);
    publish_editor();
    CHECK(planner.find(node)->site.ut_sec == site->ut_sec + 10);
    CHECK(planner.find(node)->delivered_delta_v == Vec2d{});
    CHECK(planner.find(node)->components().approx({-7.51, 0}));

    click(time, 0);
    (void)route({TextInput{"-10"}, KeyInput{InputKey::enter, true}});
    REQUIRE(editor.typing());
    const auto escape = route({KeyInput{InputKey::escape, true}});
    CHECK_FALSE(escape.toggle_pause);
    CHECK_FALSE(editor.typing());
    CHECK(planner.find(node)->site.ut_sec == site->ut_sec + 10);

    publish_editor(false);
    CHECK_FALSE(map.maneuver.editor);
    publish_editor();
    (void)route({PointerWheel{control_at(prograde, 0), 1}});
    click(erase, 0);
    CHECK(planner.find(node));
    publish_editor();
    CHECK(planner.nodes().empty());
    CHECK_FALSE(map.maneuver.editor);
  }
}

TEST_CASE("A hyperbolic maneuver preview reaches the SOI beyond one hour") {
  using namespace flop::view;
  flop::world::Universe universe(flop::test::flyby_system());
  const auto craft = flop::test::flyby_probe(universe);
  const auto site = verified_maneuver_site(universe, craft, universe.ut_sec());
  REQUIRE(site);

  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  const auto id = planner.add(craft, *site);
  REQUIRE(set_components(planner, id, {4000, 0}));
  planner.update_plans(universe);
  const auto paths = editor.update_preview(planner, universe);
  REQUIRE_FALSE(paths.empty());
  const auto &departure = paths.front();
  REQUIRE(departure.origin_id == site->origin_id);
  CHECK_FALSE(departure.closed);
  const auto capture =
      std::ranges::find(departure.markers, OrbitMarkerKind::soi_capture, &TrajectoryMarker::kind);
  REQUIRE(capture != departure.markers.end());
  CHECK(capture->sample.ut_sec == departure.samples.back().ut_sec);
  CHECK(capture->sample.ut_sec > site->ut_sec + 3600);

  const auto escape = std::ranges::find_if(paths, [&](const auto &path) {
    return path.origin_id == site->origin_id &&
           std::ranges::find(path.markers, OrbitMarkerKind::soi_escape, &TrajectoryMarker::kind) !=
               path.markers.end();
  });
  REQUIRE(escape != paths.end());
  CHECK(escape + 1 == paths.end());
  const auto radius = universe.orbital_origins().origin(site->origin_id).sphere_of_influence_radius;
  CHECK(std::abs(escape->samples.back().position_meters.length() - radius) < 1.0);

  constexpr Viewport viewport{960, 640};
  auto camera = make_map_camera(universe, craft, viewport);
  const auto frame =
      build_map_view({universe, craft, camera, viewport, {}, {}, {}, {}, nullptr, paths});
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
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 5, 86400, world::BodyOrbitConfig{"Sun", 2e9, 0, 0, 0, 0}}
       }}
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
  REQUIRE(request_maneuver_coverage(universe, craft, 0));
  const auto site = verified_maneuver_site(universe, craft, 0);
  REQUIRE(site);

  ManeuverPlanner planner;
  const auto node = planner.add(craft, *site);
  REQUIRE(set_components(planner, node, {55 - speed, 0}));
  ManeuverMap map{craft};
  planner.update_plans(universe);
  const auto paths = map.update_preview(planner, universe);
  REQUIRE(paths.size() >= 2);
  CHECK(paths.front().origin_id == universe.origin_id("Planet"));
  CHECK(paths[1].origin_id == universe.origin_id("Sun"));
  CHECK(paths.front().samples.back().ut_sec == paths[1].samples.front().ut_sec);
  CHECK(paths[1].samples.back().ut_sec > paths[1].samples.front().ut_sec);
  REQUIRE(paths.front().maneuver_source);
  CHECK(paths.front().maneuver_source->node == node);
  CHECK(paths[1].maneuver_source == paths.front().maneuver_source);
}

TEST_CASE("A later maneuver keeps its verified site beyond the visible pass") {
  using namespace flop::view;
  world::Universe universe({.bodies = {{"Root", 1000, 100, 86400, {}}}});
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
  const auto first = verified_maneuver_site(universe, craft, 0);
  REQUIRE(first);
  const double later_ut = 3.25 * period;
  REQUIRE(request_maneuver_coverage(universe, craft, later_ut));
  const auto second = verified_maneuver_site(universe, craft, later_ut);
  REQUIRE(second);

  ManeuverPlanner planner;
  const auto first_id = planner.add(craft, *first);
  const auto second_id = planner.add(craft, *second);
  ManeuverMap map{craft};
  planner.update_plans(universe);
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
  world::Universe world(test::orbital_system());
  const auto craft = add_bound_probe(world);
  MapTrajectory live;
  const auto live_paths = live.update(world, craft);
  REQUIRE(request_maneuver_coverage(world, craft, world.ut_sec() + 180));

  ManeuverPlanner planner;
  std::array<ManeuverId, 3> ids;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto site = verified_maneuver_site(world, craft, world.ut_sec() + 60 * (i + 1));
    REQUIRE(site);
    ids[i] = planner.add(craft, *site);
    REQUIRE(set_components(planner, ids[i], {100, 10}));
  }

  ManeuverMap map{craft};
  planner.update_plans(world);
  auto paths = map.update_preview(planner, world);
  const auto &origins = world.orbital_origins();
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
          orbit::sample_conic(origins, *path->seed, next->site.ut_sec)
              .state.approx(next->site.state)
      );
    }
  }
  constexpr Viewport viewport{960, 640};
  const auto camera = make_map_camera(world, craft, viewport);
  const auto &last_path = paths.back();
  const auto &last_sample = last_path.samples.back();
  OrbitMarkerId approach_id{
      craft, last_path.origin_id, OrbitMarkerKind::encounter, last_sample.ut_sec
  };
  approach_id.maneuver_source = last_path.maneuver_source;
  const std::array approaches{MapEncounter{
      approach_id,
      last_sample.position_meters,
      last_sample.position_meters,
      0,
      last_sample.ut_sec,
      {last_path.samples.front().ut_sec, last_sample.ut_sec}
  }};
  const auto frame = build_map_view(
      {world, craft, camera, viewport, live_paths, {}, {}, {}, nullptr, paths, approaches}
  );
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto arc = std::ranges::find_if(frame.maneuver.arcs, [&](const auto &arc) {
      return arc.maneuver_source && arc.maneuver_source->node == ids[i];
    });
    REQUIRE(arc != frame.maneuver.arcs.end());
  }
  REQUIRE(frame.draw.approach_connectors.size() == 1);

  const auto old_second_site = planner.find(ids[1])->site.state;
  const auto old_third_site = planner.find(ids[2])->site.state;
  const auto third_delta_v = planner.find(ids[2])->planned_delta_v;
  REQUIRE(set_components(planner, ids[0], {200, 0}));
  planner.update_plans(world);
  (void)map.update_preview(planner, world);
  CHECK_FALSE(planner.find(ids[1])->site.state.approx(old_second_site));
  CHECK_FALSE(planner.find(ids[2])->site.state.approx(old_third_site));
  CHECK(planner.find(ids[2])->planned_delta_v == third_delta_v);
}
TEST_CASE("Maneuver context menus use the captured trajectory point or node") {
  using namespace flop::platform;
  using namespace flop::view;

  world::Universe universe(test::orbital_system());
  const auto craft = add_bound_probe(universe);
  const auto now = universe.ut_sec();
  REQUIRE(request_maneuver_coverage(universe, craft, now + 100));
  const auto early = verified_maneuver_site(universe, craft, now + 20);
  REQUIRE(early);

  constexpr Viewport size{640, 400};
  PresentedMap map{MapViewport::full(size, size), size, {size, 1}, {}};
  map.subject = craft;
  map.maneuver.arcs = {
      {early->origin_id, early->origin_id, {{{100, 120}, now + 30}, {{140, 120}, now + 50}}}
  };
  ManeuverPlanner planner;
  ManeuverMap editor{craft};
  InputRouter router;
  InputRouteContext context{
      .active = ViewMode::map,
      .logical = size,
      .drawable = size,
      .presented_map = &map,
      .maneuver_map = &editor,
      .maneuvers = planner.input(),
      .universe = &universe,
      .pilot = craft
  };
  const auto input = [&](std::initializer_list<InputEvent> events) {
    return router.route({events.begin(), events.size()}, context);
  };
  const PointerEdge open{PointerButton::right, {120, 120}, true};
  const KeyInput select{InputKey::n, true};

  SECTION("Only the assigned pilot can place a maneuver or use an open menu") {
    REQUIRE(input({open}).context_menu);
    for (auto other : {world::CraftId::invalid, world::CraftId{12345}}) {
      context.pilot = other;
      CHECK_FALSE(input({select}).context_menu);
      CHECK_FALSE(input({open}).context_menu);
      (void)input({select});
      planner.update_plans(universe);
      CHECK(planner.nodes().empty());
    }
  }
  SECTION("Inspecting an uncovered point uses a local prediction") {
    const auto revision = universe.craft(craft).forecast().forecast_revision;
    for (auto &point : map.maneuver.arcs.front().points)
      point.ut += 120;
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    REQUIRE(menu.context_menu->rows.front().enabled);
    CHECK(planner.nodes().empty());
    CHECK(universe.craft(craft).forecast().forecast_revision == revision);
    (void)input({select});
    CHECK(planner.nodes().empty());
    CHECK(universe.craft(craft).forecast().forecast_revision == revision);
    planner.update_plans(universe);
    REQUIRE(planner.nodes().size() == 1);
    CHECK(planner.nodes().front().site.ut_sec == now + 160);
    CHECK(verified_maneuver_site(universe, craft, now + 160));
  }

  SECTION("The hover shortcut adds a maneuver at the same trajectory point") {
    const auto added = input({PointerMotion{open.pixels, {}}, select});
    CHECK_FALSE(added.context_menu);
    CHECK(planner.nodes().empty());
    planner.update_plans(universe);
    REQUIRE(planner.nodes().size() == 1);
    CHECK(planner.nodes().front().site.ut_sec == now + 40);
  }

  SECTION("Keyboard activation uses the picked UT even after the pointer moves") {
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    CHECK(menu.context_menu->rows.front().enabled);
    CHECK_FALSE(input({PointerMotion{{420, 300}, {}}, select}).context_menu);
    CHECK(planner.nodes().empty());
    planner.update_plans(universe);
    REQUIRE(planner.nodes().size() == 1);
    CHECK(planner.nodes().front().site.ut_sec == now + 40);
  }

  SECTION("A click edits the exact existing node without adding another") {
    const auto other = planner.add(craft, *early);
    const auto later = verified_maneuver_site(universe, craft, now + 60);
    REQUIRE(later);
    const auto wanted = planner.add(craft, *later);
    map.maneuver.grips = {
        {other, early->origin_id, {420, 100}, {}, 0, 5},
        {wanted, later->origin_id, {120, 120}, {}, 0, 5}
    };
    const auto menu = input({open});
    REQUIRE(menu.context_menu);
    CHECK(menu.context_menu->rows.front().enabled);
    const auto edited = input(
        {PointerEdge{PointerButton::left, {130, 130}, true},
         PointerEdge{PointerButton::left, {130, 130}, false}}
    );
    CHECK_FALSE(edited.context_menu);
    REQUIRE(planner.nodes().size() == 2);
    view::CameraState camera{craft};
    auto frame = build_map_view({universe, craft, camera, size});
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
    CHECK_FALSE(menu.context_menu->rows.front().enabled);
    CHECK(planner.nodes().empty());
  }
}

TEST_CASE(
    "piloting A while editing B gives identical flight and plans at every presentation cadence"
) {
  using namespace flop::view;
  const auto run = [](int builds) {
    Game game;
    game.scene = flop::test::orbital_scene();
    auto &universe = *game.scene.universe;
    const auto a = game.scene.craft.front();
    const auto b = universe.add_craft(
        {"Observer",
         craft::CraftOrbitState{"Hamswell", {{3400000, 0}, {0, 5000}}, 0},
         {},
         {{"Pod",
           "pod",
           "Pod",
           {},
           0,
           {},
           {{"CommandPlugin", true, craft::plugin::CommandConfig{true}}}}},
         true},
        {{"Pod", "Pod", 100, true, {}}}
    );
    constexpr Viewport size{960, 640};
    ViewState views;
    views.flight.subject = a;
    views.flight.camera.focus_on(Focus{b});
    views.map.subject = b;
    views.map.camera = make_map_camera(universe, b, size);
    views.map.maneuvers.set_subject(b);
    views.map.presentation.advance(1, true);
    RoutedInput input;
    input.active = ViewMode::map;
    const auto pilot = universe.open_control(a);
    REQUIRE(pilot);
    game.own_control(*pilot);
    submit_command(universe, a, world::SetThrottle{0.2});
    auto &planner = game.maneuvers;
    REQUIRE(request_maneuver_coverage(universe, b, 120));
    const auto first = planner.add(b, verified_maneuver_site(universe, b, 60).value());
    const auto second = planner.add(b, verified_maneuver_site(universe, b, 120).value());
    auto draft = *planner.find(first);
    REQUIRE(draft.set_components({2, 0}));
    draft.requested_time = ManeuverTimeRequest{65, {}};
    REQUIRE(planner.commit_edit(draft));
    CHECK_FALSE(planner.commit_edit(draft));
    const auto draw = [&] {
      const auto screen =
          build_screen(views, input, size, size, 0.01, universe, game.scene.body_visuals, planner);
      REQUIRE(screen.map);
      CHECK(screen.map->ut_sec == universe.ut_sec());
      CHECK_FALSE(screen.flight);
    };
    for (int i = 0; i < builds; ++i)
      draw();
    CHECK(planner.find(first)->site.ut_sec == 60);
    for (int tick = 0; tick < 3; ++tick) {
      universe.control(*pilot)->hold({std::nullopt, 0.005, 0.5});
      const auto update = game.advance(TickScheduler::REAL_TIME_STEP_SEC, false);
      REQUIRE(update.completed_steps == 1);
      for (int i = 0; i < builds; ++i)
        draw();
    }
    CHECK(planner.find(first)->site.ut_sec == 65);
    CHECK(universe.craft(a).control().manual_steering() == 0.5);
    CHECK(universe.craft(b).control().manual_steering() == 0);
    CHECK(universe.craft(b).control().throttle() == 0);
    const auto &node = *planner.find(second);
    return std::tuple{
        universe.ut_sec(),
        universe.sample_live_craft(a)->state,
        universe.sample_live_craft(b)->state,
        universe.craft(a).control().throttle(),
        universe.craft(a).mass_properties().total_mass_kg,
        node.site.state,
        node.delivered_delta_v,
        planner.find(first)->site.ut_sec,
        universe.craft(b).forecast().forecast_revision
    };
  };
  const auto reference = run(0);
  CHECK(run(1) == reference);
  CHECK(run(3) == reference);
}

TEST_CASE("a subject change cancels a maneuver drag and rejects stale presented picks") {
  using namespace flop::view;
  using namespace flop::platform;
  auto scene = flop::test::orbital_scene();
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  const auto b = universe.add_craft(
      {"Other",
       craft::CraftOrbitState{"Hamswell", {{3400000, 0}, {0, 5000}}, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 100, true, {}}}
  );
  ManeuverPlanner planner;
  ManeuverMap editor{b};
  const auto node = planner.add(b, verified_maneuver_site(universe, b, 0).value());
  constexpr Viewport size{800, 600};
  PresentedMap map{MapViewport::full(size, size), size, {size, 1}, {}};
  map.subject = b;
  map.maneuver.grips.push_back({node, universe.origin_id("Hamswell"), {50, 50}, {1, 0}, 1, 6});
  const auto route = [&](InputEvent event) {
    return editor.route(event, &map, Vec2d{50, 50}, true, planner.input(), universe);
  };
  REQUIRE(route(PointerEdge{PointerButton::left, {50, 50}, true}));
  REQUIRE(editor.dragging());
  REQUIRE(route(PointerMotion{{90, 50}, {40, 0}}));
  editor.advance_drag(0.5);
  REQUIRE(editor.draft());
  CHECK(editor.draft()->planned_delta_v.length() > 0);
  editor.set_subject(a);
  CHECK_FALSE(editor.dragging());
  CHECK_FALSE(route(PointerEdge{PointerButton::left, {90, 50}, false}));
  CHECK_FALSE(route(KeyInput{InputKey::n, true}));
  REQUIRE(planner.nodes().size() == 1);
  CHECK(planner.find(node)->craft == b);
  CHECK(planner.find(node)->planned_delta_v == Vec2d{});
}

TEST_CASE("Paused game updates drain maneuver input once and reject stale requests") {
  Game game;
  game.scene = flop::test::orbital_scene();
  auto &world = *game.scene.universe;
  const auto craft = game.scene.craft.front();
  const auto now = world.ut_sec();
  auto &planner = game.maneuvers;
  auto input = planner.input();
  REQUIRE(request_maneuver_coverage(world, craft, now + 120));
  const auto first =
      input.requests.create(craft, verified_maneuver_site(world, craft, now + 60).value(), nullptr);
  CHECK_FALSE(input.plan.find(first));
  CHECK(game.advance(0, true).completed_steps == 0);
  REQUIRE(game.paused);
  REQUIRE(input.plan.find(first));
  auto left = *input.plan.find(first);
  auto right = left;
  REQUIRE(left.set_components({10, 0}));
  REQUIRE(right.set_components({20, 0}));
  const auto ticket = input.requests.edit(left);
  input.requests.edit(right);
  input.requests.erase(right);
  const auto stale_child =
      input.requests.create(craft, verified_maneuver_site(world, craft, now + 120).value(), &right);
  CHECK(input.plan.find(first)->planned_delta_v == Vec2d{});
  CHECK(game.advance(0, false).completed_steps == 0);
  CHECK_FALSE(input.requests.pending_edit(ticket));
  REQUIRE(input.plan.find(first));
  CHECK(input.plan.find(first)->planned_delta_v == left.planned_delta_v);
  CHECK_FALSE(input.plan.find(stale_child));
  const auto revision = input.plan.find(first)->edit_revision;
  CHECK(game.advance(0, false).completed_steps == 0);
  CHECK(input.plan.find(first)->edit_revision == revision);
  input.requests.erase(*input.plan.find(first));
  CHECK_FALSE(input.plan.nodes().empty());
  CHECK(game.advance(0, false).completed_steps == 0);
  CHECK(input.plan.nodes().empty());
  CHECK(world.ut_sec() == now);
}

TEST_CASE("Game keeps detached guidance until the owned session loses its plan") {
  using namespace flop::world;
  Game game;
  game.replace_scene(flop::test::orbital_scene());
  auto &universe = *game.scene.universe;
  const auto id = game.scene.craft.front();
  const auto add_burn = [&] {
    const auto site = verified_maneuver_site(universe, id, universe.ut_sec()).value();
    const auto node = game.maneuvers.add(id, site);
    REQUIRE(set_components(game.maneuvers, node, {10, 2}));
    return node;
  };
  const auto configure = [&](ControlSessionId id) {
    auto *session = universe.control(id);
    session->submit(ToggleAutoSteer{});
    session->submit(SelectAutoSteerHold{craft::AutoSteerMode::maneuver, 0.3});
    session->submit(SetThrottle{0.2});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    session->set_attached(false);
  };
  const auto node = add_burn();
  const auto first = universe.open_control(id).value();
  game.own_control(first);
  game.own_control(first);
  configure(first);
  const auto guided = game.advance(0, false);
  REQUIRE(guided.commands.size() == 1);
  CHECK(guided.commands.front().session == first);
  REQUIRE(
      std::get<SetManeuverGuidance>(std::get<CraftCommand>(guided.commands.front().command))
          .direction
  );

  game.maneuvers.erase(node);
  const auto ended = game.advance(0, false);
  REQUIRE(ended.commands.size() == 1);
  CHECK(ended.commands.front().session == first);
  CHECK(
      std::holds_alternative<EndManeuverGuidance>(
          std::get<CraftCommand>(ended.commands.front().command)
      )
  );
  CHECK(universe.craft(id).control().throttle() == 0.2);
  CHECK(game.advance(0, false).commands.empty());

  universe.close_control(first);
  const auto reopened = universe.open_control(id).value();
  (void)add_burn();
  configure(reopened);
  CHECK(game.advance(0, false).commands.empty());
  game.own_control(reopened);
  const auto reowned = game.advance(0, false);
  REQUIRE(reowned.commands.size() == 1);
  CHECK(reowned.commands.front().session == reopened);
}

TEST_CASE("An unavailable pre-step observation cannot become a burn execution entry") {
  const world::UniverseConfig system{
      .bodies = {{"Hamswell", 3.0e6, 9.8, 86400, {}}},
      .resources = aligned_resources(),
      .initial_ut_sec = 1
  };
  world::Universe universe(system);
  const auto config = aligned_burn_craft();
  const auto craft = universe.add_craft(config, aligned_part_types());
  const auto site = ManeuverSite{0, universe.origin_id("Hamswell"), config.orbit->state};
  ManeuverPlanner planner;
  const auto id = planner.add(craft, site);
  REQUIRE(set_components(planner, id, {10, 0}));

  world::Universe unavailable(system);
  auto invalid = config;
  const double largest = std::numeric_limits<double>::max();
  invalid.orbit->state.position = {largest, largest};
  REQUIRE(unavailable.add_craft(invalid, aligned_part_types()) == craft);
  REQUIRE_THROWS(unavailable.sample_live_craft(craft));
  const auto burns = planner.prepare_burns(unavailable);
  REQUIRE(burns.size() == 1);
  CHECK_FALSE(burns.front().before);

  submit_command(universe, craft, world::SetThrottle{0.5});
  const auto step = universe.step();
  REQUIRE(step.advanced);
  planner.record_burns(burns, universe, step.blocked.has_value());
  CHECK_FALSE(planner.find(id)->execution);
  CHECK(planner.find(id)->delivered_delta_v == Vec2d{});
  const auto valid = planner.prepare_burns(universe);
  REQUIRE(valid.size() == 1);
  REQUIRE(valid.front().before);
  REQUIRE(universe.step().advanced);
  planner.record_burns(valid, universe, false);
  CHECK(planner.find(id)->execution);
}

TEST_CASE("Failed post-step propagation cannot settle a burn using stale evidence") {
  world::Universe universe(
      {.bodies = {{"Hamswell", 3.0e6, 9.8, 86400, {}}}, .resources = aligned_resources()}
  );
  const auto craft = universe.add_craft(aligned_burn_craft(), aligned_part_types());
  ManeuverPlanner planner;
  const auto id = planner.add(craft, verified_maneuver_site(universe, craft, 0).value());
  REQUIRE(set_components(planner, id, {10, 0}));
  submit_command(universe, craft, world::SetThrottle{1});
  for (int i = 0; i < 400 && !planner.find(id)->burn_satisfied(); ++i) {
    const auto burns = planner.prepare_burns(universe);
    const auto tick = UniverseTickAccess::tick(universe, 0.1);
    REQUIRE_FALSE(tick.blocked);
    planner.record_burns(burns, universe, false);
  }
  const auto *executing = planner.find(id);
  REQUIRE(executing->execution);
  REQUIRE(executing->burn_satisfied());
  const auto delivered = executing->delivered_delta_v;
  auto burns = planner.prepare_burns(universe);
  REQUIRE(burns.size() == 1);
  burns.front().window.reference.epoch = std::numeric_limits<double>::infinity();

  submit_command(universe, craft, world::SetThrottle{0});
  const auto before = universe.ut_sec();
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.3).blocked);
  const auto committed = universe.sample_live_craft(craft).value();
  REQUIRE(committed.ut_sec > before);
  planner.record_burns(burns, universe, false);
  REQUIRE(planner.find(id));
  CHECK_FALSE(planner.last_burn(craft));
  CHECK(planner.find(id)->delivered_delta_v == delivered);
  CHECK(universe.sample_live_craft(craft)->state == committed.state);

  const auto valid = planner.prepare_burns(universe);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  planner.record_burns(valid, universe, false);
  CHECK(planner.last_burn(craft));
}
