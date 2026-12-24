#include "support/orbital_scene.hpp"
// scene loading: the body catalog, resources, and part types plus the craft from
// the save assemble into one populated Universe with matching body visuals.
// This is the SDL-free assembly the App drives; it is exercised headless here.

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/app/active_craft.hpp"
#include "flop/app/game.hpp"
#include "flop/app/game_scene.hpp"
#include "flop/app/orbital_test_physics.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/physics_neighborhood.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/warp_manager.hpp"

#include "support/temp_directory.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

namespace {
using flop::app::load_game_scene;
using flop::world::CollisionWarning;
using flop::world::PhysicsStop;
using flop::world::PhysicsStopReason;
using flop::world::StepRequest;
using flop::world::StepWarp;

template <class Fact, class Update> const Fact *find_fact(const Update &update) {
  for (const auto &fact : update.facts) {
    if (const auto *match = std::get_if<Fact>(&fact)) return match;
  }
  return nullptr;
}

bool clamped(const flop::app::GameUpdate &update) {
  return std::ranges::any_of(update.commands, [](const auto &command) {
    return command.warp && command.warp->effective < command.warp->requested;
  });
}
using flop::config::AssetResolver;

// Open (or reuse) a session on a craft and submit a command through it, as a pilot would.
template <class Command>
void submit_craft(flop::world::Universe &universe, flop::world::CraftId craft, Command command) {
  auto id = universe.session_for_craft(craft);
  if (id == flop::world::ControlSessionId::invalid) {
    const auto opened = universe.open_control(craft);
    REQUIRE(opened);
    id = *opened;
  }
  universe.control(id)->submit(std::move(command));
}

struct WarpFixture {
  static constexpr double step = flop::app::TickScheduler::REAL_TIME_STEP_SEC;
  flop::app::Game game;
  WarpFixture() { game.scene = flop::test::orbital_scene(true); }

  flop::app::GameUpdate advance(double seconds, int warp_steps = 0) {
    if (warp_steps) game.scene.universe->submit(StepWarp{warp_steps});
    return game.advance(seconds, false);
  }

  // construct an orbit passing the anchor at the chosen UT in its native frame
  flop::world::CraftId approach(double ut, double speed, double miss = 0) {
    auto &universe = *game.scene.universe;
    const auto &anchor = universe.craft(game.scene.craft.front());
    auto config =
        flop::test::powered_stack("neighbor-" + std::to_string(universe.craft_count()) + "-");
    const auto mu = universe.orbital_origins().origin(anchor.origin_id()).gravitational_parameter;
    auto target = anchor.state_at(ut);
    target.position.y += miss;
    target.velocity.x -= speed;
    config.orbit->state =
        flop::orbit::UniversalPropagator(mu, {ut, target, anchor.origin_id()}).state_at(0);
    const auto id = universe.add_craft(std::move(config), flop::test::stack_types());
    game.scene.craft.push_back(id);
    return id;
  }

  std::pair<flop::world::CraftId, flop::world::CraftId> distant_pair(double encounter_ut_sec) {
    auto &universe = *game.scene.universe;
    auto first_config = flop::test::powered_stack("distant-first-");
    first_config.orbit->state.position.y += 10000;
    const auto first = universe.add_craft(std::move(first_config), flop::test::stack_types());
    const auto &reference = universe.craft(first);
    const auto origin = reference.origin_id();
    const auto mu = universe.orbital_origins().origin(origin).gravitational_parameter;
    auto target = reference.state_at(encounter_ut_sec);
    target.velocity.x -= 60;
    auto second_config = flop::test::powered_stack("distant-second-");
    second_config.orbit->state =
        flop::orbit::UniversalPropagator(mu, {encounter_ut_sec, target, origin}).state_at(0);
    const auto second = universe.add_craft(std::move(second_config), flop::test::stack_types());
    return {first, second};
  }

  double combined_radius(flop::world::CraftId neighbor) const {
    const auto &craft = game.scene.universe->craft(neighbor);
    return 2 * flop::world::interaction_radius_meters(craft, craft.part_colliders());
  }
};
} // namespace

TEST_CASE("Active craft reassignment updates the pilot and displays before physics checks") {
  using namespace flop;
  using enum app::CraftSwitch::Status;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &scene = game.scene;
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  input::PilotController pilot;
  view::ViewState views;
  const auto select = [&](world::CraftId id) {
    return app::switch_active_craft(scene, pilot, views, id);
  };
  REQUIRE(select(a).status == changed);
  auto &map = views.map;
  map.camera.focus_on(std::string{"Hamswell"});
  map.presented.emplace().subject = a;
  pilot.apply(input::SetThrottleRate{1});
  pilot.apply(input::SetSteering{1});

  SECTION("nearby transfer clears steering and held keys but preserves throttle and plans") {
    const auto b = fixture.approach(0, 0, 6);
    const auto &craft = universe.craft(a);
    const auto node = game.maneuvers.add(a, {100, craft.origin_id(), craft.state_at(100)});
    map.selection.target = view::Focus{b};
    // Hold throttle and steering on A through its session before switching away.
    universe.control(pilot.session())->hold({0.5, 0, 1});
    auto &controls = static_cast<world::CraftAccess &>(universe).mutable_craft(a)->control();
    controls.set_throttle(0.5);
    controls.set_steering(1);
    REQUIRE(select(b).status == changed);
    CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
    CHECK(pilot.craft() == b);
    // The new pilot starts with cleared held input.
    const auto held = pilot.sample();
    CHECK_FALSE(held.throttle_set);
    CHECK(held.throttle_delta == 0);
    CHECK(held.steering == 0);
    // A keeps its throttle but releases steering on handoff.
    CHECK(craft.control().manual_steering() == 0);
    CHECK(craft.control().throttle() == 0.5);
    CHECK_FALSE(map.selection.target);
    CHECK_FALSE(map.presented);
    CHECK(map.maneuvers.subject() == b);
    CHECK(game.maneuvers.earliest(b) == nullptr);
    REQUIRE(game.maneuvers.earliest(a));
    CHECK(game.maneuvers.earliest(a)->id == node);
    // The new pilot flies B: held input reaches B while A keeps its preserved throttle.
    pilot.apply(input::SetThrottleRate{1});
    pilot.apply(input::SetSteering{-1});
    universe.control(pilot.session())->hold(pilot.sample());
    const std::array<world::ControlSessionId, 1> pilots{pilot.session()};
    const auto admission = game.advance(fixture.step, false);
    REQUIRE_FALSE(admission.blocked);
    REQUIRE(admission.completed_steps == 0);
    const auto *stop = find_fact<PhysicsStop>(admission);
    REQUIRE(stop);
    CHECK(stop->enforced);
    REQUIRE_FALSE(game.advance(fixture.step, false).blocked);
    CHECK(universe.craft(b).control().throttle() > 0);
    CHECK(craft.control().throttle() == 0.5);
  }

  SECTION("a stale request leaves the current assignment undisturbed") {
    universe.control(pilot.session())->hold({0.5, 0, 1});
    auto &controls = static_cast<world::CraftAccess &>(universe).mutable_craft(a)->control();
    controls.set_throttle(0.5);
    controls.set_steering(1);
    const auto session_before = pilot.session();
    const auto flight_anchor = views.flight.camera.anchor();
    const auto map_anchor = map.camera.anchor();
    // A nonexistent craft is the only remaining meaning of unavailable.
    CHECK(select(world::CraftId::invalid).status == unavailable);
    CHECK(select(a).status == unchanged);
    // The stale request left the pilot on A with its steering intact.
    CHECK(pilot.session() == session_before);
    CHECK(pilot.craft() == a);
    REQUIRE(universe.control(session_before)->attached());
    const auto &held = universe.control(session_before)->held();
    CHECK(held.throttle_set == 0.5);
    CHECK(held.steering == 1);
    const auto input = pilot.sample();
    CHECK(input.throttle_delta > 0);
    CHECK(input.steering == 1);
    CHECK(views.flight.camera.anchor() == flight_anchor);
    CHECK(map.camera.anchor() == map_anchor);
    REQUIRE(map.presented);
    CHECK(map.presented->subject == a);
    CHECK(universe.craft(a).control().manual_steering() == 1);
    CHECK(views.flight.subject == a);
    CHECK(map.subject == a);
    CHECK(map.maneuvers.subject() == a);
  }

  SECTION("an uncommanded craft is selectable for full-detail attention") {
    auto inert = flop::test::powered_stack("inert-");
    inert.orbit->state.position.x += 1000;
    for (auto &part : inert.parts) {
      std::erase_if(part.plugins, [](const auto &plugin) {
        return plugin.name == "CommandPlugin";
      });
    }
    const auto b = universe.add_craft(std::move(inert), flop::test::stack_types());
    scene.craft.push_back(b);
    REQUIRE_FALSE(universe.craft(b).has_command_plugin());
    // Switching to the uncommanded craft succeeds: the session follows it for full-detail
    // simulation attention even though it cannot accept pilot commands. Command refusal itself
    // is covered at the world boundary.
    CHECK(select(b).status == changed);
    CHECK(pilot.craft() == b);
    CHECK(universe.session_for_craft(b) != world::ControlSessionId::invalid);
    CHECK(views.flight.subject == b);
    CHECK(map.subject == b);
  }

  SECTION("switching on rails preserves the next pair warning") {
    const auto b = fixture.approach(90, 20);
    CHECK_FALSE(fixture.advance(0, 5).blocked);
    REQUIRE(universe.warp().warp == 50);
    REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe));
    REQUIRE(select(b).status == changed);
    CHECK(universe.warp().warp == 50);
    CHECK(universe.warp().rails_only);
    CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
    const auto update = fixture.advance(fixture.step, 5);
    const auto *warning = find_fact<CollisionWarning>(update);
    REQUIRE(warning);
    CHECK(warning->first == a);
    CHECK(warning->second == b);
    CHECK(warning->enforced);
    CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
    CHECK_FALSE(universe.warp().rails_only);
  }
}

TEST_CASE("Window focus changes keep the same pilot during autosteer") {
  using namespace flop;
  using namespace flop::platform;
  using namespace flop::world;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &scene = game.scene;
  auto &universe = *scene.universe;
  const auto id = scene.craft.front();
  input::PilotController pilot;
  view::ViewState views;
  view::InputRouter router;
  REQUIRE(
      app::switch_active_craft(scene, pilot, views, id).status == app::CraftSwitch::Status::changed
  );
  const auto route = [&](std::initializer_list<InputEvent> events) {
    return router.route(
        {events.begin(), events.size()},
        {.logical = {1280, 720},
         .drawable = {1280, 720},
         .universe = &universe,
         .pilot = pilot.craft()}
    );
  };
  const auto session_id = pilot.session();
  auto *session = universe.control(session_id);
  REQUIRE(session);
  const auto &vehicle = universe.craft(id);
  const double target = vehicle.newtonian().angle_rad() + 0.5;
  const auto heading_error = [&] {
    return std::abs(shortest_angle_delta(vehicle.newtonian().angle_rad(), target));
  };
  session->submit(SetThrottle{0.25});
  session->submit(ToggleAutoSteer{});
  session->submit(AimAutoSteer{target});
  app::apply_control_input(universe, pilot, route({KeyInput{InputKey::a, true}}), false);
  REQUIRE(game.advance(fixture.step, false).completed_steps == 1);
  REQUIRE(vehicle.control().manual_steering() != 0.0);

  // A command-only frame can leave a throttle pulse queued in either latch.
  pilot.apply(input::SetThrottle{0.75});
  session->hold({1.0, 0.1, 0.5});
  const auto focus_lost = route({KeyInput{InputKey::z, true}, WindowInput::focus_lost});
  REQUIRE(focus_lost.clear_pilot_input);
  app::apply_control_input(universe, pilot, focus_lost, game.paused);
  REQUIRE(pilot.session() == session_id);
  REQUIRE(session->attached());
  CHECK(vehicle.control().manual_steering() == 0.0);
  CHECK_FALSE(session->held().throttle_set);
  CHECK(session->held().throttle_delta == 0.0);
  CHECK(session->held().steering == 0.0);

  const double initial_error = heading_error();
  for (int tick = 0; tick < 120; ++tick) {
    REQUIRE(game.advance(fixture.step, false).completed_steps == 1);
  }
  CHECK(heading_error() < initial_error);
  CHECK(vehicle.control().throttle() == 0.25);
  REQUIRE(vehicle.find_auto_steer_command());
  CHECK(vehicle.find_auto_steer_command()->auto_steer_enabled());

  const auto focus_gained = route({WindowInput::focus_gained, KeyInput{InputKey::z, true}});
  app::apply_control_input(universe, pilot, focus_gained, game.paused);
  REQUIRE(game.advance(fixture.step, false).completed_steps == 1);
  CHECK(pilot.session() == session_id);
  CHECK(session->attached());
  CHECK(vehicle.control().throttle() == 1.0);
}

TEST_CASE("Cycling craft drains the old pilot's commands before attempting the switch") {
  using namespace flop;
  using namespace flop::platform;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &scene = game.scene;
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  input::PilotController pilot;
  view::ViewState views;
  view::InputRouter router;
  view::Announcement announcement;
  REQUIRE(
      app::switch_active_craft(scene, pilot, views, a).status == app::CraftSwitch::Status::changed
  );
  const auto route = [&](std::initializer_list<InputEvent> events, bool preview = false) {
    return router.route(
        {events.begin(), events.size()},
        {.logical = {1280, 720},
         .drawable = {1280, 720},
         .tonemap_preview = preview,
         .universe = &universe,
         .pilot = pilot.craft()}
    );
  };
  const KeyInput next{InputKey::right_bracket, true};
  const KeyInput previous{InputKey::left_bracket, true};
  CHECK_FALSE(route({next}).switch_to);
  const auto b = fixture.approach(90, 20);
  const auto c = fixture.approach(120, 30);
  CHECK(route({previous}).switch_to == c);
  CHECK(route({next, next}).switch_to == c);
  CHECK_FALSE(route({next}, true).switch_to);
  CHECK_FALSE(route({KeyInput{InputKey::right_bracket, true, true}}).switch_to);
  CHECK_FALSE(route({next, WindowInput::focus_lost, WindowInput::focus_gained}).switch_to);
  const auto advance = [&](view::RoutedInput input) {
    app::apply_control_input(universe, pilot, input, false);
    REQUIRE_FALSE(game.advance(fixture.step, false).blocked);
    app::handle_craft_switch(scene, pilot, views, input, announcement);
  };
  // The queued burn reaches A before the switch, and A keeps burning after it detaches.
  const auto session_a = pilot.session();
  auto *control_a = universe.control(session_a);
  control_a->submit(world::ToggleAutoSteer{});
  control_a->submit(world::SelectAutoSteerHold{craft::AutoSteerMode::maneuver, 0});
  control_a->submit(world::SetManeuverGuidance{Vec2d{1, 0}});

  advance(route({KeyInput{InputKey::z, true}, next}));
  CHECK(universe.craft(a).control().throttle() == 1);
  CHECK(universe.craft(b).control().throttle() == 0);
  CHECK(pilot.craft() == b);
  CHECK(announcement.draw().text.starts_with("Piloting"));
  CHECK(announcement.draw().text.find(universe.craft(b).name()) != std::string_view::npos);

  REQUIRE(universe.craft(a).find_auto_steer_command());
  const auto *steering = universe.craft(a).find_auto_steer_command();
  CHECK(steering->auto_steer_enabled());
  CHECK(steering->auto_steer_mode() == craft::AutoSteerMode::maneuver);
  const double guidance_heading = steering->auto_steer_target_rad();
  CHECK(
      shortest_angle_delta(guidance_heading, -std::numbers::pi / 2) ==
      Catch::Approx(0).margin(1e-12)
  );
  CHECK_FALSE(control_a->attached());
  // Return to A and cut throttle through its existing session.
  advance(route({previous}));
  CHECK(pilot.craft() == a);
  CHECK(pilot.session() == session_a);
  CHECK(control_a->attached());
  CHECK(universe.craft(a).control().throttle() == 1);
  CHECK(steering->auto_steer_enabled());
  CHECK(steering->auto_steer_mode() == craft::AutoSteerMode::maneuver);
  CHECK(steering->auto_steer_target_rad() == guidance_heading);
  advance(route({KeyInput{InputKey::x, true}}));
  CHECK(universe.craft(a).control().throttle() == 0);
  CHECK(pilot.craft() == a);
}

TEST_CASE("collision warning truncates high warp once, then full physics handles contact") {
  using namespace flop::app;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &universe = *game.scene.universe;
  const auto id = fixture.approach(90, 20);
  const auto anchor = game.scene.craft.front();
  REQUIRE(universe.open_control(anchor));
  const auto original = universe.craft(id).orbit_state();
  const auto warned = fixture.advance(fixture.step, 10);
  REQUIRE_FALSE(warned.blocked);
  const auto *warning = find_fact<CollisionWarning>(warned);
  REQUIRE(warning);
  CHECK(warning->enforced);
  CHECK(warning->first == anchor);
  CHECK(warning->second == id);
  const auto entry = warning->entry_ut_sec;
  CHECK(entry == Catch::Approx(90 - fixture.combined_radius(id) / 20).margin(0.001));
  CHECK(universe.ut_sec() == Catch::Approx(entry - 60));
  CHECK(game.scene.universe->warp().warp == 1);
  CHECK_FALSE(universe.warp().rails_only);
  CHECK(universe.craft(id).orbit_state() == original);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));

  const auto resumed = fixture.advance(fixture.step, 10);
  REQUIRE_FALSE(resumed.blocked);
  const auto *stop = find_fact<PhysicsStop>(resumed);
  REQUIRE(stop);
  CHECK(stop->enforced);
  CHECK(stop->reason == PhysicsStopReason::interaction);
  CHECK(stop->second == id);
  CHECK(universe.ut_sec() == Catch::Approx(entry - 0.25).margin(0.0001));
  CHECK(game.scene.universe->warp().warp == 1);
  CHECK(universe.craft(id).orbit_state() == original);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  // the bounding circles overlap before the actual part polygons touch
  while (universe.ut_sec() < 90 && !UniversePhysicsAccess::authoritative(universe, id)) {
    const auto update = fixture.advance(fixture.step);
    REQUIRE_FALSE(update.blocked);
    REQUIRE(update.completed_steps == 1);
  }
  CHECK(UniversePhysicsAccess::neighborhood(universe)->had_contact_impulse(id));
  CHECK(UniversePhysicsAccess::neighborhood(universe)->had_contact_impulse(anchor));
  CHECK(UniversePhysicsAccess::authoritative(universe, anchor));
  CHECK(UniversePhysicsAccess::authoritative(universe, id));
}

TEST_CASE("An uncertified encounter envelope keeps the detailed forecast path") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto anchor = fixture.game.scene.craft.front();
  const auto neighbor = fixture.approach(30, 20);
  const double horizon = 1000;
  REQUIRE_FALSE(UniversePhysicsAccess::encounter_envelope(universe, neighbor, horizon));
  const auto pair = std::pair{anchor, neighbor};

  SECTION("the detailed entry still schedules a physics boundary") {
    const auto due = UniversePhysicsAccess::encounter_boundaries(universe, horizon);
    const auto contact = std::ranges::find_if(due, [&](const auto &boundary) {
      return boundary.pair == pair && boundary.kind == PhysicsManager::BoundaryKind::physics;
    });
    REQUIRE(contact != due.end());
    CHECK(contact->ut_sec > 0);
    CHECK(contact->ut_sec < 30);
  }

  SECTION("incomplete coverage still schedules an incomplete boundary") {
    auto working = universe.craft(neighbor).orbit_state();
    working.state.position.x += 1;
    UniverseTickAccess::install_seed(universe, neighbor, working);
    const auto due = UniversePhysicsAccess::encounter_boundaries(universe, horizon);
    REQUIRE(due.size() == 1);
    CHECK(due.front().pair == pair);
    CHECK(due.front().kind == PhysicsManager::BoundaryKind::incomplete);
    CHECK(due.front().ut_sec == universe.ut_sec());
  }
}

TEST_CASE("warning search covers a minute beyond the tick and cancels outstanding catch-up steps") {
  WarpFixture fixture;
  auto &game = fixture.game;
  REQUIRE(game.scene.universe->open_control(game.scene.craft.front()));
  fixture.approach(62, 20);
  const auto id = fixture.approach(61, 20);
  const auto result = fixture.advance(3 * fixture.step, 5);
  const auto *warning = find_fact<CollisionWarning>(result);
  REQUIRE(warning);
  CHECK(warning->enforced);
  CHECK(warning->second == id);
  CHECK(result.due_steps == 3);
  CHECK(result.completed_steps == 1);
  CHECK(
      game.scene.universe->ut_sec() ==
      Catch::Approx(1 - fixture.combined_radius(id) / 20).margin(0.001)
  );
  CHECK(game.scene.universe->warp().warp == 1);
}

TEST_CASE("an imminent encounter warns immediately on entering rails and allows manual override") {
  WarpFixture fixture;
  auto &game = fixture.game;
  REQUIRE(game.scene.universe->open_control(game.scene.craft.front()));
  const auto id = fixture.approach(30, 20);
  const auto first = fixture.advance(fixture.step, 5);
  const auto *warning = find_fact<CollisionWarning>(first);
  REQUIRE(warning);
  CHECK(warning->enforced);
  CHECK(warning->second == id);
  CHECK(game.scene.universe->ut_sec() == 0);
  const auto next = fixture.advance(fixture.step, 5);
  CHECK_FALSE(find_fact<CollisionWarning>(next));
  CHECK_FALSE(find_fact<PhysicsStop>(next));
  CHECK(game.scene.universe->warp().warp == 50);
  CHECK(game.scene.universe->ut_sec() == Catch::Approx(50 * fixture.step));
}

TEST_CASE("controllable warp and clear flybys have no collision warning") {
  WarpFixture fixture;
  auto &game = fixture.game;
  SECTION("only controllable warp requested") {
    fixture.approach(30, 20);
    const auto result = fixture.advance(fixture.step, 4);
    CHECK_FALSE(find_fact<CollisionWarning>(result));
    CHECK_FALSE(find_fact<PhysicsStop>(result));
    CHECK(game.scene.universe->warp().warp == 20);
  }
  SECTION("a near miss inside the old rendezvous margin") {
    const auto id = fixture.approach(30, 20, 12);
    const auto radius = fixture.combined_radius(id);
    REQUIRE(radius + 2 < 12);
    REQUIRE(radius + 10 > 12);
    const auto result = fixture.advance(fixture.step, 10);
    CHECK_FALSE(find_fact<CollisionWarning>(result));
    CHECK_FALSE(find_fact<PhysicsStop>(result));
    CHECK(game.scene.universe->warp().warp == 10000);
    CHECK(game.scene.universe->ut_sec() == Catch::Approx(10000 * fixture.step));
  }
}

TEST_CASE("a slow approach reaches the two-meter physics margin before the warning") {
  WarpFixture fixture;
  auto &game = fixture.game;
  const auto id = fixture.approach(500, 0.02);
  REQUIRE(game.scene.universe->open_control(game.scene.craft.front()));
  const auto stopped = fixture.advance(fixture.step, 11);
  const auto *stop = find_fact<PhysicsStop>(stopped);
  REQUIRE(stop);
  CHECK(stop->enforced);
  CHECK(stop->reason == PhysicsStopReason::interaction);
  CHECK(stop->second == id);
  CHECK_FALSE(find_fact<CollisionWarning>(stopped));
  const auto &universe = *game.scene.universe;
  const auto a = universe.sample_live_craft(game.scene.craft.front());
  const auto b = universe.sample_live_craft(id);
  CHECK(
      (a->state.position - b->state.position).length() ==
      Catch::Approx(fixture.combined_radius(id) + 2).margin(1e-4)
  );
  const auto retry = fixture.advance(fixture.step, 5);
  CHECK_FALSE(find_fact<PhysicsStop>(retry));
  CHECK(clamped(retry));
  CHECK(game.scene.universe->warp().warp == 20);
  CHECK(retry.completed_steps == 1);
}

TEST_CASE("A current physics requirement caps an increase without leaving controllable warp") {
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &universe = *game.scene.universe;
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe));
  flop::world::CraftId neighbor;
  SECTION("inside the distance margin") {
    neighbor = fixture.approach(0, 0, 6);
  }
  SECTION("outside the margin but less than a quarter second from overlap") {
    neighbor = fixture.approach(0.2, 100);
    const auto pair = universe.predict_craft_interaction(
        game.scene.craft.front(), neighbor, fixture.combined_radius(neighbor), universe.ut_sec()
    );
    REQUIRE_FALSE(pair.within_baseline);
    REQUIRE(pair.time_to_impact_sec);
    REQUIRE(*pair.time_to_impact_sec < flop::world::ADMISSION_LEAD_SEC);
  }
  REQUIRE(universe.open_control(game.scene.craft.front()));
  const auto first = fixture.advance(0, 3);
  REQUIRE(universe.warp().warp == 10);
  const auto *admission = find_fact<PhysicsStop>(first);
  REQUIRE(admission);
  CHECK(admission->second == neighbor);
  CHECK(admission->enforced);
  const auto *solver = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(solver);

  CHECK(fixture.advance(fixture.step / 2).completed_steps == 0);
  for (int attempt = 0; attempt < 2; ++attempt) {
    const auto limited = fixture.advance(0, 2);
    REQUIRE(clamped(limited));
    CHECK_FALSE(find_fact<CollisionWarning>(limited));
    CHECK_FALSE(find_fact<PhysicsStop>(limited));
    CHECK(universe.warp().warp == 20);
    CHECK_FALSE(universe.warp().rails_only);
    CHECK(UniversePhysicsAccess::neighborhood(universe) == solver);
  }
  const auto continued = fixture.advance(fixture.step / 2);
  CHECK_FALSE(continued.blocked);
  CHECK(continued.completed_steps == 1);
  CHECK(universe.ut_sec() == Catch::Approx(20 * fixture.step));
}

TEST_CASE("Increasing warp on rails still stops at a future physics boundary") {
  WarpFixture fixture;
  auto &game = fixture.game;
  const auto id = fixture.approach(500, 0.02);
  REQUIRE(game.scene.universe->open_control(game.scene.craft.front()));
  CHECK_FALSE(fixture.advance(0, 5).blocked);
  REQUIRE(game.scene.universe->warp().warp == 50);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(*game.scene.universe));
  const auto result = fixture.advance(fixture.step, 6);
  const auto *stop = find_fact<PhysicsStop>(result);
  REQUIRE(stop);
  CHECK(stop->enforced);
  CHECK(stop->reason == PhysicsStopReason::interaction);
  CHECK(stop->second == id);
  CHECK(game.scene.universe->ut_sec() > 0);
  CHECK(game.scene.universe->warp().warp == 1);
  CHECK_FALSE(game.scene.universe->warp().rails_only);
  CHECK(UniversePhysicsAccess::neighborhood(*game.scene.universe));
}

TEST_CASE("A close pair selected during rails warp forces 1x even on a warp increase") {
  using namespace flop;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &scene = game.scene;
  const auto a = scene.craft.front();
  const auto distant = fixture.approach(90, 20);
  input::PilotController pilot;
  view::ViewState views;
  const auto select = [&](world::CraftId id) {
    return app::switch_active_craft(scene, pilot, views, id).status;
  };
  REQUIRE(select(distant) == app::CraftSwitch::Status::changed);
  CHECK_FALSE(fixture.advance(0, 5).blocked);
  REQUIRE(game.scene.universe->warp().warp == 50);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(*scene.universe));
  const auto neighbor = fixture.approach(0, 0, 6);
  REQUIRE(select(a) == app::CraftSwitch::Status::changed);
  const auto result = fixture.advance(fixture.step, 1);
  const auto *stop = find_fact<PhysicsStop>(result);
  REQUIRE(stop);
  CHECK(stop->enforced);
  CHECK(stop->reason == PhysicsStopReason::interaction);
  CHECK(stop->first == a);
  CHECK(stop->second == neighbor);
  CHECK(result.completed_steps == 0);
  CHECK(game.scene.universe->warp().warp == 1);
  REQUIRE(UniversePhysicsAccess::neighborhood(*scene.universe));
  CHECK(UniversePhysicsAccess::neighborhood(*scene.universe)->contains(a));
  CHECK(UniversePhysicsAccess::neighborhood(*scene.universe)->contains(neighbor));
  CHECK_FALSE(scene.universe->warp().rails_only);
}

TEST_CASE("The flight scene runs thrust in local physics with installed inertia") {
  const flop::test::TempDirectory temp;
  const auto write = [&](const std::filesystem::path &relative, std::string_view text) {
    const auto path = temp.path() / relative;
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file(path, std::ios::binary);
    file << text;
    file.close();
    REQUIRE(file.good());
  };
  write("celestialbodies/Root/Root.yaml", R"(
name: Root
color: '#ffffff'
radius: 1000
surface_gravity: 100
day_length: 24
surface_material: {path: synthetic.mat}
atmosphere: false
orbit: false
)");
  write("celestialbodies/Child/Child.yaml", R"(
name: Child
color: '#0088ff'
radius: 10
surface_gravity: 1
day_length: 24
surface_material: {path: synthetic.mat}
atmosphere: false
orbit: {parent: Root, semimajor_axis: 10000, eccentricity: 0, longitude_periapsis: 0, epoch_mean_anom: 0, epoch_time: 0}
)");
  write("resources.yaml", R"(- {type: Fuel, name: Fuel, density: 1, flow: Stage}
)");
  write("parts/Probe/Probe.yaml", R"(
name: Probe
mass: 0.1
crossfeed: true
aero: {axis: {x: 0, y: 1}, axial_front: 0, axial_rear: 0, transverse: 0, application_point: {x: 0, y: 0}, angular_damping: 0}
colliders: [[[-1, -1], [1, -1], [1, 1], [-1, 1]]]
attachment_nodes: []
plugins:
  - {id: command, type: CommandPlugin, auto_steerable: true}
  - {id: tank, type: ResourceContainerPlugin, max_amount: {Fuel: 20}}
  - {id: engine, type: EnginePlugin, isp: 1000, thrust: 20, thrust_dir: {x: 0, y: 1}, propellant_ratio: {Fuel: 1}}
)");
  const auto save = flop::app::scene_save_path().address().substr(std::string("assets/").size());
  write(save, R"(
craft:
  - name: Synthetic Probe
    orbit: {parent: Root, pos: {x: 2000000, y: 0}, vel: {x: 0, y: 7000}, t0: 0}
    rotation: {angle: 0, momentum: 0}
    parts:
      - type: Probe
        id: probe
        name: Probe
        transform: {pos: {x: 0, y: 0}, rot: 0}
        attachments: []
        plugins:
          - {id: pilot, definition: command, enabled: true}
          - {id: tank, definition: tank, enabled: true, amount: {Fuel: 20}, priority: {Fuel: 0}}
          - {id: motor, definition: engine, enabled: true}
)");
  auto scene = load_game_scene(AssetResolver{temp.path()}, {.enabled = true});
  REQUIRE(scene.universe);
  auto &universe = *scene.universe;
  const auto bodies = universe.bodies();
  REQUIRE(bodies.size() == 2);
  REQUIRE(scene.body_visuals.size() == bodies.size());
  for (std::size_t i = 0; i < bodies.size(); ++i)
    CHECK(scene.body_visuals[i].name == bodies[i].name());
  CHECK(
      universe.orbital_origins().origin(universe.origin_id("Child")).parent ==
      universe.origin_id("Root")
  );
  REQUIRE(scene.craft.size() == 1);
  const auto id = scene.craft.front();
  const auto &craft = universe.craft(id);
  REQUIRE(craft.parts().size() == 1);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
  REQUIRE(universe.open_control(id));
  const auto before = universe.sample_live_craft(id).value();
  const double initial_inertia = craft.mass_properties().moment_of_inertia_kg_m2;
  submit_craft(universe, id, flop::world::SetThrottle{1});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE_FALSE(universe.step().blocked);
  const auto *physics = UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(physics);
  REQUIRE(physics->part_states(id).size() == craft.parts().size());
  CHECK(physics->snapshot().origin.epoch == universe.ut_sec());
  CHECK(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(physics->assembly_motion(id).center_of_mass.velocity.length() > 0.001);
  const auto loaded = craft.mass_properties();
  double expected{};
  for (std::size_t i = 0; i < craft.parts().size(); ++i) {
    const auto offset = craft.parts()[i].position_meters - loaded.center_of_mass_meters;
    expected +=
        physics->part_inertia_kg_m2(id, i) + physics->part_mass_kg(id, i) * offset.dot(offset);
  }
  // The single collider is a two-metre square; its centroidal inertia is m*(w²+h²)/12.
  const double geometry_inertia = loaded.total_mass_kg * (2.0 * 2.0 + 2.0 * 2.0) / 12.0;
  CHECK(loaded.moment_of_inertia_kg_m2 < initial_inertia);
  CHECK(loaded.moment_of_inertia_kg_m2 == Catch::Approx(expected).margin(0.001));
  CHECK(loaded.moment_of_inertia_kg_m2 == Catch::Approx(geometry_inertia).margin(0.001));
  CHECK(universe.ut_sec() > before.ut_sec);
}

TEST_CASE("Universe rejects invalid physics settings at construction") {
  using namespace flop::world;
  auto settings = PhysicsSettings{};
  SECTION("zero weld frequency") {
    settings.weld.angular_frequency_hz = 0;
  }
  SECTION("negative damping") {
    settings.weld.linear_damping_ratio = -1;
  }
  SECTION("nonfinite recenter threshold") {
    settings.recenter.velocity_m_per_s = std::numeric_limits<double>::infinity();
  }
  SECTION("nonpositive substeps") {
    settings.substeps = -1;
  }
  SECTION("nonpositive interval cap") {
    settings.step_cap = 0;
  }
  auto config = flop::test::orbital_system();
  config.physics = settings;
  CHECK_THROWS_AS(Universe(std::move(config)), std::invalid_argument);
}

TEST_CASE("Controllable warp caps physics steps per universe step") {
  using namespace flop::world;
  struct Policy {
    int selection;
    int warp;
    int intervals;
    int cap{8};
  };
  constexpr Policy policies[]{
      {0, 1, 1}, {1, 2, 2}, {2, 5, 5}, {3, 10, 8}, {4, 20, 8}, {4, 20, 3, 3}
  };
  for (const auto policy : policies) {
    auto config = flop::test::orbital_system();
    config.physics = {.enabled = true, .step_cap = policy.cap};
    Universe universe(std::move(config));
    auto reference_scene = flop::test::orbital_scene(true);
    auto &reference = *reference_scene.universe;
    const auto id = universe.add_craft(flop::test::powered_stack(), flop::test::stack_types());
    for (auto *world : {&universe, &reference})
      submit_craft(*world, id, SetThrottle{1});

    universe.submit(StepWarp{policy.selection});
    const auto step = universe.step();
    REQUIRE_FALSE(step.blocked);
    CHECK(step.advanced);
    REQUIRE(universe.warp().warp == policy.warp);
    CHECK_FALSE(universe.warp().rails_only);
    const double dt = policy.warp * NOMINAL_STEP_SEC / policy.intervals;
    for (int tick = 0; tick < policy.intervals; ++tick)
      REQUIRE_FALSE(UniverseTickAccess::tick(reference, dt).blocked);
    CHECK(universe.ut_sec() == Catch::Approx(policy.warp * NOMINAL_STEP_SEC));
    CHECK(universe.sample_live_craft(id)->state == reference.sample_live_craft(id)->state);
  }
}

TEST_CASE("The 20x warp gate uses current physical commands and the rails entry lock") {
  using namespace flop::world;
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  const auto id = scene.craft.front();
  const auto &craft = universe.craft(id);
  const auto select = [&](int steps) {
    universe.submit(StepWarp{steps});
    return universe.step(StepRequest::service);
  };
  REQUIRE_FALSE(select(4).blocked);
  REQUIRE(universe.warp().warp == 20);

  SECTION("manual or powered actuation limits the ascent") {
    const auto session = universe.open_control(id).value();
    universe.control(session)->hold({std::nullopt, 0, 1});
    const auto turning = select(1);
    REQUIRE(turning.commands.back().warp);
    CHECK(turning.commands.back().warp->requested == 50);
    CHECK(turning.commands.back().warp->effective == 20);
    CHECK_FALSE(universe.warp().rails_only);
    universe.control(session)->hold({});
    submit_craft(universe, id, SetThrottle{1.0});
    const auto burning = select(1);
    REQUIRE(burning.commands.back().warp);
    CHECK(burning.commands.back().warp->effective == 20);
    REQUIRE_FALSE(universe.step().blocked);
    CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  }

  SECTION("the rails transition preserves motion and blocks simultaneous descent throttle") {
    const auto before = universe.sample_live_craft(id).value();
    const double angle = craft.newtonian().angle_rad();
    const double momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
    REQUIRE_FALSE(select(1).blocked);
    REQUIRE(universe.warp().warp == 50);
    CHECK(universe.warp().rails_only);
    CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
    CHECK(universe.ut_sec() == before.ut_sec);
    CHECK(universe.sample_live_craft(id)->state == before.state);
    CHECK(craft.newtonian().angle_rad() == angle);
    CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum);

    const double target = angle + 0.5;
    submit_craft(universe, id, ToggleAutoSteer{});
    submit_craft(universe, id, AimAutoSteer{target});
    submit_craft(universe, id, SetThrottle{1});
    const auto locked = universe.step();
    REQUIRE_FALSE(locked.blocked);
    CHECK(locked.advanced);
    CHECK(universe.ut_sec() - before.ut_sec == Catch::Approx(50 * NOMINAL_STEP_SEC));
    CHECK(craft.control().throttle() == 0);
    CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum);
    CHECK(craft.find_auto_steer_command()->auto_steer_target_rad() == Catch::Approx(target));

    const auto rails = universe.sample_live_craft(id).value();
    submit_craft(universe, id, SetThrottle{0.3});
    const auto slow = select(-1);
    REQUIRE(slow.commands.size() == 2);
    CHECK(slow.commands.front().status == CommandRouter::Status::unsupported);
    REQUIRE(universe.warp().warp == 20);
    CHECK_FALSE(universe.warp().rails_only);
    CHECK(craft.control().throttle() == 0.0);
    CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
    CHECK(universe.sample_live_craft(id)->state == rails.state);
    REQUIRE(universe.step().advanced);
    REQUIRE(UniversePhysicsAccess::neighborhood(universe, id));
    CHECK(
        UniversePhysicsAccess::neighborhood(universe, id)->snapshot().origin.epoch ==
        universe.ut_sec()
    );
    CHECK(craft.find_auto_steer_command()->auto_steer_target_rad() == Catch::Approx(target));
    submit_craft(universe, id, SetThrottle{0.3});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    CHECK(craft.control().throttle() == 0.3);
  }
}

TEST_CASE("Autosteer settles and holds at controllable warp under committed steps") {
  using namespace flop;
  auto normal = flop::test::orbital_scene(true);
  auto fast = flop::test::orbital_scene(true);
  const auto id = normal.craft.front();
  const double start = normal.universe->craft(id).newtonian().angle_rad();
  const double first_target = start + 0.5;
  for (auto *scene : {&normal, &fast}) {
    submit_craft(*scene->universe, id, world::ToggleAutoSteer{});
    submit_craft(*scene->universe, id, world::AimAutoSteer{first_target});
    REQUIRE_FALSE(scene->universe->step(world::StepRequest::service).blocked);
    const auto *command = scene->universe->craft(id).find_auto_steer_command();
    REQUIRE(command);
    REQUIRE(command->auto_steer_enabled());
    CHECK(command->auto_steer_target_rad() == Catch::Approx(first_target));
  }
  fast.universe->submit(world::StepWarp{static_cast<int>(world::CONTROLLABLE_WARP_INDEX)});
  REQUIRE_FALSE(fast.universe->step(world::StepRequest::service).blocked);
  REQUIRE(fast.universe->warp().warp == world::CONTROLLABLE_WARP_LIMIT);
  CHECK_FALSE(fast.universe->warp().rails_only);
  const int ratio = static_cast<int>(world::CONTROLLABLE_WARP_LIMIT);
  const auto advance = [&](int fast_steps) {
    for (int i = 0; i < fast_steps; ++i)
      REQUIRE_FALSE(fast.universe->step().blocked);
    for (int i = 0; i < fast_steps * ratio; ++i)
      REQUIRE_FALSE(normal.universe->step().blocked);
    CHECK(fast.universe->ut_sec() == Catch::Approx(normal.universe->ut_sec()).margin(1e-9));
    CHECK(fast.universe->warp().warp == world::CONTROLLABLE_WARP_LIMIT);
    CHECK_FALSE(fast.universe->warp().rails_only);
  };
  advance(5);
  CHECK(
      fast.universe->ut_sec() ==
      Catch::Approx(5 * world::CONTROLLABLE_WARP_LIMIT * world::NOMINAL_STEP_SEC)
  );
  const double target = start - 0.5;
  for (auto *scene : {&normal, &fast}) {
    submit_craft(*scene->universe, id, world::AimAutoSteer{target});
    REQUIRE_FALSE(scene->universe->step(world::StepRequest::service).blocked);
    CHECK(
        scene->universe->craft(id).find_auto_steer_command()->auto_steer_target_rad() ==
        Catch::Approx(target)
    );
  }
  advance(18);
  for (int sample = 0; sample < 4; ++sample) {
    const auto &normal_attitude = normal.universe->craft(id).newtonian();
    const auto &fast_attitude = fast.universe->craft(id).newtonian();
    const auto error = [&](double angle) {
      return std::remainder(angle - target, 2 * std::numbers::pi);
    };
    CHECK(std::abs(error(normal_attitude.angle_rad()) - error(fast_attitude.angle_rad())) < 0.1);
    CHECK(
        std::abs(
            normal_attitude.angular_velocity_rad_per_s() -
            fast_attitude.angular_velocity_rad_per_s()
        ) < 0.1
    );
    for (const auto *scene : {&normal, &fast}) {
      const auto &attitude = scene->universe->craft(id).newtonian();
      CHECK(std::abs(error(attitude.angle_rad())) < 0.05);
      CHECK(std::abs(attitude.angular_velocity_rad_per_s()) < 0.05);
      const auto *physics = UniversePhysicsAccess::neighborhood(*scene->universe, id);
      REQUIRE(physics);
      REQUIRE(physics->contains(id));
      const auto welds = physics->weld_separations(id);
      REQUIRE_FALSE(welds.empty());
      for (const auto &weld : welds) {
        CHECK(weld.linear_meters < 0.01);
        CHECK(weld.angular_rad < 0.01);
      }
    }
    if (sample != 3) advance(1);
  }
}

TEST_CASE("An unpiloted encounter admits compound physics at rails warp") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto [first, second] = fixture.distant_pair(90);
  universe.submit(StepWarp{10});
  const auto result = universe.step();
  REQUIRE_FALSE(result.blocked);
  REQUIRE(result.advanced);
  CHECK(std::ranges::none_of(result.facts, [](const TickFact &fact) {
    return std::holds_alternative<CollisionWarning>(fact);
  }));
  CHECK_FALSE(find_fact<PhysicsStop>(result));
  CHECK(
      universe.ut_sec() ==
      Catch::Approx(90 - fixture.combined_radius(second) / 60 - ADMISSION_LEAD_SEC).margin(0.001)
  );
  CHECK(universe.warp().warp == 10000);
  CHECK(universe.warp().limits.empty());
  const auto *local = UniversePhysicsAccess::neighborhood(universe, first);
  REQUIRE(local);
  CHECK(local->representation() == CollisionRepresentation::compound);
  CHECK(local->contains(second));
}


TEST_CASE("Pausing after a switch expires a quiet shadow and preserves observing views") {
  using namespace flop;
  using namespace flop::world;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &scene = game.scene;
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  scene.craft.push_back(b);
  input::PilotController pilot;
  view::ViewState views;
  REQUIRE(
      app::switch_active_craft(scene, pilot, views, a).status == app::CraftSwitch::Status::changed
  );
  const auto detached = pilot.session();
  game.own_control(detached);
  REQUIRE(universe.step().advanced);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, a));

  REQUIRE(
      app::switch_active_craft(scene, pilot, views, b).status == app::CraftSwitch::Status::changed
  );
  views.map.camera.focus_on(a);
  views.map.subject = a;
  universe.submit(pilot.session(), SetThrottle{0.25});
  const auto ut = universe.ut_sec();
  const auto paused = game.advance(0, true);
  REQUIRE(game.paused);
  CHECK(paused.commands.empty());
  CHECK(universe.craft(b).control().throttle() == 0.0);
  CHECK(universe.ut_sec() == ut);
  CHECK_FALSE(universe.control(detached));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, a));
  CHECK(universe.control(pilot.session()));
  CHECK(views.map.camera.anchor() == view::Focus{a});
  CHECK(views.map.subject == a);
  CHECK(views.flight.subject == b);
  const auto resumed = game.advance(0, true);
  REQUIRE(resumed.commands.size() == 1);
  CHECK(universe.craft(b).control().throttle() == 0.25);
}

TEST_CASE("Switching between distant craft keeps both burns and the detached shadow simulated") {
  using namespace flop;
  using namespace flop::world;
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  input::PilotController pilot;
  REQUIRE(pilot.assign(universe, a));
  const auto session_a = pilot.session();
  universe.control(session_a)->submit(SetThrottle{1});
  REQUIRE(universe.step().advanced);
  const auto *solver_a = UniversePhysicsAccess::neighborhood(universe, a);
  REQUIRE(solver_a);
  REQUIRE(pilot.assign(universe, b));
  universe.control(pilot.session())->hold({1.0, 0, 0});
  const auto mass = [&](CraftId id) { return universe.craft(id).mass_properties().total_mass_kg; };
  const auto mass_a = mass(a);
  const auto mass_b = mass(b);
  const auto start = universe.ut_sec();
  const auto both = universe.step();
  REQUIRE_FALSE(both.blocked);
  REQUIRE(both.advanced);
  const auto *solver_b = UniversePhysicsAccess::neighborhood(universe, b);
  REQUIRE(solver_b);
  CHECK(solver_a != solver_b);
  CHECK(UniversePhysicsAccess::neighborhood(universe, a) == solver_a);
  CHECK(universe.ut_sec() == Catch::Approx(start + NOMINAL_STEP_SEC));
  CHECK(solver_a->snapshot().origin.epoch == universe.ut_sec());
  CHECK(solver_b->snapshot().origin.epoch == universe.ut_sec());
  CHECK(mass(a) < mass_a);
  CHECK(mass(b) < mass_b);
  CHECK_FALSE(universe.control(session_a)->attached());
  CHECK(UniversePhysicsAccess::authoritative(universe, a));
  CHECK(UniversePhysicsAccess::authoritative(universe, b));

  universe.control(session_a)->submit(SetThrottle{0});
  const auto wait_until_quiet = [&](CraftId id) {
    for (int tick = 0; tick < 360 && UniversePhysicsAccess::authoritative(universe, id); ++tick) {
      REQUIRE(universe.step().advanced);
    }
    REQUIRE_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  };
  REQUIRE(universe.step().advanced);
  CHECK_FALSE(universe.control(session_a));
  CHECK(universe.craft(a).control().throttle() == 0);
  CHECK(UniversePhysicsAccess::neighborhood(universe, a) == solver_a);
  wait_until_quiet(a);
  REQUIRE(universe.step().advanced);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, a));
  CHECK(UniversePhysicsAccess::neighborhood(universe, b) == solver_b);
}

TEST_CASE("Rails-only warp releases distant controlled shadows and restores them on advance") {
  using namespace flop::world;
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  const auto session_a = universe.open_control(a).value();
  const auto session_b = universe.open_control(b).value();
  REQUIRE(universe.step().advanced);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, a));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, b));
  CHECK(
      UniversePhysicsAccess::neighborhood(universe, a) !=
      UniversePhysicsAccess::neighborhood(universe, b)
  );

  universe.submit(StepWarp{5});
  REQUIRE(universe.step().advanced);
  REQUIRE(universe.warp().rails_only);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
  auto *detached = universe.control(session_a);
  detached->submit(ToggleAutoSteer{});
  detached->submit(AimAutoSteer{universe.craft(a).newtonian().angle_rad() + 0.5});
  detached->set_attached(false);
  const auto on_rails = universe.ut_sec();
  universe.submit(StepWarp{-1});
  CHECK_FALSE(universe.step(StepRequest::service).advanced);
  CHECK(universe.ut_sec() == on_rails);
  const auto returned = universe.step();
  REQUIRE_FALSE(returned.blocked);
  REQUIRE(returned.advanced);
  CHECK(universe.warp().warp == 20);
  CHECK(universe.ut_sec() == Catch::Approx(on_rails + 20 * NOMINAL_STEP_SEC));
  for (const auto [id, session] : {std::pair{a, session_a}, std::pair{b, session_b}}) {
    const auto *local = UniversePhysicsAccess::neighborhood(universe, id);
    REQUIRE(local);
    CHECK(local->snapshot().origin.epoch == universe.ut_sec());
    CHECK(UniversePhysicsAccess::authoritative(universe, id) == (id == a));
    CHECK(universe.session_for_craft(id) == session);
  }
}

TEST_CASE("An approaching craft shares the solver before contact and separates after settling") {
  using namespace flop;
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto a = fixture.game.scene.craft.front();
  const auto b = fixture.approach(1.5, 12, 1.5);
  const auto session_a = universe.open_control(a).value();
  std::optional<ControlSessionId> session_b;
  SECTION("two controlled craft merge and split into their own solvers") {
    session_b = universe.open_control(b).value();
    auto &session = *universe.control(*session_b);
    // Keep the encounter unpowered while exercising control state across regrouping.
    session.submit(
        SetPluginEnabled{
            {craft::PartId("neighbor-1-engine"), craft::PluginId("neighbor-1-motor")}, false
        }
    );
    session.submit(
        SetPluginEnabled{
            {craft::PartId("neighbor-1-pod"), craft::PluginId("neighbor-1-wheel")}, false
        }
    );
    session.submit(SetThrottle{0.4});
    session.submit(ToggleAutoSteer{});
    session.submit(SelectAutoSteerHold{craft::AutoSteerMode::maneuver, 0});
    session.submit(SetManeuverGuidance{Vec2d{1, 0}});
  }
  SECTION("an uncontrolled neighbor joins and leaves") {}
  const auto advance = [&] {
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
  };
  advance();
  const auto *solver_a = UniversePhysicsAccess::neighborhood(universe, a);
  const auto *solver_b = UniversePhysicsAccess::neighborhood(universe, b);
  const auto *craft_a = &universe.craft(a);
  const auto *craft_b = &universe.craft(b);
  const auto *const control_b = session_b ? universe.control(*session_b) : nullptr;
  const auto *const pod_b = craft_b->find_auto_steer_command();
  REQUIRE(pod_b);
  REQUIRE(solver_a);
  REQUIRE(static_cast<bool>(solver_b) == session_b.has_value());
  CHECK(solver_a != solver_b);
  const auto weld_impulse_change = [](const std::vector<Vec2d> &before,
                                      const std::vector<Vec2d> &after) {
    REQUIRE(before.size() == after.size());
    double peak{};
    for (std::size_t index = 0; index < before.size(); ++index)
      peak = std::max(peak, (after[index] - before[index]).length() * NOMINAL_STEP_SEC / 4);
    return peak;
  };

  double merge_impulse_change = 0;
  const physics::PhysicsNeighborhood *shared = nullptr;
  for (int tick = 0; tick < 150; ++tick) {
    const auto before = solver_b ? solver_b->weld_constraint_forces(b) : std::vector<Vec2d>{};
    advance();
    shared = UniversePhysicsAccess::neighborhood(universe, a);
    if (shared == UniversePhysicsAccess::neighborhood(universe, b)) {
      REQUIRE(shared);
      if (session_b)
        merge_impulse_change = weld_impulse_change(before, shared->weld_constraint_forces(b));
      break;
    }
  }
  REQUIRE(shared);
  REQUIRE(shared->contains(a));
  REQUIRE(shared->contains(b));
  CHECK(shared == solver_a);
  CHECK_FALSE(shared->had_contact_impulse(b));
  const auto check_identity = [&] {
    CHECK(universe.craft_count() == 2);
    CHECK(&universe.craft(a) == craft_a);
    CHECK(&universe.craft(b) == craft_b);
    CHECK(universe.session_for_craft(a) == session_a);
    CHECK(universe.session_for_craft(b) == session_b.value_or(ControlSessionId::invalid));
    if (session_b) {
      REQUIRE(universe.control(*session_b) == control_b);
      CHECK(control_b->attached());
      REQUIRE(craft_b->find_auto_steer_command() == pod_b);
      CHECK_FALSE(pod_b->auto_steer_enabled());
    }
    CHECK(universe.craft(a).control().throttle() == 0);
    CHECK(universe.craft(b).control().throttle() == 0.0);
  };
  check_identity();

  for (int tick = 0; tick < 120 && !shared->had_contact_impulse(b); ++tick) {
    advance();
    REQUIRE(UniversePhysicsAccess::neighborhood(universe, b) == shared);
  }
  REQUIRE(shared->had_contact_impulse(a));
  REQUIRE(shared->had_contact_impulse(b));
  // Separate the assemblies by applying an outward impulse distributed by part mass.
  const auto offset = shared->assembly_motion(b).center_of_mass.position -
                      shared->assembly_motion(a).center_of_mass.position;
  const auto direction = offset / offset.length();
  for (const auto id : {a, b}) {
    auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
    const auto acceleration = direction * ((id == a ? -8 : 8) / NOMINAL_STEP_SEC);
    for (std::size_t part = 0; part < craft.parts().size(); ++part) {
      const auto angle = shared->part_state(id, part).pose.angle_rad;
      const auto mass = craft.resources().part_mass_kg(craft.parts()[part]);
      craft.newtonian().apply_force_at_part(part, {}, acceleration.rotate(-angle) * mass);
    }
  }
  double split_impulse_change = 0;
  bool split = false;
  for (int tick = 0; tick < 480; ++tick) {
    const auto before = shared->weld_constraint_forces(b);
    advance();
    const auto *destination = UniversePhysicsAccess::neighborhood(universe, b);
    if (destination == shared) continue;
    if (session_b) {
      REQUIRE(destination);
      split_impulse_change = weld_impulse_change(before, destination->weld_constraint_forces(b));
      CHECK(destination->contains(b));
      CHECK_FALSE(destination->contains(a));
    } else {
      CHECK_FALSE(destination);
    }
    split = true;
    break;
  }
  REQUIRE(split);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, a) == shared);
  CHECK_FALSE(shared->contains(b));
  check_identity();
  CAPTURE(merge_impulse_change, split_impulse_change);
  CHECK(std::isfinite(merge_impulse_change));
  CHECK(std::isfinite(split_impulse_change));
}

TEST_CASE("Blocked rails preflight preserves two live neighborhoods and held input") {
  using namespace flop::world;
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  const auto session_a = universe.open_control(a).value();
  const auto session_b = universe.open_control(b).value();
  REQUIRE(universe.step().advanced);

  const auto *local_a = UniversePhysicsAccess::neighborhood(universe, a);
  const auto *local_b = UniversePhysicsAccess::neighborhood(universe, b);
  REQUIRE(local_a);
  REQUIRE(local_b);
  REQUIRE(local_a != local_b);
  const auto parts_a = local_a->part_states(a);
  const auto parts_b = local_b->part_states(b);
  const auto mass_a = universe.craft(a).mass_properties().total_mass_kg;
  const auto mass_b = universe.craft(b).mass_properties().total_mass_kg;
  auto invalid = flop::test::powered_stack("overflow-");
  const auto largest = std::numeric_limits<double>::max();
  invalid.orbit->state.position = {largest, largest};
  const auto bad = universe.add_craft(std::move(invalid), flop::test::stack_types());
  universe.control(session_a)->hold({0.5, 0, 0});
  universe.control(session_b)->hold({0.5, 0, 0});
  const auto ut = universe.ut_sec();

  const auto result = UniverseTickAccess::step(universe, UniverseTickAccess::interval);
  REQUIRE(result.blocked);
  CHECK(result.blocked->craft_id == bad);
  CHECK_FALSE(result.advanced);
  CHECK(universe.ut_sec() == ut);
  CHECK(UniversePhysicsAccess::neighborhood(universe, a) == local_a);
  CHECK(UniversePhysicsAccess::neighborhood(universe, b) == local_b);
  CHECK(local_a->snapshot().origin.epoch == ut);
  CHECK(local_b->snapshot().origin.epoch == ut);
  CHECK(local_a->part_state(a, 0).pose.position_meters == parts_a.front().pose.position_meters);
  CHECK(local_a->part_state(a, 0).velocity_m_per_s == parts_a.front().velocity_m_per_s);
  CHECK(local_b->part_state(b, 0).pose.position_meters == parts_b.front().pose.position_meters);
  CHECK(local_b->part_state(b, 0).velocity_m_per_s == parts_b.front().velocity_m_per_s);
  CHECK(universe.craft(a).mass_properties().total_mass_kg == mass_a);
  CHECK(universe.craft(b).mass_properties().total_mass_kg == mass_b);
  CHECK(universe.craft(a).control().throttle() == 0);
  CHECK(universe.craft(b).control().throttle() == 0);
  CHECK(universe.control(session_a)->held().throttle_set == 0.5);
  CHECK(universe.control(session_b)->held().throttle_set == 0.5);
}

TEST_CASE("A blocked neighborhood frame leaves the other solver membership intact") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto a = fixture.game.scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  REQUIRE(universe.open_control(a));
  REQUIRE(universe.open_control(b));
  REQUIRE(universe.step().advanced);

  const auto *local_a = UniversePhysicsAccess::neighborhood(universe, a);
  const auto *local_b = UniversePhysicsAccess::neighborhood(universe, b);
  REQUIRE(local_a);
  REQUIRE(local_b);
  REQUIRE(local_a != local_b);

  const auto neighbor = fixture.approach(0, 0, 3);
  const PhysicsSettings settings;
  UniversePhysicsAccess::install_geometry(
      universe, neighbor, universe.craft(neighbor).part_colliders()
  );
  const auto ut = universe.ut_sec();
  auto invalid_seed = local_b->snapshot().origin;
  const auto largest = std::numeric_limits<double>::max();
  invalid_seed.state.position = {largest, largest};
  auto original = UniversePhysicsAccess::replace_frame(
      universe, b, ComovingFrame(invalid_seed, settings.recenter)
  );

  const auto blocked = UniverseTickAccess::tick(universe, NOMINAL_STEP_SEC);
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->craft_id == b);
  CHECK(blocked.blocked->reason == TickBlockReason::incomplete_coverage);
  CHECK(universe.ut_sec() == ut);
  CHECK(local_a->snapshot().origin.epoch == ut);
  CHECK(local_b->snapshot().origin.epoch == ut);
  CHECK_FALSE(local_a->contains(neighbor));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, neighbor));

  (void)UniversePhysicsAccess::replace_frame(universe, b, std::move(original));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, NOMINAL_STEP_SEC).blocked);
  CHECK(UniversePhysicsAccess::neighborhood(universe, neighbor) == local_a);
}

TEST_CASE("One frozen craft preserves its committed state while a separate solver burns") {
  using namespace flop::world;
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  const auto a = scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.x += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  const auto session_a = universe.open_control(a).value();
  const auto session_b = universe.open_control(b).value();
  REQUIRE(universe.step().advanced);
  const auto *local_a = UniversePhysicsAccess::neighborhood(universe, a);
  const auto *local_b = UniversePhysicsAccess::neighborhood(universe, b);
  REQUIRE(local_a);
  REQUIRE(local_b);
  REQUIRE(local_a != local_b);
  const auto before = universe.sample_live_craft(b).value();
  const auto mass_a = universe.craft(a).mass_properties().total_mass_kg;
  const auto mass_b = universe.craft(b).mass_properties().total_mass_kg;
  const auto *identity = &universe.craft(b);

  // A working trajectory can fail after the previous epoch was committed.
  auto bad_seed = universe.craft(b).orbit_state();
  const auto largest = std::numeric_limits<double>::max();
  bad_seed.state.position = {largest, largest};
  UniverseTickAccess::install_seed(universe, b, bad_seed);
  universe.control(session_a)->hold({0.5, 0, 0});
  universe.control(session_b)->hold({0.5, 0, 0});

  const auto step = universe.step();
  REQUIRE_FALSE(step.blocked);
  REQUIRE(step.advanced);
  const auto freeze = std::ranges::find_if(step.facts, [](const auto &fact) {
    return std::holds_alternative<FrozenCraft>(fact);
  });
  REQUIRE(freeze != step.facts.end());
  const auto &frozen = std::get<FrozenCraft>(*freeze);
  CHECK(frozen.failure.craft_id == b);
  CHECK(frozen.failure.reason == TickBlockReason::invalid_trajectory);
  CHECK(frozen.last_valid_ut_sec == before.ut_sec);
  CHECK(universe.ut_sec() == Catch::Approx(before.ut_sec + NOMINAL_STEP_SEC));
  CHECK(universe.craft_is_frozen(b));
  CHECK(universe.sample_live_craft(b)->state == before.state);
  CHECK(universe.craft(b).orbit_state() == bad_seed);
  CHECK(&universe.craft(b) == identity);
  CHECK(universe.session_for_craft(b) == session_b);
  CHECK(universe.control(session_b)->held().throttle_set == 0.5);
  CHECK(universe.craft(b).mass_properties().total_mass_kg == mass_b);
  CHECK(universe.craft(a).mass_properties().total_mass_kg < mass_a);
  CHECK(UniversePhysicsAccess::neighborhood(universe, a) == local_a);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, b));
  const double horizon = universe.ut_sec() + 0.25;
  const auto checkpoint = UniversePhysicsAccess::encounter_envelope(universe, b, horizon);
  REQUIRE(checkpoint);

  const auto retry = universe.step();
  REQUIRE_FALSE(retry.blocked);
  REQUIRE(retry.advanced);
  CHECK(std::ranges::any_of(retry.facts, [&](const auto &fact) {
    const auto *recovered = std::get_if<RecoveredCraft>(&fact);
    return recovered && recovered->craft_id == b;
  }));
  CHECK_FALSE(universe.craft_is_frozen(b));
  const auto awake = UniversePhysicsAccess::encounter_envelope(universe, b, horizon);
  REQUIRE(awake);
  const auto root = universe.origin_id("Sun");
  CHECK(awake->center.approx(universe.sample_live_craft(b, root)->state.position));
  CHECK(awake->center != checkpoint->center);
  CHECK(&universe.craft(b) == identity);
  CHECK(universe.session_for_craft(b) == session_b);
  CHECK_FALSE(universe.control(session_b)->held().throttle_set);
  CHECK(universe.craft(b).mass_properties().total_mass_kg < mass_b);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, b));
  CHECK(UniversePhysicsAccess::neighborhood(universe, b) != local_a);
}

TEST_CASE("Game retries after a blocked frame without carrying the previous batch debt") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto id = fixture.game.scene.craft.front();
  REQUIRE(universe.open_control(id));
  REQUIRE(fixture.advance(NOMINAL_STEP_SEC).completed_steps == 1);
  const auto *local = UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(local);
  const auto ut = universe.ut_sec();
  auto invalid_seed = local->snapshot().origin;
  const auto largest = std::numeric_limits<double>::max();
  invalid_seed.state.position = {largest, largest};
  const PhysicsSettings settings;
  auto original = UniversePhysicsAccess::replace_frame(
      universe, id, ComovingFrame(invalid_seed, settings.recenter)
  );

  const auto blocked = fixture.advance(3.5 * NOMINAL_STEP_SEC);
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->craft_id == id);
  CHECK(blocked.due_steps == 3);
  CHECK(blocked.completed_steps == 0);
  CHECK(universe.ut_sec() == ut);

  (void)UniversePhysicsAccess::replace_frame(universe, id, std::move(original));
  const auto partial = fixture.advance(0.51 * NOMINAL_STEP_SEC);
  CHECK_FALSE(partial.blocked);
  CHECK(partial.due_steps == 0);
  CHECK(universe.ut_sec() == ut);
  const auto next = fixture.advance(0.5 * NOMINAL_STEP_SEC);
  CHECK_FALSE(next.blocked);
  CHECK(next.due_steps == 1);
  CHECK(next.completed_steps == 1);
  CHECK(universe.ut_sec() == Catch::Approx(ut + NOMINAL_STEP_SEC));
}

TEST_CASE("At Box2D capacity an idle shadow releases its slot and wakes on demand") {
  using namespace flop::world;
  using flop::physics::PhysicsNeighborhood;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto id = fixture.game.scene.craft.front();
  const auto session = universe.open_control(id).value();
  const auto &craft = universe.craft(id);
  const CoordFrameSnapshot frame{craft.orbit_state()};
  std::vector<std::unique_ptr<PhysicsNeighborhood>> other_worlds;
  for (int slot = 0; slot < 127; ++slot)
    other_worlds.push_back(
        std::make_unique<PhysicsNeighborhood>(universe.orbital_origins(), frame)
    );
  REQUIRE_FALSE(PhysicsNeighborhood::at_world_capacity());

  for (int i = 0; i < 175; ++i)
    REQUIRE(universe.step().advanced);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, id));
  CHECK(PhysicsNeighborhood::at_world_capacity());
  for (int i = 0; i < 15; ++i)
    REQUIRE(universe.step().advanced);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, id));
  CHECK_FALSE(PhysicsNeighborhood::at_world_capacity());
  REQUIRE(universe.step().advanced);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, id));
  CHECK(universe.session_for_craft(id) == session);

  SECTION("held actuation wakes the shadow before the engine applies thrust") {
    universe.control(session)->hold({0.5, 0, 0});
    const auto mass = craft.mass_properties().total_mass_kg;
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    REQUIRE(result.advanced);
    CHECK(UniversePhysicsAccess::neighborhood(universe, id));
    CHECK(UniversePhysicsAccess::authoritative(universe, id));
    CHECK(craft.mass_properties().total_mass_kg < mass);
    CHECK(universe.session_for_craft(id) == session);
  }

  SECTION("an approaching craft wakes the shadow into the encounter solver") {
    const auto other = fixture.approach(0, 0, 4);
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    const auto *local = UniversePhysicsAccess::neighborhood(universe, id);
    REQUIRE(local);
    CHECK(local->contains(other));
    CHECK(universe.session_for_craft(id) == session);
  }
}

TEST_CASE("Warp publishes every limiting craft and pair in subject order") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto a = fixture.game.scene.craft.front();
  auto remote = flop::test::powered_stack("remote-");
  remote.orbit->state.position.y += 40000;
  const auto b = universe.add_craft(std::move(remote), flop::test::stack_types());
  const auto [first, second] = fixture.distant_pair(0);
  REQUIRE(universe.open_control(first));
  submit_craft(universe, a, SetThrottle{0.5});
  submit_craft(universe, b, SetThrottle{0.5});
  universe.submit(StepWarp{5});
  const auto result = universe.step(StepRequest::service);
  REQUIRE_FALSE(result.blocked);
  CHECK(universe.warp().warp == 20);
  const auto &limits = universe.warp().limits;
  REQUIRE(limits.size() == 3);
  CHECK(limits[0].first == a);
  CHECK_FALSE(limits[0].second);
  CHECK(limits[0].reason == WarpLimitReason::actuation);
  CHECK(limits[1].first == b);
  CHECK_FALSE(limits[1].second);
  CHECK(limits[1].reason == WarpLimitReason::actuation);
  CHECK(limits[2].first == first);
  CHECK(limits[2].second == second);
  CHECK(limits[2].reason == WarpLimitReason::interaction);
  for (const auto &limit : limits) {
    CHECK(limit.ceiling == 20);
    CHECK(Universe::warp_ladder()[limit.ceiling_index] == limit.ceiling);
  }

  submit_craft(universe, a, SetThrottle{0});
  static_cast<CraftAccess &>(universe).mutable_craft(a)->newtonian().apply_torque_at_part(0, 1);
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(universe.warp().limits.size() == 3);
  CHECK(universe.warp().limits[0].first == a);
  CHECK(universe.warp().limits[0].reason == WarpLimitReason::pending_part_load);
}

TEST_CASE("An unrelated burn keeps its cadence through a passive encounter") {
  using namespace flop::world;
  WarpFixture fixture;
  auto &universe = *fixture.game.scene.universe;
  const auto burning = fixture.game.scene.craft.front();
  const auto [first, second] = fixture.distant_pair(0.5);
  submit_craft(universe, burning, SetThrottle{0.5});
  universe.submit(StepWarp{4});
  const auto result = universe.step();
  REQUIRE_FALSE(result.blocked);
  REQUIRE(result.advanced);
  CHECK(universe.warp().warp == 20);
  CHECK_FALSE(find_fact<PhysicsStop>(result));
  WarpFixture reference;
  auto &reference_world = *reference.game.scene.universe;
  const auto reference_burn = reference.game.scene.craft.front();
  submit_craft(reference_world, reference_burn, SetThrottle{0.5});
  reference_world.submit(StepWarp{4});
  REQUIRE_FALSE(reference_world.step().blocked);
  CHECK(universe.ut_sec() == reference_world.ut_sec());
  CHECK(
      universe.craft(burning).mass_properties().total_mass_kg ==
      reference_world.craft(reference_burn).mass_properties().total_mass_kg
  );
  CHECK(
      universe.sample_live_craft(burning)->state.velocity ==
      reference_world.sample_live_craft(reference_burn)->state.velocity
  );
  const auto *burn_solver = UniversePhysicsAccess::neighborhood(universe, burning);
  const auto *encounter = UniversePhysicsAccess::neighborhood(universe, first);
  REQUIRE(burn_solver);
  REQUIRE(encounter);
  CHECK(burn_solver != encounter);
  CHECK(UniversePhysicsAccess::neighborhood(universe, second) == encounter);
  CHECK(UniversePhysicsAccess::authoritative(universe, burning));
  CHECK(universe.craft(burning).control().throttle() == 0.5);
}

TEST_CASE("Rapid descents advance through impact and build the flight view") {
  using namespace flop;
  using namespace flop::world;
  app::Game game;
  game.scene = flop::test::orbital_scene(true);
  auto &universe = *game.scene.universe;
  const auto id = game.scene.craft.front();
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
  craft.newtonian().set_solved_attitude(0, 0, 0);
  double descent_m_per_s = 160;
  bool burn = false;
  SECTION("freefall") {}
  SECTION("burn from startup") {
    burn = true;
  }
  SECTION("faster powered approach") {
    burn = true;
    descent_m_per_s = 1000;
  }
  UniverseTickAccess::install_seed(
      universe,
      id,
      {0, {{0, 3000500}, {-318.167, -descent_m_per_s}}, universe.origin_id("Hamswell")}
  );
  UniverseTickAccess::publish_at_current_ut(universe);
  REQUIRE(universe.open_control(id));
  if (burn) submit_craft(universe, id, SetThrottle{1});
  view::camera::State camera{id};
  int impacts = 0;
  int frames_after_impact = 0;
  for (int frame = 0; frame < 270 && frames_after_impact < 6; ++frame) {
    const auto result = game.advance(NOMINAL_STEP_SEC, false);
    INFO((result.blocked ? result.blocked->detail : ""));
    REQUIRE_FALSE(result.blocked);
    camera.advance_shake(universe, {1280, 720}, NOMINAL_STEP_SEC);
    for (const auto &fact : result.facts) {
      if (const auto *contact = std::get_if<TerrainContact>(&fact);
          contact && contact->part.craft == id && contact->first_impact)
        ++impacts;
    }
    if (impacts) {
      ++frames_after_impact;
      const auto view = flop::view::build_flight(
          camera, {universe, id, game.scene.body_visuals, &universe.particles()}
      );
      CHECK_FALSE(view.sprites.empty());
    }
  }
  CHECK(impacts == 1);
  CHECK(frames_after_impact == 6);
}

TEST_CASE("A paused reference click updates the display without enabling autosteer") {
  using namespace flop;
  WarpFixture fixture;
  auto &game = fixture.game;
  auto &universe = *game.scene.universe;
  const auto id = game.scene.craft.front();
  input::PilotController pilot;
  view::ViewState views;
  REQUIRE(
      app::switch_active_craft(game.scene, pilot, views, id).status ==
      app::CraftSwitch::Status::changed
  );
  const auto &vehicle = universe.craft(id);
  REQUIRE(vehicle.find_auto_steer_command());
  const bool was_enabled = vehicle.find_auto_steer_command()->auto_steer_enabled();
  view::RoutedInput input;
  input.commands.emplace_back(world::CraftCommand{world::ToggleVelocityReference{}});
  input.commands.emplace_back(world::CraftCommand{world::ToggleAltitudeReference{}});
  input.commands.emplace_back(world::CraftCommand{world::ToggleAutoSteer{}});
  game.paused = true;
  app::apply_control_input(universe, pilot, input, true);
  const auto update = game.advance(0, false);
  CHECK(update.commands.size() == 2);
  CHECK(vehicle.velocity_reference() == craft::VelocityReference::surface);
  CHECK(vehicle.altitude_reference() == craft::AltitudeReference::terrain);
  CHECK(vehicle.find_auto_steer_command()->auto_steer_enabled() == was_enabled);
}

TEST_CASE("Only automatic orbital to surface switching changes a free flight camera") {
  using namespace flop;
  using view::camera::Reference;
  world::Universe world({
      .bodies = {{"Hamswell", 1000, 100, 100, {}}},
      .resources = test::orbital_system().resources,
  });
  auto config = test::powered_stack("camera-");
  config.orbit->state = {{11200, 0}, {0, 100}};
  const auto id = world.add_craft(config, test::stack_types());
  auto &vehicle = world.crafts().front();
  const auto origin = world.origin_id("Hamswell");
  const auto publish_at = [&](double radius_meters) {
    UniverseTickAccess::install_seed(
        world, id, {world.ut_sec(), {{radius_meters, 0}, {0, 100}}, origin}
    );
    UniverseTickAccess::publish_at_current_ut(world);
  };
  view::ViewState views;
  views.flight.subject = views.map.subject = id;
  views.flight.camera.focus_on(id);
  views.map.camera.focus_on(id);
  views.map.camera.convert_reference(Reference::surface, world);
  const auto original_map = views.map.camera.reference();
  const auto apply = [&](std::uint64_t previous) {
    app::apply_automatic_reference_camera(views, world, id, previous);
    CHECK(views.map.camera.reference() == original_map);
  };

  SECTION("a committed descent switches the free flight view") {
    UniverseTickAccess::install_seed(world, id, {world.ut_sec(), {{11200, 0}, {-100, 40}}, origin});
    UniverseTickAccess::publish_at_current_ut(world);
    const auto previous = world.automatic_surface_reference_revision(id);
    REQUIRE_FALSE(UniverseTickAccess::tick(world, 3).blocked);
    REQUIRE(world.sample_live_craft(id)->state.position.length() < 11000);
    REQUIRE(vehicle.velocity_reference() == craft::VelocityReference::surface);
    REQUIRE(world.automatic_surface_reference_revision(id) == previous + 1);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::surface);
  }
  SECTION("automatic descent changes flight view even when map is active") {
    views.active = view::ViewMode::map;
    const auto previous = world.automatic_surface_reference_revision(id);
    publish_at(10900);
    REQUIRE(vehicle.velocity_reference() == craft::VelocityReference::surface);
    REQUIRE(world.automatic_surface_reference_revision(id) == previous + 1);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::surface);
  }
  SECTION("a descent remains observable if an ascent follows in the same batch") {
    const auto previous = world.automatic_surface_reference_revision(id);
    publish_at(10900);
    publish_at(11100);
    REQUIRE(vehicle.velocity_reference() == craft::VelocityReference::orbital);
    REQUIRE(world.automatic_surface_reference_revision(id) == previous + 1);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::surface);
  }
  SECTION("descending while already surface does not change the camera") {
    vehicle.set_velocity_reference(craft::VelocityReference::surface);
    const auto previous = world.automatic_surface_reference_revision(id);
    publish_at(10900);
    CHECK(world.automatic_surface_reference_revision(id) == previous);
    CHECK(vehicle.altitude_reference() == craft::AltitudeReference::terrain);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::free);
  }
  SECTION("existing surface or craft flight view remains unchanged") {
    const auto reference = GENERATE(Reference::surface, Reference::craft);
    views.flight.camera.convert_reference(reference, world);
    const auto previous = world.automatic_surface_reference_revision(id);
    publish_at(10900);
    REQUIRE(world.automatic_surface_reference_revision(id) == previous + 1);
    apply(previous);
    CHECK(views.flight.camera.reference() == reference);
  }
  SECTION("manual switches do not change the camera") {
    const auto session = world.open_control(id);
    REQUIRE(session);
    const auto previous = world.automatic_surface_reference_revision(id);
    world.control(*session)->submit(world::ToggleVelocityReference{});
    world.control(*session)->submit(world::ToggleAltitudeReference{});
    REQUIRE_FALSE(world.step(world::StepRequest::service).blocked);
    REQUIRE(vehicle.velocity_reference() == craft::VelocityReference::surface);
    REQUIRE(vehicle.altitude_reference() == craft::AltitudeReference::terrain);
    CHECK(world.automatic_surface_reference_revision(id) == previous);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::free);
  }
  SECTION("automatic ascent leaves free and surface flight views unchanged") {
    const auto reference = GENERATE(Reference::free, Reference::surface);
    publish_at(10900);
    views.flight.camera.convert_reference(reference, world);
    const auto previous = world.automatic_surface_reference_revision(id);
    publish_at(11100);
    REQUIRE(vehicle.velocity_reference() == craft::VelocityReference::orbital);
    CHECK(world.automatic_surface_reference_revision(id) == previous);
    apply(previous);
    CHECK(views.flight.camera.reference() == reference);
  }
  SECTION("another craft's automatic switch does not change this flight view") {
    auto other_config = test::powered_stack("other-");
    other_config.orbit->state = {{0, 11200}, {-100, 0}};
    const auto other = world.add_craft(other_config, test::stack_types());
    auto &other_craft = *(world.crafts().begin() + 1);
    const auto previous = world.automatic_surface_reference_revision(id);
    UniverseTickAccess::install_seed(
        world, other, {world.ut_sec(), {{0, 10900}, {-100, 0}}, origin}
    );
    UniverseTickAccess::publish_at_current_ut(world);
    REQUIRE(other_craft.velocity_reference() == craft::VelocityReference::surface);
    apply(previous);
    CHECK(views.flight.camera.reference() == Reference::free);
  }
}

TEST_CASE("Selecting a craft resets its reference mode to the scenario") {
  using namespace flop;
  using craft::AltitudeReference;
  using craft::VelocityReference;
  auto scene = flop::test::orbital_scene();
  auto &universe = *scene.universe;
  const auto above = scene.craft.front();
  // Hamswell has radius 3e6, so a craft within 3.01e6 of its center is below
  // the ten kilometer boundary.
  auto below_config = flop::test::powered_stack("below-");
  below_config.orbit->state = {{3'005'000, 0}, {0, 100}};
  const auto below = universe.add_craft(std::move(below_config), flop::test::stack_types());
  scene.craft.push_back(below);

  // a newly added craft keeps its authored default until it is selected
  CHECK(universe.craft(below).velocity_reference() == VelocityReference::orbital);

  input::PilotController pilot;
  view::ViewState views;
  const auto select = [&](world::CraftId id) {
    return app::switch_active_craft(scene, pilot, views, id);
  };

  // selecting the above-boundary craft resets it to orbital even after a manual override
  static_cast<world::CraftAccess &>(universe).mutable_craft(above)->set_velocity_reference(
      VelocityReference::surface
  );
  static_cast<world::CraftAccess &>(universe).mutable_craft(above)->set_altitude_reference(
      AltitudeReference::terrain
  );
  REQUIRE(select(above).status == app::CraftSwitch::Status::changed);
  CHECK(universe.craft(above).velocity_reference() == VelocityReference::orbital);
  CHECK(universe.craft(above).altitude_reference() == AltitudeReference::datum);
  // the flight camera keeps the free view for an above-boundary craft
  CHECK(views.flight.camera.reference() == view::camera::Reference::free);

  // a manual override on the below-boundary craft, then selecting it resets to surface
  static_cast<world::CraftAccess &>(universe).mutable_craft(below)->set_velocity_reference(
      VelocityReference::orbital
  );
  static_cast<world::CraftAccess &>(universe).mutable_craft(below)->set_altitude_reference(
      AltitudeReference::datum
  );
  REQUIRE(select(below).status == app::CraftSwitch::Status::changed);
  CHECK(universe.craft(below).velocity_reference() == VelocityReference::surface);
  CHECK(universe.craft(below).altitude_reference() == AltitudeReference::terrain);
  // the flight camera follows the scenario into the surface view below the boundary
  CHECK(views.flight.camera.reference() == view::camera::Reference::surface);

  // switching back to the above-boundary craft returns the camera to free view;
  // the surface to free reset applies on selection even though a natural ascent
  // across the boundary would leave the surface view in place
  REQUIRE(select(above).status == app::CraftSwitch::Status::changed);
  CHECK(universe.craft(above).velocity_reference() == VelocityReference::orbital);
  CHECK(views.flight.camera.reference() == view::camera::Reference::free);
}
