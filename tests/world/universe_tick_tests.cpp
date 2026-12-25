// world stepping and explicit control handoff

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <tuple>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game.hpp"
#include "flop/craft/config.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/physics_neighborhood.hpp"
#include "flop/view/view_state.hpp"
#include "flop/world/command_router.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/universe.hpp"

#include "support/detailed_collision_fixture.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::craft::CraftConfig;
using flop::craft::CraftOrbitState;
using flop::craft::PartTypeConfig;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;
using flop::craft::plugin::CommandConfig;
using flop::craft::plugin::EngineConfig;
using flop::craft::plugin::ResourceConfig;
using flop::craft::plugin::ResourcePlugin;
using flop::orbit::UniversalPropagator;
using flop::world::AppliedSOICrossing;
using flop::world::BodyConfig;
using flop::world::BodyOrbitConfig;
using flop::world::CommandRouter;
using flop::world::ControlSessionId;
using flop::world::CraftId;
using flop::world::HeldInput;
using flop::world::TickBlockReason;
using flop::world::Universe;
using flop::world::UniverseConfig;

flop::world::BodyConfig root_body() {
  return {"Hamswell", 1.5e6, 4 * 9.8, 86400, {}};
}

std::vector<ResourceTypeConfig> resource_types() {
  return {{"NTO", "N2O4", 1.0, ResourceFlow::stage}};
}

// a pod with a command plugin, and an engine that carries its own propellant so
// a powered step burns fuel without needing crossfeed attachments
std::vector<PartTypeConfig> craft_types() {
  return {
      {"Pod", "Pod", 400, true, {}},
      {"Engine", "Engine", 200, true, {}},
  };
}

CraftConfig burn_craft() {
  CraftConfig config{
      "Burner",
      CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {0.0, 0.0},
      {
          {"Pod", "pod", "Pod", {0, 0}, 0, {}, {{"CommandPlugin", true, CommandConfig{}}}},
          {"Engine",
           "engine",
           "Engine",
           {0, -2},
           0,
           {},
           {{"EnginePlugin", true, EngineConfig{.isp_sec = 100.0, .thrust_newtons = 980.0, .propellant_ratio = {{"NTO", 1.0}}, .nozzle_angle_rad = std::numbers::pi / 2}},
            {"ResourceContainerPlugin",
             true,
             ResourceConfig{{{"NTO", 100.0}}, {{"NTO", 100.0}}, {}}}}},
      },
  };
  config.plugins_resolved = true;
  return config;
}

CraftConfig steering_burn_craft() {
  auto config = burn_craft();
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, flop::craft::plugin::ReactionWheelConfig{40.0}}
  );
  return config;
}

BodyConfig crossing_root() {
  return {"Hamswell", 1000, 100, 100, {}};
}

BodyConfig crossing_moon() {
  return {"Moon", 100, 5, 100, BodyOrbitConfig{"Hamswell", 10000, 0, 0, 0, 0}};
}

CraftConfig approaching_craft(double y) {
  auto config = burn_craft();
  config.orbit->state = {{10075, y}, {0, 140}};
  config.initial_attitude = {0.1, 175.0};
  return config;
}

double tank_fuel(const flop::craft::Craft &craft) {
  for (const auto &plugin : craft.part("engine").installed_plugins()) {
    if (auto *tank = dynamic_cast<const ResourcePlugin *>(plugin.get())) {
      return tank->find_slot("NTO")->amount_units;
    }
  }
  return -1;
}

// Open (or reuse) a session on a craft and apply held input (throttle delta and steering)
// through it, as a pilot would. Returns the session id for reuse.
ControlSessionId hold_input(
    Universe &universe, CraftId craft, double throttle_delta, double steering
) {
  auto id = universe.session_for_craft(craft);
  if (id == ControlSessionId::invalid) {
    const auto opened = universe.open_control(craft);
    REQUIRE(opened);
    id = *opened;
  }
  universe.control(id)->hold(HeldInput{std::nullopt, throttle_delta, steering});
  return id;
}

// Open (or reuse) a session and submit one throttle set command through it.
void submit_throttle(Universe &universe, CraftId craft, double throttle) {
  auto id = universe.session_for_craft(craft);
  if (id == ControlSessionId::invalid) {
    const auto opened = universe.open_control(craft);
    REQUIRE(opened);
    id = *opened;
  }
  universe.control(id)->submit(flop::world::SetThrottle{throttle});
}

void advance(Universe &universe, int steps) {
  for (int i = 0; i < steps; ++i) {
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    REQUIRE(result.advanced);
  }
}

struct ShadowFlight {
  Universe world{
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  };
  CraftId id;
  ControlSessionId session;

  explicit ShadowFlight(double orbital_speed = 5000) {
    auto config = steering_burn_craft();
    config.parts.resize(1);
    config.orbit->state.velocity.y = orbital_speed;
    config.initial_attitude = {0.2, 0.14};
    config.parts.front().plugins.front() = {
        "CommandPlugin", true, CommandConfig{.auto_steerable = true}
    };
    auto types = craft_types();
    types.front().colliders.polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}};
    id = world.add_craft(std::move(config), types);
    REQUIRE(world.open_control(id));
    session = world.session_for_craft(id);
  }

  [[nodiscard]] bool resident() const {
    return UniversePhysicsAccess::neighborhood(world, id) != nullptr;
  }
};

} // namespace

TEST_CASE("Quiet orbital shadows use real time at controllable warp") {
  ShadowFlight flight;
  SECTION("at normal speed") {
    CHECK(flight.world.warp().warp == 1);
  }
  SECTION("at accelerated speed") {
    flight.world.submit(flop::world::StepWarp{4});
    REQUIRE_FALSE(flight.world.step(flop::world::StepRequest::service).blocked);
    REQUIRE(flight.world.warp().warp == 20);
  }
  advance(flight.world, 175);
  REQUIRE(flight.resident());
  advance(flight.world, 15);
  CHECK_FALSE(flight.resident());
  advance(flight.world, 20);
  CHECK_FALSE(flight.resident());
  CHECK(flight.world.session_for_craft(flight.id) == flight.session);
}

TEST_CASE("Intermittent steering restarts the orbital shadow grace interval") {
  ShadowFlight flight;
  advance(flight.world, 175);
  REQUIRE(flight.resident());
  hold_input(flight.world, flight.id, 0, 1);
  advance(flight.world, 1);
  CHECK(flight.world.craft(flight.id).control().steering() == 1);
  hold_input(flight.world, flight.id, 0, 0);
  advance(flight.world, 175);
  CHECK(flight.resident());
  advance(flight.world, 45);
  CHECK_FALSE(flight.resident());
}

TEST_CASE("Pending part loads and residual motion restart orbital shadow grace") {
  ShadowFlight flight;
  advance(flight.world, 175);
  REQUIRE(flight.resident());
  auto &world = UniversePhysicsAccess::resident(flight.world, flight.id).world;
  SECTION("a pending torque") {
    flight.world.crafts().front().newtonian().apply_torque_at_part(0, 100);
  }
  SECTION("a residual translation") {
    world.apply_rigid_increment(flight.id, {0.1, 0}, 0);
  }
  SECTION("a residual spin") {
    world.apply_rigid_increment(flight.id, {}, 0.1);
  }
  advance(flight.world, 20);
  CHECK(flight.resident());
  advance(flight.world, 195);
  CHECK_FALSE(flight.resident());
}

TEST_CASE("Orbital residency cycling preserves session configuration and committed rails motion") {
  ShadowFlight warm;
  ShadowFlight cold;
  auto &craft = cold.world.crafts().front();
  auto *pod = craft.find_auto_steer_command();
  REQUIRE(pod);
  pod->set_auto_steer_mode(flop::craft::AutoSteerMode::radial_out);
  pod->set_auto_steer_target(0.75);
  auto *session = cold.world.control(cold.session);
  REQUIRE(session);

  advance(warm.world, 1);
  UniversePhysicsAccess::keep_resident(warm.world, warm.id);
  advance(warm.world, 189);
  advance(cold.world, 190);
  REQUIRE(warm.resident());
  REQUIRE_FALSE(cold.resident());
  REQUIRE_FALSE(UniversePhysicsAccess::authoritative(cold.world, cold.id));
  const auto orbit = craft.orbit_state();
  const auto angle = craft.newtonian().angle_rad();
  const auto momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  const auto &reference = warm.world.craft(warm.id);
  CHECK(orbit == reference.orbit_state());
  CHECK(angle == reference.newtonian().angle_rad());
  CHECK(momentum == reference.newtonian().angular_momentum_kg_m2_per_s());

  REQUIRE(UniversePhysicsAccess::transfer_frame(cold.world, cold.id, {}));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(cold.world, cold.id));
  CHECK(craft.orbit_state() == orbit);
  CHECK(craft.newtonian().angle_rad() == angle);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum);
  CHECK(cold.world.control(cold.session) == session);
  CHECK(session->attached());
  CHECK(craft.control().throttle() == 0);
  CHECK(craft.control().steering() == 0);
  CHECK(pod->auto_steer_mode() == flop::craft::AutoSteerMode::radial_out);
  CHECK(pod->auto_steer_target_rad() == 0.75);
}

TEST_CASE("Detached session expiry is independent of orbital residency") {
  ShadowFlight warm;
  ShadowFlight cold;
  advance(warm.world, 1);
  UniversePhysicsAccess::keep_resident(warm.world, warm.id);
  advance(warm.world, 189);
  advance(cold.world, 190);
  REQUIRE(warm.resident());
  REQUIRE_FALSE(cold.resident());

  for (auto *flight : {&warm, &cold}) {
    auto *session = flight->world.control(flight->session);
    REQUIRE(session);
    session->set_attached(false);
    session->submit(flop::world::SetThrottle{0});
    const auto ut = flight->world.ut_sec();
    CHECK_FALSE(flight->world.step(flop::world::StepRequest::paused).advanced);
    CHECK(flight->world.control(flight->session) == session);
    CHECK_FALSE(session->attached());
    const auto service = flight->world.step(flop::world::StepRequest::service);
    REQUIRE(service.commands.size() == 1);
    CHECK(service.commands.front().session == flight->session);
    CHECK(flight->world.ut_sec() == ut);
    CHECK(flight->world.session_for_craft(flight->id) == ControlSessionId::invalid);
  }
}

TEST_CASE("Cold orbital shadows wake for reattachment, a part load, or a frame request") {
  ShadowFlight flight(1000);
  advance(flight.world, 190);
  REQUIRE_FALSE(flight.resident());
  auto *session = flight.world.control(flight.session);
  REQUIRE(session);

  SECTION("reattachment in the same session") {
    session->set_attached(false);
    session->set_attached(true);
    advance(flight.world, 1);
  }
  SECTION("a pending one-step torque") {
    auto &motion = flight.world.crafts().front().newtonian();
    const auto momentum = motion.angular_momentum_kg_m2_per_s();
    motion.apply_torque_at_part(0, 60);
    advance(flight.world, 1);
    CHECK(motion.angular_momentum_kg_m2_per_s() == Approx(momentum + 1).margin(1e-5));
    CHECK(motion.pending_part_loads().empty());
  }
  SECTION("a requested rotating frame at committed UT") {
    const auto ut = flight.world.ut_sec();
    REQUIRE(UniversePhysicsAccess::transfer_frame(flight.world, flight.id, "Hamswell"));
    const auto &frame = UniversePhysicsAccess::resident(flight.world, flight.id).world.snapshot();
    CHECK(frame.origin.epoch == ut);
    CHECK(frame.angular_velocity_rad_per_s == Approx(2 * std::numbers::pi / 86400));
  }
  CHECK(flight.resident());
  CHECK(flight.world.control(flight.session) == session);
}

TEST_CASE("A dormant controlled craft wakes for its first burn without duplicating fuel") {
  const auto setup = [] {
    auto world = std::make_unique<Universe>(UniverseConfig{
        .bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}});
    auto types = craft_types();
    for (auto &type : types)
      type.colliders.polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}};
    const auto id = world->add_craft(steering_burn_craft(), types);
    REQUIRE(world->open_control(id));
    REQUIRE(world->step().advanced);
    REQUIRE(UniversePhysicsAccess::neighborhood(*world, id));
    return world;
  };
  auto warm = setup();
  auto cold = setup();
  const auto warm_id = warm->craft_ids().front();
  const auto cold_id = cold->craft_ids().front();
  const auto session = cold->session_for_craft(cold_id);
  UniversePhysicsAccess::keep_resident(*warm, warm_id);
  advance(*warm, 190);
  advance(*cold, 190);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(*cold, cold_id));
  CHECK(cold->session_for_craft(cold_id) == session);
  const double initial_fuel = tank_fuel(cold->craft(cold_id));
  submit_throttle(*warm, warm_id, 0.5);
  submit_throttle(*cold, cold_id, 0.5);
  REQUIRE(warm->step().advanced);
  REQUIRE(cold->step().advanced);
  REQUIRE(UniversePhysicsAccess::neighborhood(*cold, cold_id));
  CHECK(cold->session_for_craft(cold_id) == session);
  const auto &a = warm->craft(warm_id);
  const auto &b = cold->craft(cold_id);
  CHECK(tank_fuel(b) == Approx(initial_fuel - 0.5 / 60.0).margin(1e-9));
  CHECK(tank_fuel(b) == Approx(tank_fuel(a)).margin(1e-9));
  const auto sa = a.state_at(warm->ut_sec());
  const auto sb = b.state_at(cold->ut_sec());
  CHECK((sa.position - sb.position).length() < 0.001);
  CHECK((sa.velocity - sb.velocity).length() < 0.001);
  CHECK(b.newtonian().angle_rad() == Approx(a.newtonian().angle_rad()).margin(0.001));
  CHECK(b.newtonian().angular_velocity_rad_per_s() ==
        Approx(a.newtonian().angular_velocity_rad_per_s()).margin(0.001));
}

TEST_CASE("Repeated dormant wake preserves steering pulses and session identity") {
  const auto setup = [] {
    auto world = std::make_unique<Universe>(UniverseConfig{
        .bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}});
    auto config = steering_burn_craft();
    config.parts.resize(1);
    auto types = craft_types();
    types.front().colliders.polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}};
    const auto id = world->add_craft(std::move(config), types);
    REQUIRE(world->open_control(id));
    REQUIRE(world->step().advanced);
    return world;
  };
  auto warm = setup();
  auto cold = setup();
  const auto warm_id = warm->craft_ids().front();
  const auto cold_id = cold->craft_ids().front();
  const auto session = cold->session_for_craft(cold_id);
  UniversePhysicsAccess::keep_resident(*warm, warm_id);
  for (const double steering : {1.0, -1.0, 1.0}) {
    advance(*warm, 215);
    advance(*cold, 215);
    REQUIRE(UniversePhysicsAccess::neighborhood(*warm, warm_id));
    REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(*cold, cold_id));
    CHECK(cold->session_for_craft(cold_id) == session);
    hold_input(*warm, warm_id, 0, steering);
    hold_input(*cold, cold_id, 0, steering);
    REQUIRE(warm->step().advanced);
    REQUIRE(cold->step().advanced);
    REQUIRE(UniversePhysicsAccess::neighborhood(*cold, cold_id));
    CHECK(cold->craft(cold_id).control().steering() == steering);
    hold_input(*warm, warm_id, 0, 0);
    hold_input(*cold, cold_id, 0, 0);
    advance(*warm, 60);
    advance(*cold, 60);
    const auto a = warm->craft(warm_id).state_at(warm->ut_sec());
    const auto b = cold->craft(cold_id).state_at(cold->ut_sec());
    CHECK((a.position - b.position).length() < 0.001);
    CHECK((a.velocity - b.velocity).length() < 0.001);
    CHECK(cold->craft(cold_id).control().steering() == 0);
    CHECK(cold->craft(cold_id).newtonian().angle_rad() ==
          Approx(warm->craft(warm_id).newtonian().angle_rad()).margin(0.001));
    CHECK(cold->craft(cold_id).newtonian().angular_velocity_rad_per_s() ==
          Approx(warm->craft(warm_id).newtonian().angular_velocity_rad_per_s()).margin(0.001));
  }
}

TEST_CASE("Repeated dormant wake applies throttle once on each commanded burn") {
  const auto setup = [] {
    auto world = std::make_unique<Universe>(UniverseConfig{
        .bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}});
    auto config = steering_burn_craft();
    for (const auto &plugin : config.parts.back().plugins)
      config.parts.front().plugins.push_back(plugin);
    config.parts.resize(1);
    auto types = craft_types();
    types.front().colliders.polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}};
    const auto id = world->add_craft(std::move(config), types);
    REQUIRE(world->open_control(id));
    REQUIRE(world->step().advanced);
    return world;
  };
  const auto fuel = [](const auto &craft) {
    for (const auto &plugin : craft.part("pod").installed_plugins())
      if (const auto *tank = dynamic_cast<const ResourcePlugin *>(plugin.get()))
        return tank->find_slot("NTO")->amount_units;
    throw std::runtime_error("Missing fuel tank");
  };
  auto warm = setup();
  auto cold = setup();
  const auto a = warm->craft_ids().front();
  const auto b = cold->craft_ids().front();
  const auto session = cold->session_for_craft(b);
  for (const double throttle : {0.4, 0.7, 0.2}) {
    REQUIRE(UniversePhysicsAccess::release_quiet_shadow(*cold, b));
    const double before = fuel(cold->craft(b));
    submit_throttle(*warm, a, throttle);
    submit_throttle(*cold, b, throttle);
    REQUIRE(warm->step().advanced);
    REQUIRE(cold->step().advanced);
    REQUIRE(UniversePhysicsAccess::neighborhood(*cold, b));
    CHECK(cold->session_for_craft(b) == session);
    CHECK(fuel(cold->craft(b)) == Approx(before - throttle / 60.0).margin(1e-9));
    CHECK(fuel(cold->craft(b)) == Approx(fuel(warm->craft(a))).margin(1e-9));
    submit_throttle(*warm, a, 0);
    submit_throttle(*cold, b, 0);
    for (int i = 0; i < 60; ++i) {
      REQUIRE(warm->step().advanced);
      REQUIRE(cold->step().advanced);
    }
    CHECK(fuel(cold->craft(b)) == Approx(before - throttle / 60.0).margin(1e-9));
    const auto wa = warm->craft(a).state_at(warm->ut_sec());
    const auto cb = cold->craft(b).state_at(cold->ut_sec());
    CHECK((wa.position - cb.position).length() < 0.001);
    CHECK((wa.velocity - cb.velocity).length() < 0.001);
  }
}

TEST_CASE("A zero-duration tick drains commands in order without stepping craft") {
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .initial_ut_sec = 10.0}
  );
  const CraftId id = universe.add_craft(burn_craft(), craft_types());
  const auto &craft = universe.craft(id);
  const auto seed_before = craft.orbit_state();
  const double fuel_before = tank_fuel(craft);
  const double angle_before_rad = craft.newtonian().angle_rad();

  submit_throttle(universe, id, 0.25);
  submit_throttle(universe, id, 0.75);
  const auto tick = UniverseTickAccess::tick(universe, 0.0);

  CHECK_FALSE(tick.blocked);
  CHECK(tick.facts.empty());
  CHECK(craft.control().throttle() == 0.75);
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());
  CHECK(universe.ut_sec() == 10.0);
  CHECK(craft.orbit_state().epoch == seed_before.epoch);
  CHECK(craft.orbit_state().state == seed_before.state);
  CHECK(craft.orbit_state().origin_id == seed_before.origin_id);
  CHECK(craft.newtonian().angle_rad() == angle_before_rad);
  CHECK(tank_fuel(craft) == fuel_before);
}

TEST_CASE("Invalid tick durations leave queued commands untouched") {
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .initial_ut_sec = 1.0}
  );
  const CraftId id = universe.add_craft(burn_craft(), craft_types());
  submit_throttle(universe, id, 0.5);

  for (double dt_sec :
       {-0.4,
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::denorm_min()}) {
    CAPTURE(dt_sec);
    CHECK_THROWS_AS(UniverseTickAccess::tick(universe, dt_sec), std::invalid_argument);
    CHECK(universe.craft(id).control().throttle() == 0);
    CHECK(universe.ut_sec() == 1.0);
  }

  UniverseTickAccess::tick(universe, 0.0);
  CHECK(universe.craft(id).control().throttle() == 0.5);
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());
}

TEST_CASE("The pilot throttle is written to the craft before the step and burns over the step") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId id = universe.add_craft(burn_craft(), craft_types());

  // an initial throttle increase of 0.6 from the pilot sample
  const double throttle = 0.6;
  hold_input(universe, id, throttle, 0.0);

  const double fuel_before = tank_fuel(universe.craft(id));

  REQUIRE(universe.step().advanced);
  constexpr double duration = flop::world::NOMINAL_STEP_SEC;

  CHECK(universe.craft(id).control().throttle() == Approx(throttle));
  // UT advanced by the simulation duration
  CHECK(universe.ut_sec() == Approx(duration));
  // the engine burned fuel over the step at the throttle written before it:
  // units = dt * thrust * throttle / (isp * g0)
  const double expected_burn = duration * 980.0 * throttle / (100.0 * 9.8);
  CHECK(tank_fuel(universe.craft(id)) == Approx(fuel_before - expected_burn));
  CHECK(expected_burn > 0.0);
}

TEST_CASE("Held axes reach only the addressed craft once") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(steering_burn_craft(), craft_types());
  const CraftId second = universe.add_craft(steering_burn_craft(), craft_types());

  hold_input(universe, first, 0.5, -0.25);
  REQUIRE(universe.step().advanced);

  CHECK(universe.craft(first).control().throttle() == Approx(0.5));
  CHECK(universe.craft(first).control().steering() == Approx(-0.25));
  // the unpiloted craft received no held input
  CHECK(universe.craft(second).control().throttle() == 0.0);
  CHECK(universe.craft(second).control().steering() == 0.0);
}

TEST_CASE("The warp ceiling drops to the powered limit when a craft is burning") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId id = universe.add_craft(burn_craft(), craft_types());

  using namespace flop::world;
  universe.submit(StepWarp{5});
  CHECK_FALSE(universe.step(StepRequest::service).blocked);
  CHECK(universe.warp().warp == 50);
  universe.submit(CancelWarp{});
  CHECK_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(universe.warp().warp == 1);

  submit_throttle(universe, id, 0.5);
  universe.submit(StepWarp{5});
  const auto before = tank_fuel(universe.craft(id));
  const auto limited = universe.step(StepRequest::service);
  REQUIRE(limited.commands.back().warp);
  CHECK(limited.commands.back().warp->requested == 50);
  CHECK(limited.commands.back().warp->effective == 20);
  CHECK(tank_fuel(universe.craft(id)) == before);

  auto &craft = *universe.crafts().begin();
  craft.part("engine").get_plugin<ResourcePlugin>()->find_slot("NTO")->amount_units = 0.0;
  CHECK(craft.control().throttle() == 0.5);
  universe.submit(StepWarp{1});
  CHECK_FALSE(universe.step(StepRequest::service).blocked);
  CHECK(universe.warp().warp == 50);
}

TEST_CASE("Every craft actuates at the same endpoint UT") {
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .initial_ut_sec = 10.0}
  );
  const auto first = universe.add_craft(burn_craft(), craft_types());
  const auto second = universe.add_craft(burn_craft(), craft_types());
  submit_throttle(universe, first, 0.5);
  submit_throttle(universe, second, 0.5);
  UniverseTickAccess::tick(universe, 0.4);
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());
  CHECK(universe.craft(first).orbit_state().epoch == Approx(10.4));
  CHECK(universe.craft(second).orbit_state().epoch == Approx(10.4));
  CHECK(universe.ut_sec() == Approx(10.4));
}

TEST_CASE("Live craft queries publish the completed tick's UT and seed revision") {
  const flop::world::BodyConfig moon{
      "moon", 10, 1, 100, flop::world::BodyOrbitConfig{"Hamswell", 1e7, 0, 0, 0, 0}
  };
  Universe universe(
      {.bodies = {root_body(), moon}, .resources = resource_types(), .initial_ut_sec = 10.0}
  );
  auto config = burn_craft();
  config.initial_attitude = {0.2, 250};
  const auto id = universe.add_craft(config, craft_types());
  auto crafts = universe.crafts();
  auto &craft = *crafts.begin();
  const auto initial = universe.sample_live_craft(id);
  REQUIRE(initial);
  REQUIRE(initial->craft);
  CHECK(initial->ut_sec == 10.0);
  CHECK(initial->output_origin_id == craft.origin_id());
  CHECK(initial->craft->primary_origin_id == craft.origin_id());
  CHECK(initial->craft->seed_revision == craft.seed_revision());

  submit_throttle(universe, id, 0.5);
  constexpr double DT_SEC = 0.4;
  const auto seed_before = craft.orbit_state();
  const auto mu = universe.orbital_origins().origin(craft.origin_id()).gravitational_parameter;
  const auto coast_state =
      flop::orbit::UniversalPropagator(mu, seed_before).state_at(initial->ut_sec + DT_SEC);
  const auto mass_before = craft.mass_properties();
  const double coast_angle = flop::wrap_angle(
      config.initial_attitude.angle_rad + config.initial_attitude.angular_momentum_kg_m2_per_s /
                                              mass_before.moment_of_inertia_kg_m2 * DT_SEC
  );
  const auto &forecast = craft.predict_patches(initial->ut_sec, initial->ut_sec + 10.0);
  REQUIRE(forecast.segments.patch_at(initial->ut_sec + DT_SEC));
  const auto tick = UniverseTickAccess::tick(universe, DT_SEC);
  CHECK_FALSE(tick.blocked);

  const auto burned = universe.sample_live_craft(id);
  REQUIRE(burned);
  REQUIRE(burned->craft);
  CHECK(burned->ut_sec == universe.ut_sec());
  CHECK(burned->ut_sec == Approx(10.4));
  CHECK(burned->craft->seed_revision == initial->craft->seed_revision + 1);
  CHECK(craft.orbit_state().epoch == burned->ut_sec);
  CHECK(craft.newtonian().angle_rad() == Approx(coast_angle));
  CHECK(burned->state.position == coast_state.position);
  const auto delta_v =
      flop::Vec2d{490.0, 0}.rotate(coast_angle) * (DT_SEC / craft.mass_properties().total_mass_kg);
  CHECK((burned->state.velocity - coast_state.velocity).approx(delta_v, 1e-9, 1e-10));
  // Delivered delta-v is observed from committed state by the maneuver planner.
  CHECK(tick.facts.empty());
  CHECK_FALSE(craft.forecast().source_seed_revision);
  CHECK(craft.forecast().segments.patches.empty());
  const flop::orbit::UniversalPropagator orbit_after_burn(mu, craft.orbit_state());
  CHECK(burned->state.approx(orbit_after_burn.state_at(burned->ut_sec)));

  const auto moon_frame = universe.origin_id("moon");
  const auto relative = universe.sample_live_craft(id, moon_frame);
  REQUIRE(relative);
  REQUIRE(relative->craft);
  CHECK(relative->output_origin_id == moon_frame);
  CHECK(relative->craft->primary_origin_id == craft.origin_id());
  CHECK(relative->ut_sec == burned->ut_sec);
  const auto moon_state = universe.body_state("moon", relative->ut_sec);
  CHECK(relative->state.position.approx(burned->state.position - moon_state.position));
  CHECK(relative->state.velocity.approx(burned->state.velocity - moon_state.velocity));

  const auto seed_after_burn = craft.orbit_state();
  submit_throttle(universe, id, 0);
  const auto coast_tick = UniverseTickAccess::tick(universe, 0.4);
  CHECK_FALSE(coast_tick.blocked);
  CHECK(coast_tick.facts.empty());
  CHECK(craft.orbit_state() == seed_after_burn);
  CHECK_FALSE(craft.forecast().source_seed_revision);
  CHECK(craft.forecast().segments.patches.empty());
  const auto coast = universe.sample_live_craft(id);
  REQUIRE(coast);
  REQUIRE(coast->craft);
  CHECK(coast->ut_sec == Approx(10.8));
  CHECK(coast->craft->seed_revision == burned->craft->seed_revision);
  CHECK(coast->state.approx(orbit_after_burn.state_at(coast->ut_sec)));
}

TEST_CASE("Endpoint torque preserves the coasted attitude and exact orbital seed") {
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .initial_ut_sec = 10.0}
  );
  auto config = burn_craft();
  config.initial_attitude = {0.2, 250};
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, flop::craft::plugin::ReactionWheelConfig{40.0}}
  );
  const auto id = universe.add_craft(config, craft_types());
  const auto &craft = universe.craft(id);
  const auto seed = craft.orbit_state();
  const auto seed_revision = craft.seed_revision();
  const auto mass = craft.mass_properties();
  const auto fuel = tank_fuel(craft);
  constexpr double DT_SEC = 0.4;
  const auto expected_state = craft.state_at(universe.ut_sec() + DT_SEC);

  static_cast<flop::world::CraftAccess &>(universe).mutable_craft(id)->control().set_steering(0.5);
  const auto tick = UniverseTickAccess::tick(universe, DT_SEC);

  CHECK_FALSE(tick.blocked);
  CHECK(tick.facts.empty());
  const auto live = universe.sample_live_craft(id);
  REQUIRE(live);
  REQUIRE(live->craft);
  CHECK(live->state == expected_state);
  CHECK(live->craft->seed_revision == seed_revision);
  CHECK(craft.orbit_state() == seed);
  CHECK(craft.seed_revision() == seed_revision);
  CHECK(tank_fuel(craft) == fuel);
  CHECK(craft.newtonian().angle_rad() == Approx(0.2 + 250 / mass.moment_of_inertia_kg_m2 * DT_SEC));
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == Approx(250 + 20 * DT_SEC));
}

TEST_CASE("A numerical preflight failure leaves the last committed orbit readable") {
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .initial_ut_sec = 10.0}
  );
  const auto first = universe.add_craft(burn_craft(), craft_types());
  auto overflowing = burn_craft();
  // finite components whose orbital radius cannot be represented
  const double largest = std::numeric_limits<double>::max();
  overflowing.orbit->state.position = {largest, largest};
  const auto bad = universe.add_craft(overflowing, craft_types());

  const auto before = universe.sample_live_craft(first);
  REQUIRE(before);
  REQUIRE(before->craft);
  submit_throttle(universe, first, 0.5);
  const auto tick = UniverseTickAccess::tick(universe, 0.4);
  REQUIRE(tick.blocked);
  CHECK(tick.blocked->craft_id == bad);
  CHECK(tick.blocked->reason == TickBlockReason::invalid_trajectory);
  CHECK(tick.facts.empty());

  const auto after = universe.sample_live_craft(first);
  REQUIRE(after);
  REQUIRE(after->craft);
  CHECK(universe.ut_sec() == before->ut_sec);
  CHECK(after->ut_sec == before->ut_sec);
  CHECK(after->craft->seed_revision == before->craft->seed_revision);
  CHECK(after->state == before->state);
}


TEST_CASE("Encounter envelope rows use exact horizons and committed craft order") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto first = universe.add_craft(burn_craft(), craft_types());
  const auto second = universe.add_craft(burn_craft(), craft_types());
  const double end = 0.25;
  const double longer_end = std::nextafter(end, 1.0);
  const auto initial = UniversePhysicsAccess::encounter_envelope(universe, second, end);
  REQUIRE(initial);
  CHECK(UniversePhysicsAccess::encounter_row_count(universe) == 1);
  REQUIRE(UniversePhysicsAccess::encounter_envelope(universe, first, end));
  CHECK(UniversePhysicsAccess::encounter_row_count(universe) == 1);
  REQUIRE(UniversePhysicsAccess::encounter_envelope(universe, first, longer_end));
  CHECK(UniversePhysicsAccess::encounter_row_count(universe) == 2);

  auto moved = universe.craft(second).orbit_state();
  moved.state.position.x += 10'000;
  UniverseTickAccess::install_seed(universe, second, moved);
  const auto unpublished = UniversePhysicsAccess::encounter_envelope(universe, second, end);
  REQUIRE(unpublished);
  CHECK(unpublished->center == initial->center);
  UniverseTickAccess::publish_at_current_ut(universe);
  CHECK(universe.ut_sec() == 0);
  CHECK(UniversePhysicsAccess::encounter_row_count(universe) == 0);
  const auto published = UniversePhysicsAccess::encounter_envelope(universe, second, end);
  REQUIRE(published);
  CHECK(published->center == moved.state.position);

  const auto added = universe.add_craft(burn_craft(), craft_types());
  const auto appended = UniversePhysicsAccess::encounter_envelope(universe, added, end);
  REQUIRE(appended);
  CHECK(appended->center == universe.sample_live_craft(added)->state.position);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  const auto advanced = UniversePhysicsAccess::encounter_envelope(universe, second, end);
  REQUIRE(advanced);
  CHECK(advanced->center == universe.sample_live_craft(second)->state.position);
  CHECK(advanced->center != published->center);
}

TEST_CASE("Live crossings commit in time order while the display forecast stays separate") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  const auto later_id = universe.add_craft(approaching_craft(-650), craft_types());
  const auto earlier_id = universe.add_craft(approaching_craft(-600), craft_types());
  const auto &origins = universe.orbital_origins();
  const auto root = universe.origin_id("Hamswell");
  const auto moon = universe.origin_id("Moon");
  const auto initial_later = universe.craft(later_id).orbit_state();
  const auto initial_earlier = universe.craft(earlier_id).orbit_state();
  const auto later_revision = universe.craft(later_id).seed_revision();
  const auto earlier_revision = universe.craft(earlier_id).seed_revision();
  auto crafts = universe.crafts();
  auto &later = *crafts.begin();
  auto &earlier = *std::next(crafts.begin());

  constexpr double HORIZON_SEC = 7;
  CHECK_FALSE(UniversePhysicsAccess::encounter_envelope(universe, earlier_id, HORIZON_SEC));
  const auto later_forecast = later.predict_patches(0, HORIZON_SEC);
  const auto earlier_forecast = earlier.predict_patches(0, HORIZON_SEC);
  REQUIRE(later_forecast.segments.patches.size() == 2);
  REQUIRE(earlier_forecast.segments.patches.size() == 2);
  const double later_ut = later_forecast.segments.patches.back().begin_ut;
  const double earlier_ut = earlier_forecast.segments.patches.back().begin_ut;
  REQUIRE(earlier_ut < later_ut);

  // The live tick leaves the display forecast untouched while both craft coast.
  const auto coast = UniverseTickAccess::tick(universe, earlier_ut / 2);
  CHECK_FALSE(coast.blocked);
  CHECK(coast.facts.empty());
  CHECK(earlier.forecast().forecast_revision == earlier_forecast.forecast_revision);
  CHECK(later.forecast().forecast_revision == later_forecast.forecast_revision);
  CHECK(earlier.forecast().segments == earlier_forecast.segments);
  CHECK(earlier.orbit_state() == initial_earlier);

  const auto tick = UniverseTickAccess::tick(universe, HORIZON_SEC - universe.ut_sec());
  CHECK_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 2);
  const auto &first = std::get<AppliedSOICrossing>(tick.facts[0]);
  const auto &second = std::get<AppliedSOICrossing>(tick.facts[1]);
  CHECK(first.craft_id == earlier_id);
  CHECK(second.craft_id == later_id);
  CHECK(first.ut_sec == Approx(earlier_ut).epsilon(0).margin(1e-12));
  CHECK(second.ut_sec == Approx(later_ut).epsilon(0).margin(1e-12));
  CHECK(earlier.seed_revision() == earlier_revision + 1);
  CHECK(later.seed_revision() == later_revision + 1);
  CHECK_FALSE(earlier.forecast().source_seed_revision);
  CHECK(earlier.forecast().forecast_revision == earlier_forecast.forecast_revision + 1);
  const auto inside = UniversePhysicsAccess::encounter_envelope(universe, earlier_id, HORIZON_SEC);
  REQUIRE(inside);
  CHECK(inside->center.approx(universe.sample_live_craft(earlier_id, root)->state.position));

  for (const auto &crossing : {first, second}) {
    const auto &craft = universe.craft(crossing.craft_id);
    const auto &initial = crossing.craft_id == earlier_id ? initial_earlier : initial_later;
    const auto &destination = craft.orbit_state();
    CHECK(crossing.from == root);
    CHECK(crossing.to == moon);
    CHECK(destination.epoch == crossing.ut_sec);
    CHECK(destination.origin_id == moon);
    CHECK(tank_fuel(craft) == 100.0);
    CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == 175.0);
    CHECK(
        craft.newtonian().angle_rad() ==
        Approx(0.1 + 175.0 / craft.mass_properties().moment_of_inertia_kg_m2 * HORIZON_SEC)
    );
    const auto source = UniversalPropagator(origins.origin(root).gravitational_parameter, initial)
                            .state_at(crossing.ut_sec);
    const auto offset = origins.offset(moon, root, crossing.ut_sec);
    CHECK((destination.state.position + offset.position).approx(source.position));
    CHECK((destination.state.velocity + offset.velocity).approx(source.velocity));

    const auto live = universe.sample_live_craft(crossing.craft_id);
    REQUIRE(live);
    CHECK(live->output_origin_id == moon);
    CHECK(live->ut_sec == HORIZON_SEC);
    CHECK(live->state.approx(
        UniversalPropagator(origins.origin(moon).gravitational_parameter, destination)
            .state_at(HORIZON_SEC)
    ));
  }
}

TEST_CASE("A powered endpoint resolves the entire same-UT crossing chain before the kick") {
  Universe entry_world(
      {.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()}
  );
  const auto approach = approaching_craft(-600);
  const auto entry_id = entry_world.add_craft(approach, craft_types());
  const auto &entry_craft = entry_world.craft(entry_id);
  const auto entry_moon = entry_world.origin_id("Moon");
  const auto &entry_frames = entry_world.orbital_origins();
  const auto entry =
      flop::orbit::next_soi_transition(entry_frames, entry_craft.orbit_state(), 0, 7);
  REQUIRE(entry.transition);
  const auto entry_seed = entry.transition->next_orbit;
  REQUIRE(entry_seed.origin_id == entry_moon);
  const double endpoint_ut = entry_seed.epoch;
  const double moonlet_orbit_radius = 0.9 * entry_seed.state.position.length();
  const double moonlet_phase = std::atan2(entry_seed.state.position.y, entry_seed.state.position.x);
  const BodyConfig moonlet{
      "Moonlet",
      10,
      5.0,
      100,
      BodyOrbitConfig{"Moon", moonlet_orbit_radius, 0, 0, moonlet_phase, endpoint_ut}
  };

  Universe universe(
      {.bodies = {crossing_root(), crossing_moon(), moonlet}, .resources = resource_types()}
  );
  auto config = approach;
  config.initial_attitude = {0.3, 100};
  const auto id = universe.add_craft(config, craft_types());
  const auto &craft = universe.craft(id);
  const auto &origins = universe.orbital_origins();
  const auto root = universe.origin_id("Hamswell");
  const auto moon = universe.origin_id("Moon");
  const auto final_frame = universe.origin_id("Moonlet");
  const auto seed_revision = craft.seed_revision();
  const auto mass_before = craft.mass_properties();
  const auto predicted_endpoint =
      UniversalPropagator(origins.origin(root).gravitational_parameter, craft.orbit_state())
          .state_at(endpoint_ut);
  const auto offset = origins.offset(root, final_frame, endpoint_ut);
  const auto native_position = predicted_endpoint.position + offset.position;
  const auto native_velocity = predicted_endpoint.velocity + offset.velocity;
  const double coast_angle = flop::wrap_angle(
      config.initial_attitude.angle_rad + config.initial_attitude.angular_momentum_kg_m2_per_s /
                                              mass_before.moment_of_inertia_kg_m2 * endpoint_ut
  );

  submit_throttle(universe, id, 0.5);
  const auto tick = UniverseTickAccess::tick(universe, endpoint_ut);

  CHECK_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 2);
  const auto &entry_fact = std::get<AppliedSOICrossing>(tick.facts[0]);
  const auto &moonlet_fact = std::get<AppliedSOICrossing>(tick.facts[1]);
  CHECK(entry_fact.craft_id == id);
  CHECK(entry_fact.ut_sec == endpoint_ut);
  CHECK(entry_fact.from == root);
  CHECK(entry_fact.to == moon);
  CHECK(moonlet_fact.craft_id == id);
  CHECK(moonlet_fact.ut_sec == endpoint_ut);
  CHECK(moonlet_fact.from == moon);
  CHECK(moonlet_fact.to == final_frame);

  const auto expected_delta_v =
      Vec2d{490, 0}.rotate(coast_angle) * (endpoint_ut / craft.mass_properties().total_mass_kg);
  CHECK(craft.newtonian().angle_rad() == Approx(coast_angle));
  CHECK(tank_fuel(craft) == Approx(100.0 - 0.5 * endpoint_ut));
  const auto arm =
      craft.part("engine").position_meters - craft.mass_properties().center_of_mass_meters;
  CHECK(
      craft.newtonian().angular_momentum_kg_m2_per_s() ==
      Approx(100.0 + arm.cross({490.0, 0}) * endpoint_ut)
  );

  const auto live = universe.sample_live_craft(id);
  REQUIRE(live);
  REQUIRE(live->craft);
  CHECK(live->ut_sec == endpoint_ut);
  CHECK(live->craft->primary_origin_id == final_frame);
  CHECK(live->craft->seed_revision == seed_revision + 3);
  CHECK(craft.orbit_state().epoch == endpoint_ut);
  CHECK(live->state.position.approx(native_position));
  CHECK(live->state.velocity.approx(native_velocity + expected_delta_v));

  const auto global = universe.sample_live_craft(id, root);
  REQUIRE(global);
  CHECK(global->state.position.approx(predicted_endpoint.position));
  CHECK(global->state.velocity.approx(predicted_endpoint.velocity + expected_delta_v));
}

TEST_CASE("A forecast ending before the live interval cannot backdate a crossing") {
  constexpr double START_UT = 5.0;
  Universe universe(
      {.bodies = {crossing_root(), crossing_moon()},
       .resources = resource_types(),
       .initial_ut_sec = START_UT}
  );
  const auto id = universe.add_craft(approaching_craft(-600), craft_types());
  auto crafts = universe.crafts();
  auto &craft = *crafts.begin();
  const auto &old_forecast = craft.predict_patches(0, START_UT, 0);
  REQUIRE(old_forecast.segments.searched_through == 0.0);

  const auto tick = UniverseTickAccess::tick(universe, 0.1);

  CHECK_FALSE(tick.blocked);
  REQUIRE(tick.facts.size() == 1);
  const auto &crossing = std::get<AppliedSOICrossing>(tick.facts.front());
  CHECK(crossing.craft_id == id);
  CHECK(crossing.ut_sec == START_UT);
  CHECK(crossing.from == universe.origin_id("Hamswell"));
  CHECK(crossing.to == universe.origin_id("Moon"));
  CHECK(craft.orbit_state().epoch == START_UT);
}

TEST_CASE("Incomplete coverage for one craft blocks all coast and actuation") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.initial_attitude = {0.2, 250};
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  const auto ready_id = universe.add_craft(ready, craft_types());

  // Keep the radial ranges within the Moon's reach, but with nearly
  // matching periods and a phase gap that persists through the search.
  auto distant = approaching_craft(10000);
  distant.initial_attitude = {0.5, 500};
  constexpr double radius = 10000.01;
  distant.orbit->state = {{0, radius}, {-std::sqrt(1e8 / radius), 0}};
  const auto distant_id = universe.add_craft(distant, craft_types());

  const auto &ready_craft = universe.craft(ready_id);
  const auto &distant_craft = universe.craft(distant_id);
  const auto ready_before = universe.sample_live_craft(ready_id);
  const auto distant_before = universe.sample_live_craft(distant_id);
  REQUIRE(ready_before);
  REQUIRE(distant_before);
  const auto ready_seed = ready_craft.orbit_state();
  const auto distant_seed = distant_craft.orbit_state();
  const auto ready_revision = ready_craft.seed_revision();
  const auto distant_revision = distant_craft.seed_revision();

  submit_throttle(universe, ready_id, 0.5);
  submit_throttle(universe, distant_id, 0.75);
  constexpr double DT_SEC = 1e8;
  const auto tick = UniverseTickAccess::tick(universe, DT_SEC);

  REQUIRE(tick.blocked);
  CHECK(tick.blocked->craft_id == distant_id);
  CHECK(tick.blocked->reason == TickBlockReason::incomplete_coverage);
  CHECK(tick.blocked->requested_ut_sec == DT_SEC);
  REQUIRE(tick.blocked->searched_through);
  CHECK(*tick.blocked->searched_through > universe.ut_sec());
  CHECK(*tick.blocked->searched_through < DT_SEC);
  CHECK(tick.facts.empty());
  CHECK(universe.ut_sec() == 0);
  CHECK(universe.sample_live_craft(ready_id)->state == ready_before->state);
  CHECK(universe.sample_live_craft(distant_id)->state == distant_before->state);
  CHECK(ready_craft.orbit_state() == ready_seed);
  CHECK(distant_craft.orbit_state() == distant_seed);
  CHECK(ready_craft.seed_revision() == ready_revision);
  CHECK(distant_craft.seed_revision() == distant_revision);
  CHECK(ready_craft.newtonian().angle_rad() == 0.2);
  CHECK(distant_craft.newtonian().angle_rad() == 0.5);
  CHECK(ready_craft.newtonian().angular_momentum_kg_m2_per_s() == 250);
  CHECK(distant_craft.newtonian().angular_momentum_kg_m2_per_s() == 500);
  CHECK(tank_fuel(ready_craft) == 100);
  CHECK(tank_fuel(distant_craft) == 100);
  CHECK(ready_craft.forecast().forecast_revision == 0);
  CHECK(distant_craft.forecast().forecast_revision == 0);
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());
  CHECK(ready_craft.control().throttle() == 0.5);
  CHECK(distant_craft.control().throttle() == 0.75);
}

TEST_CASE("Effect frames track their own craft") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  const auto first = universe.add_craft(ready, craft_types());
  ready.orbit->state.position.x = 3000;
  const auto second = universe.add_craft(ready, craft_types());
  flop::world::ParticleManager manager;
  const auto first_frame = universe.effect_frame(first);
  const auto again = universe.effect_frame(first);
  const auto second_frame = universe.effect_frame(second);
  REQUIRE(first_frame.lock());
  REQUIRE(second_frame.lock());
  CHECK(first_frame == again);
  CHECK_FALSE(first_frame == second_frame);
  CHECK_FALSE(universe.effect_frame(CraftId::invalid).lock());
  CHECK(first_frame.lock()->snapshot().origin.epoch == universe.ut_sec());
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  manager.step(universe, 0.1);
  REQUIRE(first_frame.lock());
  REQUIRE(second_frame.lock());
  CHECK(first_frame.lock()->snapshot().origin.epoch == Approx(universe.ut_sec()));
  CHECK(second_frame.lock()->snapshot().origin.epoch == Approx(universe.ut_sec()));
  REQUIRE(first_frame.lock()->last_step());
  CHECK(first_frame.lock()->last_step()->end().origin.epoch == Approx(universe.ut_sec()));
  manager.clear();
  CHECK(first_frame.lock());
  CHECK(second_frame.lock());
}

TEST_CASE("Idle exhaust defers frame preparation until ignition") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  engine.particle_emitters = {"Core", "Trail"};
  flop::craft::plugin::ParticleConfig plume;
  plume.lifetime_sec = {10, 10};
  plume.rate_per_sec = {100, 100};
  ready.parts[1].plugins.push_back({"Core", true, plume});
  ready.parts[1].plugins.push_back({"Trail", true, plume});
  const auto id = universe.add_craft(ready, craft_types());
  const auto &motor =
      *universe.craft(id).part("engine").get_plugin<flop::craft::plugin::EnginePlugin>();

  for (int step = 0; step < 3; ++step) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
    CHECK_FALSE(motor.nozzle_frame().lock());
    CHECK(universe.particles().batches().empty());
  }
  const auto held = universe.effect_frame(id);
  REQUIRE(held.lock());
  CHECK_FALSE(held.lock()->last_step());
  CHECK(held.lock()->snapshot().origin.epoch == universe.ut_sec());
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  REQUIRE(held.lock()->last_step());
  CHECK(held.lock()->snapshot().origin.epoch == universe.ut_sec());

  submit_throttle(universe, id, 1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  const auto nozzle = motor.nozzle_frame();
  REQUIRE(nozzle.lock());
  CHECK(nozzle.lock()->snapshot().origin.epoch == universe.ut_sec());
  const auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  for (const auto &batch : batches) {
    CHECK(batch.frame.origin.epoch == universe.ut_sec());
    CHECK(batch.particles->particles().size() == 10);
  }

  submit_throttle(universe, id, 0.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  CHECK(nozzle == motor.nozzle_frame());
  CHECK(nozzle.lock()->snapshot().origin.epoch == universe.ut_sec());
  CHECK(held == universe.effect_frame(id));
  CHECK(held.lock()->snapshot().origin.epoch == universe.ut_sec());
  CHECK(universe.particles().particle_count() == 20);
}

TEST_CASE("Nozzle core and comoving trails run together independently") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  engine.particle_emitters = {"Core", "TrailA"};
  flop::craft::plugin::ParticleConfig core;
  core.lifetime_sec = {10, 10};
  core.rate_per_sec = {100, 100};
  core.start_speed_m_per_s = {4, 4};
  auto trail = core;
  ready.parts[1].plugins.push_back({"Core", true, core});
  ready.parts[1].plugins.push_back({"TrailA", true, trail});
  const auto id = universe.add_craft(ready, craft_types());
  submit_throttle(universe, id, 1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE(batches[0].particles->particles().size() == 10);
  REQUIRE(batches[1].particles->particles().size() == 10);
  const auto trail_before = batches[1].particles->particles().front();
  const auto *engine_plugin =
      universe.craft(id).part("engine").get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine_plugin);
  const auto nozzle = engine_plugin->nozzle_frame().lock();
  REQUIRE(nozzle);
  const auto spawn_transform = flop::world::CoordTransform::between(
      universe.orbital_origins(), nozzle->snapshot(), batches[1].frame
  );
  const auto spawn = spawn_transform.transform_state({{{}, 0}, {}, 0});
  const auto relative_velocity = flop::Vec2d{0, 4}.rotate(spawn.pose.angle_rad);
  CHECK(trail_before.velocity_m_per_s.approx(spawn.velocity_m_per_s + relative_velocity));
  CHECK(trail_before.position_meters.approx(
      spawn.pose.position_meters + relative_velocity * trail_before.age_sec
  ));
  const auto core_frame_angle = batches[0].frame.orientation_rad;
  const auto trail_frame_angle = batches[1].frame.orientation_rad;
  auto &craft = *universe.crafts().begin();
  const auto angle = craft.newtonian().angle_rad();
  craft.newtonian() = flop::craft::CraftNewtonian({angle + 0.5, 0});
  submit_throttle(universe, id, 0.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1e-6).blocked);
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  CHECK(batches[0].frame.orientation_rad == Approx(core_frame_angle + 0.5));
  CHECK(batches[1].frame.orientation_rad == Approx(trail_frame_angle));
  REQUIRE(batches[1].particles->particles().size() == 10);
  const auto &trail_after = batches[1].particles->particles().front();
  CHECK(trail_after.angle_rad == Approx(trail_before.angle_rad));
  CHECK(trail_after.position_meters.approx(
      trail_before.position_meters + trail_before.velocity_m_per_s * 1e-6, 1e-7, 1e-7
  ));
  CHECK(trail_after.age_sec == Approx(trail_before.age_sec + 1e-6));
}

TEST_CASE("Compatible trail emitters share a frame without owning their particles") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &first_engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  first_engine.particle_emitters = {"", "TrailA"};
  auto second_engine = first_engine;
  second_engine.particle_emitters = {"", "TrailB"};
  flop::craft::plugin::ParticleConfig plume;
  plume.lifetime_sec = {10, 10};
  plume.rate_per_sec = {100, 100};
  ready.parts[1].plugins.push_back({"EnginePlugin", true, second_engine, "Engine2"});
  ready.parts[1].plugins.push_back({"TrailA", true, plume});
  ready.parts[1].plugins.push_back({"TrailB", true, plume});
  const auto id = universe.add_craft(ready, craft_types());
  submit_throttle(universe, id, 1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 1);
  REQUIRE(batches[0].particles->particles().size() == 20);
  const auto age = batches[0].particles->particles().front().age_sec;
  universe.control(universe.session_for_craft(id))
      ->submit(
          flop::world::SetPluginEnabled{
              {flop::craft::PartId{"engine"}, flop::craft::PluginId{"TrailA"}}, false
          }
      );
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 1);
  REQUIRE(batches[0].particles->particles().size() == 30);
  CHECK(batches[0].particles->particles().front().age_sec == Approx(age + 0.1));
}

TEST_CASE("Destroyed emitters preserve trails and isolate lost nozzle frames") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  engine.particle_emitters = {"Core", "Trail"};
  flop::craft::plugin::ParticleConfig plume;
  plume.lifetime_sec = {0.5, 0.5};
  plume.rate_per_sec = {100, 100};
  ready.parts[1].plugins.push_back({"Core", true, plume});
  ready.parts[1].plugins.push_back({"Trail", true, plume});
  const auto first = universe.add_craft(ready, craft_types());
  ready.orbit->state.position.x = 3000;
  const auto second = universe.add_craft(ready, craft_types());
  for (const auto id : {first, second}) {
    submit_throttle(universe, id, 1.0);
  }
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 4);
  for (const auto &batch : batches)
    REQUIRE(batch.particles->particles().size() == 10);
  const auto trail_age = batches[1].particles->particles().front().age_sec;
  std::weak_ptr<const flop::craft::plugin::ParticleConfig> trail_config =
      batches[1].particles->particles().front().config;
  const auto effect = universe.effect_frame(first);
  const auto &first_engine =
      *universe.craft(first).part("engine").get_plugin<flop::craft::plugin::EnginePlugin>();
  const auto nozzle = first_engine.nozzle_frame();
  const auto &second_engine =
      *universe.craft(second).part("engine").get_plugin<flop::craft::plugin::EnginePlugin>();
  const auto second_nozzle = second_engine.nozzle_frame();
  REQUIRE(nozzle.lock());
  REQUIRE(second_nozzle.lock());

  // Reinstall the part without its engine and emitters, destroying their owners.
  auto &part = (*universe.crafts().begin()).part("engine");
  std::erase_if(part.plugins, [](const auto &plugin) {
    return plugin.name == "EnginePlugin" || plugin.name == "Core" || plugin.name == "Trail";
  });
  part.install_plugins(universe.resources(), 1);
  CHECK_FALSE(nozzle.lock());
  REQUIRE(effect.lock());
  REQUIRE(second_nozzle.lock());
  CHECK_FALSE(trail_config.expired());
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 3);
  CHECK(batches.front().particles->particles().front().age_sec == trail_age);

  // Pausing neither ages the surviving trail nor performs committed-tick cleanup.
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
  REQUIRE(universe.particles().batches().size() == 3);
  CHECK(universe.particles().batches().front().particles->particles().front().age_sec == trail_age);

  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 3);
  REQUIRE(batches.front().particles->particles().size() == 10);
  CHECK(batches.front().particles->particles().front().age_sec == Approx(trail_age + 0.1));
  CHECK(batches[1].particles->particles().size() == 20);
  CHECK(batches[2].particles->particles().size() == 20);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.5).blocked);
  CHECK(universe.particles().batches().size() == 2);
  CHECK(trail_config.expired());
  CHECK(effect.lock());
  CHECK(second_nozzle.lock());
}

TEST_CASE("Particle capacity is shared across nozzle frames") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  engine.particle_emitters = {"Core"};
  flop::craft::plugin::ParticleConfig plume;
  plume.lifetime_sec = {10, 10};
  plume.rate_per_sec = {100000, 100000};
  ready.parts[1].plugins.push_back({"Core", true, plume});
  const auto first = universe.add_craft(ready, craft_types());
  const auto second = universe.add_craft(ready, craft_types());
  submit_throttle(universe, first, 1.0);
  submit_throttle(universe, second, 1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  const auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  CHECK(universe.particles().particle_count() == flop::world::ParticleSystem::capacity);
  CHECK(batches[0].particles->particles().size() == flop::world::ParticleSystem::capacity);
  CHECK(batches[1].particles->particles().empty());
}

TEST_CASE("A blocked universe tick leaves existing particles unchanged") {
  Universe universe({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto ready = burn_craft();
  ready.orbit->state = {{2000, 0}, {0, std::sqrt(1e8 / 2000)}};
  auto &engine = std::get<EngineConfig>(ready.parts[1].plugins[0].values);
  engine.particle_emitters = {"ParticlePlugin"};
  flop::craft::plugin::ParticleConfig plume;
  plume.lifetime_sec = {10, 10};
  plume.rate_per_sec = {100, 100};
  ready.parts[1].plugins.push_back({"ParticlePlugin", true, plume});
  const auto id = universe.add_craft(ready, craft_types());
  submit_throttle(universe, id, 0.5);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  const auto &before = universe.particles().batches().front().particles->particles();
  REQUIRE_FALSE(before.empty());
  const auto count = before.size();
  const auto particle = before.front();

  auto distant = approaching_craft(10000);
  constexpr double radius = 10000.01;
  distant.orbit->state = {{0, radius}, {-std::sqrt(1e8 / radius), 0}};
  (void)universe.add_craft(distant, craft_types());
  const auto blocked = UniverseTickAccess::tick(universe, 1e8);
  REQUIRE(blocked.blocked);
  const auto &after = universe.particles().batches().front().particles->particles();
  REQUIRE(after.size() == count);
  CHECK(after.front().age_sec == particle.age_sec);
  CHECK(after.front().position_meters == particle.position_meters);
}

TEST_CASE("A grazing flyby commits the same crossing with split ticks and a warmed forecast") {
  constexpr double begin = -0x1p-9;
  constexpr double split = 0x1p-7;
  constexpr double end = 0x1p-5;
  constexpr double axis = 4.0 / 7;
  const double target_gravity = std::pow((2 - 1e-10) / axis, 2.5);
  const std::vector<BodyConfig> bodies{
      {"Root", 0.5, 4, 86400, {}},
      {"Target",
       0.5,
       4 * target_gravity,
       86400,
       BodyOrbitConfig{"Root", axis, 0.75, 0, std::numbers::pi, 0}},
  };
  auto config = burn_craft();
  config.orbit = CraftOrbitState{"Root", {{1, 0}, {0, 1.49999}}, 0};
  const auto run = [&](bool split_tick, bool warm_forecast) {
    Universe universe({.bodies = bodies, .resources = resource_types(), .initial_ut_sec = begin});
    const auto id = universe.add_craft(config, craft_types());
    if (warm_forecast) {
      auto crafts = universe.crafts();
      REQUIRE((*crafts.begin()).predict_patches(begin, end).segments.searched_through == end);
    }

    std::vector<double> crossings;
    const auto step_to = [&](double time) {
      const auto tick = UniverseTickAccess::tick(universe, time - universe.ut_sec());
      REQUIRE_FALSE(tick.blocked);
      for (const auto &fact : tick.facts) {
        if (const auto *crossing = std::get_if<AppliedSOICrossing>(&fact)) {
          CHECK(crossing->from == universe.origin_id("Root"));
          CHECK(crossing->to == universe.origin_id("Target"));
          crossings.push_back(crossing->ut_sec);
        }
      }
    };
    if (split_tick) {
      step_to(split);
    }
    step_to(end);
    const auto committed = universe.sample_live_craft(id);
    REQUIRE(committed);
    CHECK(committed->output_origin_id == universe.origin_id("Target"));
    return std::pair{crossings, committed->state};
  };

  const auto full = run(false, false);
  REQUIRE(full.first.size() == 1);
  CHECK(run(true, false) == full);
  CHECK(run(true, true) == full);
}

TEST_CASE("Game accounts for burns on committed intervals") {
  using namespace flop;
  app::Game game;
  game.scene.universe = std::make_unique<Universe>(
      UniverseConfig{.bodies = std::vector{root_body()}, .resources = resource_types()}
  );
  auto &world = *game.scene.universe;
  const auto id = world.add_craft(burn_craft(), craft_types());
  const auto site = app::verified_maneuver_site(world, id, world.ut_sec());
  REQUIRE(site);
  const auto node = game.maneuvers.add(id, *site);
  auto draft = *game.maneuvers.find(node);
  REQUIRE(draft.set_components({10, 0}));
  REQUIRE(game.maneuvers.commit_edit(draft));
  const auto fuel = tank_fuel(world.craft(id));
  submit_throttle(world, id, 0.5);
  constexpr auto step = app::TickScheduler::REAL_TIME_STEP_SEC;

  SECTION("a committed step reports the impulse and spends fuel") {
    const auto result = game.advance(step, false);
    REQUIRE(result.completed_steps == 1);
    CHECK_FALSE(result.blocked);
    CHECK(world.ut_sec() == Approx(step));
    CHECK(tank_fuel(world.craft(id)) < fuel);
    REQUIRE(game.maneuvers.find(node));
    CHECK(game.maneuvers.find(node)->execution);
    CHECK(game.maneuvers.find(node)->delivered_delta_v.length() > 0);
  }

  SECTION("a frozen peer does not stop committed burn accounting") {
    auto invalid = burn_craft();
    const double largest = std::numeric_limits<double>::max();
    invalid.orbit->state.position = {largest, largest};
    const auto other = world.add_craft(invalid, craft_types());
    const auto result = game.advance(3 * step, false);
    CHECK_FALSE(result.blocked);
    REQUIRE(result.commands.size() == 1);
    CHECK(result.commands.front().status == CommandRouter::Status::applied);
    CHECK(world.craft(id).control().throttle() == 0.5);
    CHECK(result.completed_steps == 3);
    CHECK(world.craft_is_frozen(other));
    CHECK(world.ut_sec() == Approx(3 * step));
    CHECK(tank_fuel(world.craft(id)) < fuel);
    REQUIRE(game.maneuvers.find(node));
    CHECK(game.maneuvers.find(node)->execution);
    CHECK(game.maneuvers.find(node)->delivered_delta_v.length() > 0);
  }
}

TEST_CASE("A blocked subdivision preserves a committed contact episode through regrouping") {
  using namespace flop::world;
  test::CollisionFixture scene(test::CollisionFixture::Kind::thin, 1);
  auto &universe = scene.universe;
  const auto target = scene.ids[0];
  const auto striker = scene.ids[1];
  for (int i = 0; i < 3; ++i)
    scene.add("remote", {100.0, 3.5 * i}, {}, 10, 1);
  const auto remote = scene.ids[2];
  REQUIRE_FALSE(UniversePhysicsAccess::admit_encounter(universe, remote, scene.ids[3]).blocked);
  REQUIRE_FALSE(UniversePhysicsAccess::admit_encounter(universe, remote, scene.ids[4]).blocked);
  universe.submit(StepWarp{1});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  const auto *destination = UniversePhysicsAccess::neighborhood(universe, remote);
  REQUIRE(destination);
  REQUIRE(destination != UniversePhysicsAccess::neighborhood(universe, target));

  const auto prefix = UniverseTickAccess::step(
      universe, +[](Universe &world, double dt, bool locked, bool held) -> TickResult {
        if (world.ut_sec() > 0)
          return {
              {},
              BlockedTick{
                  world.craft_ids().front(),
                  world.ut_sec() + dt,
                  {},
                  TickBlockReason::incomplete_coverage,
                  "test interval exhausted its search"
              }
          };
        return UniverseTickAccess::interval(world, dt, locked, held);
      }
  );
  REQUIRE(prefix.blocked);
  CHECK(prefix.advanced);
  CHECK(universe.ut_sec() == Approx(NOMINAL_STEP_SEC));
  CHECK(prefix.blocked->requested_ut_sec == Approx(2 * NOMINAL_STEP_SEC));

  const auto first_impact = [](const TickFact &fact) {
    const auto *part = std::get_if<PartCollision>(&fact);
    return part && part->contact_phase == ContactPhase::first_impact;
  };
  REQUIRE(std::ranges::count_if(prefix.facts, first_impact) == 1);
  const auto episode =
      std::get<PartCollision>(*std::ranges::find_if(prefix.facts, first_impact)).episode;
  REQUIRE_FALSE(UniversePhysicsAccess::admit_encounter(universe, target, remote).blocked);
  const auto *merged = UniversePhysicsAccess::neighborhood(universe, target);
  REQUIRE(merged);
  CHECK(merged->representation() == CollisionRepresentation::detailed);
  CHECK(merged->contains(remote));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, striker) == merged);

  // The rapid thin impact separates the pair; a sustained load brings the
  // striker back into ordinary contact under the same episode.
  for (auto &craft : universe.crafts())
    if (static_cast<CraftId>(craft.runtime_id()) == striker)
      craft.newtonian().apply_force_at_part(0, {}, {-200000, 0});
  auto retry = universe.step();
  if (!retry.advanced) retry = universe.step();
  REQUIRE_FALSE(retry.blocked);
  CHECK(retry.advanced);
  CHECK(std::ranges::none_of(retry.facts, first_impact));
  CHECK(std::ranges::any_of(retry.facts, [&](const auto &fact) {
    const auto *part = std::get_if<PartCollision>(&fact);
    return part && part->episode == episode && part->contact_phase == ContactPhase::continued;
  }));
}

TEST_CASE("A blocked rails-only interval leaves locked held input pending") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(burn_craft(), craft_types());
  auto &session = *universe.control(universe.open_control(id).value());
  universe.submit(StepWarp{5});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.warp().rails_only);
  session.hold({0.5, 0, 0});
  const auto blocked = UniverseTickAccess::step(
      universe, +[](Universe &world, double dt, bool locked, bool held) -> TickResult {
        CHECK(locked);
        CHECK_FALSE(held);
        return {
            {},
            BlockedTick{
                world.craft_ids().front(),
                world.ut_sec() + dt,
                {},
                TickBlockReason::incomplete_coverage,
                "test interval blocked"
            }
        };
      }
  );
  REQUIRE(blocked.blocked);
  CHECK_FALSE(blocked.advanced);
  CHECK(universe.ut_sec() == 0);
  CHECK(session.held().throttle_set == 0.5);
  REQUIRE(universe.step().advanced);
  CHECK_FALSE(session.held().throttle_set);
  CHECK(universe.craft(id).control().throttle() == 0);
}

TEST_CASE("Detaching a pilot releases only its steering before scheduling") {
  using namespace flop;
  app::Game game;
  game.scene.universe = std::make_unique<Universe>(
      UniverseConfig{.bodies = std::vector{root_body()}, .resources = resource_types()}
  );
  auto &world = *game.scene.universe;
  const auto a = world.add_craft(steering_burn_craft(), craft_types());
  const auto b = world.add_craft(steering_burn_craft(), craft_types());
  const auto sa = *world.open_control(a);
  const auto sb = *world.open_control(b);
  world.control(sa)->hold({std::nullopt, 0, 0.75});
  world.control(sb)->hold({std::nullopt, 0, -0.5});
  submit_throttle(world, a, 0.6);
  std::array pilots{sa, sb};
  REQUIRE(game.advance(app::TickScheduler::REAL_TIME_STEP_SEC, false).completed_steps == 1);
  const auto &first = world.craft(a).control();
  const auto &second = world.craft(b).control();
  REQUIRE(first.manual_steering() == 0.75);
  REQUIRE(second.manual_steering() == -0.5);

  // Detaching the first pilot releases its steering but keeps its throttle; the other is left.
  world.control(sa)->set_attached(false);
  std::array remaining{sb};
  CHECK(game.advance(0, true).completed_steps == 0);
  REQUIRE(game.paused);
  CHECK(first.manual_steering() == 0);
  CHECK(first.throttle() == 0.6);
  CHECK(second.manual_steering() == -0.5);

  world.control(sb)->set_attached(false);
  const std::array<world::ControlSessionId, 0> none{};
  world.submit(flop::world::StepWarp{5});
  CHECK(game.advance(0, false).commands.empty());
  CHECK(world.warp().warp == 1);
  const auto limited = game.advance(0, true);
  CHECK(second.manual_steering() == 0);
  CHECK(first.throttle() == 0.6);
  REQUIRE(limited.commands.front().warp);
  CHECK(limited.commands.front().warp->requested == 50);
  CHECK(limited.commands.front().warp->effective == 20);
  submit_throttle(world, a, 0);
  world.submit(flop::world::StepWarp{1});
  const auto warp = game.advance(0, false);
  REQUIRE(warp.commands.back().warp);
  CHECK(warp.commands.back().warp->effective == 50);
  CHECK(world.warp().warp == 50);
}

TEST_CASE("two pilots share one clock and keep throttle on each craft through takeover") {
  using namespace flop;
  app::Game game;
  game.scene.universe = std::make_unique<Universe>(
      UniverseConfig{.bodies = std::vector{root_body()}, .resources = resource_types()}
  );
  auto &world = *game.scene.universe;
  const auto a = world.add_craft(steering_burn_craft(), craft_types());
  const auto b = world.add_craft(steering_burn_craft(), craft_types());
  const auto &first = world.craft(a);
  const auto &second = world.craft(b);
  constexpr double step = app::TickScheduler::REAL_TIME_STEP_SEC;
  std::array<input::PilotController, 2> pilots;
  REQUIRE(pilots[0].assign(world, a));
  REQUIRE(pilots[1].assign(world, b));
  const auto hold_all = [&] {
    for (auto &pilot : pilots)
      if (auto *session = world.control(pilot.session())) session->hold(pilot.sample());
  };
  CHECK(world.ut_sec() == 0);
  world.control(pilots[0].session())->submit(flop::world::SetThrottle{0.6});
  world.control(pilots[1].session())->submit(flop::world::SetThrottle{0.1});
  pilots[0].apply(input::SetThrottleRate{1});
  pilots[0].apply(input::SetSteering{0.5});
  pilots[1].apply(input::SetThrottleRate{-1});
  pilots[1].apply(input::SetSteering{-0.25});
  hold_all();
  const auto result = game.advance(step, false);
  REQUIRE_FALSE(result.blocked);
  REQUIRE(result.commands.size() == 2);
  REQUIRE(result.completed_steps == 1);
  CHECK(world.ut_sec() == Approx(step));
  CHECK(first.control().manual_steering() == 0.5);
  CHECK(second.control().manual_steering() == -0.25);
  CHECK(first.control().throttle() == Approx(0.605));
  CHECK(second.control().throttle() == Approx(0.095));
  pilots[1].release(world);
  CHECK(first.control().manual_steering() == 0.5);
  CHECK(second.control().manual_steering() == 0);
  REQUIRE(pilots[0].assign(world, b));
  CHECK(first.control().manual_steering() == 0);
  pilots[0].apply(input::SetThrottleRate{1});
  pilots[0].apply(input::SetSteering{-1});
  hold_all();
  REQUIRE(game.advance(step, false).completed_steps == 1);
  CHECK(first.control().throttle() == Approx(0.605));
  CHECK(second.control().throttle() == Approx(0.1));
  CHECK(second.control().manual_steering() == -1);
  pilots[0].release(world);
  submit_throttle(world, b, 0);
  world.submit(flop::world::StepWarp{4});
  CHECK_FALSE(game.advance(0, false).blocked);
  REQUIRE(world.warp().warp == 20);
  const auto fuel = tank_fuel(first);
  const auto other_fuel = tank_fuel(second);
  world.submit(flop::world::StepWarp{1});
  const auto limited = game.advance(step, false);
  REQUIRE(limited.commands.back().warp);
  CHECK(limited.commands.back().warp->requested == 50);
  CHECK(limited.commands.back().warp->effective == 20);
  CHECK(world.warp().warp == 20);
  CHECK(limited.completed_steps == 1);
  CHECK(world.ut_sec() == Approx(22 * step));
  CHECK(tank_fuel(first) < fuel);
  CHECK(tank_fuel(second) == other_fuel);
  CHECK(world.sample_live_craft(a)->ut_sec == world.sample_live_craft(b)->ut_sec);
}

TEST_CASE("App pause defers commands and resume applies held throttle once per due step") {
  using namespace flop;
  app::Game game;
  game.scene.universe = std::make_unique<Universe>(
      UniverseConfig{.bodies = std::vector{root_body()}, .resources = resource_types()}
  );
  auto &universe = *game.scene.universe;
  const auto a = universe.add_craft(burn_craft(), craft_types());
  const auto b = universe.add_craft(burn_craft(), craft_types());
  const auto sa = universe.open_control(a).value();
  const auto sb = universe.open_control(b).value();
  const std::array pilots{sa, sb};
  constexpr auto step = world::NOMINAL_STEP_SEC;
  CHECK(game.advance(step / 2, false).completed_steps == 0);
  universe.control(sa)->submit(world::SetThrottle{0.4});
  universe.control(sa)->submit(world::SetThrottle{1.0});
  universe.control(sa)->submit(world::SetThrottle{0.0});
  universe.submit(world::StepWarp{4});
  CHECK(game.advance(step, true).commands.empty());
  REQUIRE(game.paused);
  universe.control(sb)->hold({std::nullopt, 0.005, 0});
  universe.submit(world::StepWarp{1});
  const auto paused = game.advance(1, false);
  CHECK(paused.commands.empty());
  CHECK(paused.completed_steps == 0);
  CHECK(universe.warp().warp == 1);
  CHECK(universe.craft(b).control().throttle() == 0);
  CHECK(universe.ut_sec() == 0);

  const auto service = game.advance(step / 2, true);
  REQUIRE(service.commands.size() == 5);
  for (std::size_t i = 0; i < 3; ++i)
    CHECK(service.commands[i].status == CommandRouter::Status::applied);
  CHECK(universe.craft(a).control().throttle() == 0);
  REQUIRE(service.commands.back().warp);
  CHECK(service.commands.back().warp->requested == 50);
  CHECK(service.commands.back().warp->effective == 20);
  CHECK(universe.craft(b).control().throttle() == 0);
  CHECK(service.completed_steps == 0);

  const auto resumed = game.advance(step / 2, false);
  CHECK(resumed.completed_steps == 1);
  CHECK(universe.craft(b).control().throttle() == Approx(0.005));
  CHECK(universe.ut_sec() == Approx(20 * step));
  const auto catchup = game.advance(2 * step, false);
  CHECK(catchup.completed_steps == 2);
  CHECK(universe.craft(b).control().throttle() == Approx(0.015));
}

TEST_CASE("Universe services ordered commands without advancing or consuming held input") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(burn_craft(), craft_types());
  const auto session = universe.open_control(id).value();
  universe.control(session)->hold({std::nullopt, 0.005, 0});
  const auto fuel = tank_fuel(universe.craft(id));
  universe.control(session)->submit(SetThrottle{0.25});
  universe.submit(StepWarp{4});
  const auto service = universe.step(StepRequest::service);
  REQUIRE(service.commands.size() == 2);
  CHECK(service.commands[0].session == session);
  CHECK(service.commands[0].status == CommandRouter::Status::applied);
  REQUIRE(service.commands[1].warp);
  CHECK(service.commands[1].warp->effective == 20);
  CHECK(universe.warp().warp == 20);
  CHECK_FALSE(service.advanced);

  const auto repeated = universe.step(StepRequest::service);
  CHECK_FALSE(repeated.advanced);
  CHECK(repeated.commands.empty());
  CHECK(universe.ut_sec() == 0);
  CHECK(universe.craft(id).control().throttle() == 0.25);
  CHECK(tank_fuel(universe.craft(id)) == fuel);

  REQUIRE(universe.step().advanced);
  CHECK(universe.ut_sec() == Approx(20 * NOMINAL_STEP_SEC));
  CHECK(universe.craft(id).control().throttle() == Approx(0.255));
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().throttle() == Approx(0.260));
}

TEST_CASE("The Universe warp ladder climbs, descends, and cancels in submission order") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}});
  universe.submit(StepWarp{1});
  universe.submit(StepWarp{1});
  universe.submit(StepWarp{1});
  universe.submit(StepWarp{-1});
  universe.submit(CancelWarp{});
  const auto result = universe.step(StepRequest::service);
  const std::array expected{2.0, 5.0, 10.0, 5.0, 1.0};
  REQUIRE(result.commands.size() == expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    REQUIRE(result.commands[i].warp);
    CHECK(result.commands[i].warp->effective == expected[i]);
  }
  CHECK(universe.warp().warp == 1);
  CHECK(universe.ut_sec() == 0);
}

TEST_CASE("Universe clamps warp against post-command throttle and held input") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(burn_craft(), craft_types());
  const auto session = universe.open_control(id).value();
  universe.submit(StepWarp{5});
  SECTION("discrete throttle after the warp intent") {
    universe.control(session)->submit(SetThrottle{0.6});
  }
  SECTION("held absolute throttle supersedes the rate") {
    universe.control(session)->hold({0.6, 0.005, 0});
  }

  const auto service = universe.step(StepRequest::service);
  CHECK_FALSE(service.advanced);
  CHECK(universe.warp().warp == 20);
  REQUIRE(service.commands.front().warp);
  CHECK(service.commands.front().warp->requested == 50);
  CHECK(service.commands.front().warp->effective == 20);
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().throttle() == Approx(0.6));
}

TEST_CASE("Interactions and contacts still limit warp with autosteer enabled") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types(),
                     .physics = {.enabled = true}});
  auto config = burn_craft();
  config.parts.front().plugins.front().values = CommandConfig{true};
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, flop::craft::plugin::ReactionWheelConfig{40}}
  );
  const flop::physics::PartColliders square{{{{-.5, -.5}, {.5, -.5}, {.5, .5}, {-.5, .5}}}};
  auto types = craft_types();
  for (auto &type : types) type.colliders = square;
  const auto first = universe.add_craft(config, types);
  bool contact = false;
  SECTION("predicted interaction") { config.orbit->state.position.x += 5; }
  SECTION("contact") {
    config.orbit->state.position.x += 1.1;
    config.orbit->state.velocity.x -= 10;
    contact = true;
  }
  const auto second = universe.add_craft(config, types);
  const auto session = universe.open_control(first).value();
  universe.control(session)->submit(ToggleAutoSteer{});
  universe.control(session)->submit(AimAutoSteer{0.5});
  if (contact) {
    bool advanced = false;
    for (int attempt = 0; attempt < 4 && !advanced; ++attempt) {
      const auto result = universe.step();
      REQUIRE_FALSE(result.blocked);
      advanced = result.advanced;
    }
    REQUIRE(advanced);
  }
  universe.submit(StepWarp{5});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  CHECK(universe.warp().warp == 20);
  CHECK(universe.craft(first).find_auto_steer_command()->auto_steer_enabled());
  CHECK(std::ranges::any_of(universe.warp().limits, [=](const auto &limit) {
    return contact ? limit.first == first && limit.reason == WarpLimitReason::contact
                   : limit.first == first && limit.second == second &&
                         limit.reason == WarpLimitReason::interaction;
  }));
}

TEST_CASE("Universe uses the entry lock on descent and discards locked held pulses") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(burn_craft(), craft_types());
  const auto session = universe.open_control(id).value();
  universe.submit(StepWarp{5});
  CHECK_FALSE(universe.step(StepRequest::service).advanced);
  REQUIRE(universe.warp().rails_only);

  universe.control(session)->hold({1.0, 0.005, 0.3});
  SECTION("warp intent comes before throttle") {
    universe.submit(StepWarp{-1});
    universe.control(session)->submit(SetThrottle{1.0});
  }
  SECTION("throttle comes before warp intent") {
    universe.control(session)->submit(SetThrottle{1.0});
    universe.submit(StepWarp{-1});
  }
  const auto descent = universe.step();
  REQUIRE(descent.commands.size() == 2);
  CHECK(
      std::ranges::count(
          descent.commands, CommandRouter::Status::unsupported, &CommandRouter::Result::status
      ) == 1
  );
  REQUIRE(descent.advanced);
  CHECK(universe.warp().warp == 20);
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().throttle() == 0);
  CHECK(universe.craft(id).control().manual_steering() == 0);

  universe.control(session)->hold({0.4, 0.005, 0});
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().throttle() == Approx(0.4));
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().throttle() == Approx(0.405));
}

TEST_CASE("Manual warp suspends active autosteer without waiting for settling") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = burn_craft();
  config.parts.front().plugins.front().values = CommandConfig{true};
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, flop::craft::plugin::ReactionWheelConfig{40}}
  );
  const flop::physics::PartColliders square{{{{-.5, -.5}, {.5, -.5}, {.5, .5}, {-.5, .5}}}};
  auto types = craft_types();
  for (auto &type : types)
    type.colliders = square;
  const auto id = universe.add_craft(config, std::move(types));
  const std::array colliders{square, square};
  UniversePhysicsAccess::enable(
      universe, id, id, colliders, {}, {100, 10}, 4, LocalPhysicsPolicy::event_driven
  );
  const auto session = universe.open_control(id).value();
  universe.control(session)->submit(ToggleAutoSteer{});
  universe.control(session)->submit(AimAutoSteer{0.5});
  REQUIRE(universe.step().advanced);
  REQUIRE(universe.craft(id).control().steering() != 0.0);
  const auto before = universe.sample_live_craft(id).value();
  const auto &craft = universe.craft(id);
  const auto momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  const auto heading = craft.newtonian().angle_rad();
  const auto target = craft.find_auto_steer_command()->auto_steer_target_rad();
  SECTION("a pending load still blocks while the craft is settling") {
    auto *mutable_craft = static_cast<CraftAccess &>(universe).mutable_craft(id);
    mutable_craft->newtonian().apply_torque_at_part(0, 1);
    universe.submit(StepWarp{5});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    CHECK(universe.warp().warp == 20);
    REQUIRE_FALSE(universe.warp().limits.empty());
    CHECK(universe.warp().limits.front().reason == WarpLimitReason::pending_part_load);
    CHECK(craft.find_auto_steer_command()->auto_steer_enabled());
    return;
  }
  SECTION("settling alone does not block the handoff") {
    universe.submit(StepWarp{5});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    REQUIRE(universe.warp().warp == 50);
    CHECK_FALSE(universe.autosteer_actuation_permitted(id));
    CHECK(craft.find_auto_steer_command()->auto_steer_enabled());
    CHECK(craft.find_auto_steer_command()->auto_steer_target_rad() == target);
    CHECK(craft.control().steering() == 0);
    CHECK(craft.newtonian().angle_rad() == Approx(heading));
    CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == Approx(momentum));
    CHECK(universe.sample_live_craft(id)->state == before.state);
    REQUIRE(universe.step().advanced);
    CHECK(craft.control().steering() == 0);
    universe.submit(StepWarp{-1});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    CHECK(universe.autosteer_actuation_permitted(id));
    CHECK(craft.find_auto_steer_command()->auto_steer_enabled());
    REQUIRE(universe.step().advanced);
    CHECK(craft.control().steering() != 0);
  }
}

TEST_CASE("Universe limits warp for realizable steering and restores the single solver on return") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = burn_craft();
  config.parts.front().plugins.front().values = CommandConfig{true};
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, flop::craft::plugin::ReactionWheelConfig{40}}
  );
  const flop::physics::PartColliders square{{{{-.5, -.5}, {.5, -.5}, {.5, .5}, {-.5, .5}}}};
  auto types = craft_types();
  for (auto &type : types)
    type.colliders = square;
  const auto id = universe.add_craft(config, std::move(types));
  const std::array colliders{square, square};
  UniversePhysicsAccess::enable(
      universe, id, id, colliders, {}, {100, 10}, 4, LocalPhysicsPolicy::event_driven
  );
  const auto session = universe.open_control(id).value();
  universe.control(session)->submit(ToggleAutoSteer{});
  bool should_clamp = false;
  bool should_remain_enabled = true;
  SECTION("an aligned passive hold permits rails") {}
  SECTION("automatic torque does not limit warp") {
    universe.control(session)->submit(AimAutoSteer{0.5});
  }
  SECTION("a disabled wheel cannot realize automatic torque") {
    should_remain_enabled = false;
    universe.control(session)->submit(AimAutoSteer{0.5});
    universe.control(session)->submit(
        SetPluginEnabled{
            {flop::craft::PartId("pod"), flop::craft::PluginId("ReactionWheelPlugin")}, false
        }
    );
  }
  SECTION("a manual held command is included in the preview") {
    universe.control(session)->hold({std::nullopt, 0, 0.25});
    should_clamp = true;
  }
  SECTION("throttle still limits warp with autosteer enabled") {
    universe.control(session)->submit(SetThrottle{0.5});
    should_clamp = true;
  }

  universe.submit(StepWarp{5});
  const auto service = universe.step(StepRequest::service);
  CHECK_FALSE(service.advanced);
  CHECK(universe.ut_sec() == 0);
  CHECK(universe.craft(id).control().manual_steering() == 0);
  CHECK(universe.craft(id).newtonian().angular_momentum_kg_m2_per_s() == 0);
  CHECK(universe.warp().warp == (should_clamp ? 20 : 50));
  CHECK(
      universe.craft(id).find_auto_steer_command()->auto_steer_enabled() == should_remain_enabled
  );
  CHECK((UniversePhysicsAccess::neighborhood(universe) != nullptr) == should_clamp);
  if (!should_clamp) {
    universe.submit(StepWarp{-1});
    CHECK_FALSE(universe.step(StepRequest::service).advanced);
    CHECK(universe.warp().warp == 20);
    CHECK(
        universe.craft(id).find_auto_steer_command()->auto_steer_enabled() == should_remain_enabled
    );
    CHECK(UniversePhysicsAccess::neighborhood(universe)->contains(id));
    CHECK(universe.ut_sec() == 0);
  }
}

TEST_CASE("A finite trajectory outside the analytic domain advances by numerical fallback") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = burn_craft();
  config.orbit->state = {{1e220, 0}, {0, 3}};
  const auto id = universe.add_craft(config, craft_types());
  const auto before = universe.sample_live_craft(id).value();
  const auto result = universe.step();
  REQUIRE_FALSE(result.blocked);
  REQUIRE(result.advanced);
  REQUIRE(result.facts.size() == 1);
  const auto &fallback = std::get<NumericalFallback>(result.facts.front());
  CHECK(fallback.craft_id == id);
  CHECK_FALSE(fallback.neighborhood_frame);
  CHECK(fallback.ut_sec == universe.ut_sec());
  const auto after = universe.sample_live_craft(id).value();
  CHECK(is_finite(after.state.position));
  CHECK(is_finite(after.state.velocity));
  CHECK(after.state.position.x == before.state.position.x);
  CHECK(after.state.position.y == Approx(3 * NOMINAL_STEP_SEC));
  CHECK(after.state.velocity.approx(before.state.velocity, 0, 1e-12));
}

TEST_CASE("An unrecoverable initial trajectory freezes without inventing a position") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto healthy = universe.add_craft(burn_craft(), craft_types());
  auto overflowing = burn_craft();
  const double largest = std::numeric_limits<double>::max();
  overflowing.orbit->state.position = {largest, largest};
  const auto invalid = universe.add_craft(overflowing, craft_types());
  const auto before = universe.craft(healthy).orbit_state();
  submit_throttle(universe, healthy, 0.5);

  const auto result = universe.step();
  REQUIRE_FALSE(result.blocked);
  CHECK(result.advanced);
  const auto &frozen = std::get<FrozenCraft>(result.facts.front());
  CHECK(frozen.failure.craft_id == invalid);
  CHECK(frozen.failure.reason == TickBlockReason::invalid_trajectory);
  CHECK_FALSE(frozen.last_valid_ut_sec);
  CHECK_FALSE(universe.sample_live_craft(invalid));
  CHECK(universe.craft_is_frozen(invalid));
  CHECK(universe.craft(healthy).orbit_state() != before);
  CHECK(universe.ut_sec() == Approx(NOMINAL_STEP_SEC));
  REQUIRE(result.commands.size() == 1);
  CHECK(result.commands.front().status == CommandRouter::Status::applied);
}

TEST_CASE("Contact refinement preserves held input and fuel through a control handoff") {
  using namespace flop::world;
  using flop::craft::PartAttachmentConfig;
  using flop::physics::PartColliders;
  constexpr double speed = 300;
  const PartColliders square{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  const auto burn_after_approach = [&](bool contact) {
    Universe universe({
        .bodies = {root_body()},
        .resources = resource_types(),
        .physics = {.enabled = true, .recenter = {100, 0.1}},
    });
    auto types = craft_types();
    types[0].colliders = types[1].colliders = square;
    types[0].attachment_nodes = {{"bottom", {0, -1}}};
    types[1].attachment_nodes = {{"top", {0, 1}}};
    auto first = steering_burn_craft();
    first.parts[0].plugins.front() = {"CommandPlugin", true, CommandConfig{true}};
    first.parts[0].attachments = {PartAttachmentConfig{"bottom", "engine", "top"}};
    first.parts[1].attachments = {PartAttachmentConfig{"top", "pod", "bottom"}};
    auto second = first;
    second.orbit->state.position += Vec2d{2 + speed * NOMINAL_STEP_SEC / 2, contact ? 0.0 : 50.0};
    second.orbit->state.velocity += Vec2d{-speed, 0};
    const auto receiver = universe.add_craft(first, types);
    const auto striker = universe.add_craft(second, types);
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    const auto approach = universe.step();
    REQUIRE_FALSE(approach.blocked);
    const auto impact = std::ranges::find_if(approach.facts, [](const auto &fact) {
      const auto *part = std::get_if<PartCollision>(&fact);
      return part && part->contact_phase == ContactPhase::first_impact;
    });
    REQUIRE((impact != approach.facts.end()) == contact);
    const auto first_episode =
        contact ? std::get<PartCollision>(*impact).episode : CollisionEpisodeId{};
    const auto session = universe.open_control(receiver).value();
    auto &control = *universe.control(session);
    control.submit(SetThrottle{0.3});
    control.submit(ToggleAutoSteer{});
    control.submit(SelectAutoSteerHold{flop::craft::AutoSteerMode::maneuver, 0});
    control.submit(SetManeuverGuidance{Vec2d{0, 1}});
    control.hold({std::nullopt, 0.2, 0.5});
    if (contact) {
      for (auto &craft : universe.crafts()) {
        if (static_cast<CraftId>(craft.runtime_id()) == striker)
          craft.newtonian().apply_force_at_part(0, {}, {-120000, 0});
      }
    }
    universe.submit(StepWarp{4});
    static thread_local int outer_intervals;
    outer_intervals = 0;
    const auto committed = UniverseTickAccess::step(
        universe, +[](Universe &world, double dt, bool locked, bool held) {
          using flop::orbit::OrbitState;
          const auto receiver_id = world.craft_ids().front();
          const auto origin = world.craft(receiver_id).origin_id();
          const Vec2d reference_velocity{0, 5000};
          CoordFrameSnapshot start{{world.ut_sec(), {{}, reference_velocity}, origin}};
          struct PartMomentum {
            CraftId craft;
            std::size_t index;
            double mass;
            CoordState state;
            Vec2d gravity;
          };
          std::vector<PartMomentum> parts;
          Vec2d known_impulse;
          for (const auto id : world.craft_ids()) {
            const auto &craft = world.craft(id);
            const auto native = world.sample_live_craft(id).value();
            const auto gravity = world.acceleration_m_per_s2(
                {OrbitState{native.ut_sec, native.state, native.output_origin_id},
                 {},
                 craft.origin_id()}
            );
            const auto states = world.sample_craft_parts(id, start);
            for (std::size_t index = 0; index < states.size(); ++index)
              parts.push_back(
                  {id,
                   index,
                   craft.resources().part_mass_kg(craft.parts()[index]),
                   states[index],
                   gravity}
              );
            for (const auto &load : craft.newtonian().pending_part_loads())
              known_impulse +=
                  dt * load.force_in_part_newtons.rotate(states[load.part_index].pose.angle_rad);
          }

          ++outer_intervals;
          CHECK(dt == Approx(2.5 * NOMINAL_STEP_SEC));
          CHECK(held == (outer_intervals == 1));
          auto result = UniverseTickAccess::interval(world, dt, locked, held);
          if (result.blocked) return result;

          auto end = start;
          end.origin.epoch = world.ut_sec();
          end.origin.state.position += dt * reference_velocity;
          Vec2d momentum_change;
          for (const auto &[id, index, mass, state, gravity] : parts) {
            const auto &craft = world.craft(id);
            const auto mass_after = craft.resources().part_mass_kg(craft.parts()[index]);
            const auto velocity = world.sample_craft_parts(id, end)[index].velocity_m_per_s;
            momentum_change += mass_after * velocity - mass * state.velocity_m_per_s;
            known_impulse +=
                dt * mass_after * gravity + (mass_after - mass) * state.velocity_m_per_s;
            // The fixture's engine uses a 100 s specific impulse and a +x nozzle.
            if (id == receiver_id && index == 1)
              known_impulse +=
                  (mass - mass_after) * (100 * 9.8) * Vec2d{1, 0}.rotate(state.pose.angle_rad);
          }
          CHECK((momentum_change - known_impulse).length() < 0.5);
          return result;
        }
    );
    REQUIRE_FALSE(committed.blocked);
    CHECK(outer_intervals == 8);
    REQUIRE(committed.advanced);
    REQUIRE(committed.commands.size() == 5);
    CHECK(std::ranges::all_of(committed.commands, [](const auto &command) {
      return command.status == CommandRouter::Status::applied;
    }));
    CHECK(universe.ut_sec() == Approx(21 * NOMINAL_STEP_SEC));
    CHECK(universe.warp().warp == 20);
    const auto &craft = universe.craft(receiver);
    CHECK(craft.control().throttle() == Approx(0.5));
    CHECK(craft.control().manual_steering() == Approx(0.5));
    REQUIRE(craft.find_auto_steer_command());
    CHECK(
        craft.find_auto_steer_command()->auto_steer_mode() == flop::craft::AutoSteerMode::maneuver
    );
    if (contact) {
      CHECK(std::ranges::any_of(committed.facts, [&](const auto &fact) {
        const auto *part = std::get_if<PartCollision>(&fact);
        return part && part->episode == first_episode &&
               part->contact_phase == ContactPhase::continued;
      }));
    }
    return tank_fuel(craft);
  };
  const double unimpeded = burn_after_approach(false);
  CHECK(unimpeded < 100);
  CHECK(burn_after_approach(true) == Approx(unimpeded).margin(1e-10));
}

TEST_CASE("An independent 20x burn follows the same cadence while another world refines contact") {
  using namespace flop::world;
  const auto run = [&](bool encounter) {
    Universe universe(
        {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
    );
    auto types = craft_types();
    const flop::physics::PartColliders square{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
    types[0].colliders = types[1].colliders = square;
    const auto burner = universe.add_craft(steering_burn_craft(), types);
    if (encounter) {
      for (int i = 0; i < 2; ++i) {
        CraftConfig pod{
            "Encounter pod",
            CraftOrbitState{"Hamswell", {{3.04e6 + i * 6.0, 0}, {-300.0 * i, 5000}}, 0},
            {},
            {{"Pod", "pod", "Pod", {}, 0, {}, {}}}
        };
        universe.add_craft(std::move(pod), types);
      }
    }
    submit_throttle(universe, burner, 0.6);
    universe.submit(StepWarp{4});
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    (void)hold_input(universe, burner, 0.01, 0.2);
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    REQUIRE(result.advanced);
    CHECK(universe.ut_sec() == Approx(NOMINAL_STEP_SEC * 20));
    CHECK(std::ranges::any_of(result.facts, [](const auto &fact) {
            return std::holds_alternative<PartCollision>(fact);
          }) == encounter);
    const auto &craft = universe.craft(burner);
    return std::tuple{craft.orbit_state(), tank_fuel(craft), craft.newtonian().angle_rad()};
  };
  const auto solitary = run(false);
  const auto alongside = run(true);
  const auto &[solitary_seed, solitary_fuel, solitary_angle] = solitary;
  const auto &[alongside_seed, alongside_fuel, alongside_angle] = alongside;
  CHECK(solitary_fuel == alongside_fuel);
  CHECK(solitary_seed.epoch == alongside_seed.epoch);
  CHECK(solitary_seed.origin_id == alongside_seed.origin_id);
  CAPTURE(
      (solitary_seed.state.position - alongside_seed.state.position).length(),
      (solitary_seed.state.velocity - alongside_seed.state.velocity).length(),
      solitary_angle - alongside_angle
  );
  // Synchronizing an independent solver at a system-wide checkpoint can
  // shorten its integration steps, while preserving the prepared burn.
  CHECK((solitary_seed.state.position - alongside_seed.state.position).length() < 0.01);
  CHECK((solitary_seed.state.velocity - alongside_seed.state.velocity).length() < 0.01);
  CHECK(solitary_angle == Approx(alongside_angle).margin(0.001));
}


TEST_CASE("Collision announcements retain both first impacts alongside a warp stop") {
  using namespace flop::world;
  test::CollisionFixture fixture(test::CollisionFixture::Kind::three, 20);
  auto &universe = fixture.universe;
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  auto step = universe.step();
  REQUIRE_FALSE(step.blocked);
  flop::app::GameUpdate update;
  update.facts = std::move(step.facts);
  const auto pilot = fixture.ids[0];
  update.facts.emplace_back(
      PhysicsStop{pilot, fixture.ids[1], universe.ut_sec(), PhysicsStopReason::interaction, true}
  );
  const flop::view::camera::State camera{pilot};
  auto announced =
      update.collision_announcements(universe, flop::view::ViewMode::map, camera, {800, 600});
  std::ranges::sort(announced);
  CHECK(
      (announced == std::vector<std::string>{
                        "target collision with left striker", "target collision with striker"
                    })
  );
}

TEST_CASE("Collision announcements use the flight viewport and include unpiloted craft") {
  using namespace flop;
  using namespace flop::world;
  test::CollisionFixture fixture(test::CollisionFixture::Kind::three, 1);
  auto &universe = fixture.universe;
  view::camera::State camera{fixture.ids[0]};
  // frame the collision checks with a 12-meter visible height at 800 by 600 pixels
  camera.lens_span_meters = 12;
  app::GameUpdate update;
  PartCollision collision{};
  collision.episode = CollisionEpisodeId{1};
  collision.contact_phase = ContactPhase::first_impact;
  collision.first.craft = fixture.ids[1];
  collision.second.craft = fixture.ids[2];
  collision.frame.origin = {universe.ut_sec(), {{3e6, 0}, {0, 5000}}, universe.origin_id("Root")};
  collision.point_meters = {1000, 0};
  update.facts.emplace_back(collision);
  update.facts.emplace_back(collision); // Multiple part contacts in one episode.
  collision.episode = CollisionEpisodeId{2};
  collision.point_meters = {};
  update.facts.emplace_back(collision);
  collision.episode = CollisionEpisodeId{3};
  collision.contact_phase = ContactPhase::continued;
  update.facts.emplace_back(collision);

  // The recorded impact is distant, but both craft are now in view.
  CHECK(
      update.collision_announcements(universe, view::ViewMode::flight, camera, {800, 600}).empty()
  );
  view::camera::State remote{fixture.ids[0]};
  remote.offset = {1000, 0};
  const auto flight =
      update.collision_announcements(universe, view::ViewMode::flight, remote, {800, 600});
  CHECK(
      (flight == std::vector<std::string>{
                     "striker collision with left striker", "striker collision with left striker"
                 })
  );
  const auto map =
      update.collision_announcements(universe, view::ViewMode::map, camera, {800, 600});
  CHECK(
      (map == std::vector<std::string>{
                  "striker collision with left striker", "striker collision with left striker"
              })
  );
  const view::camera::State unavailable_camera;
  CHECK(
      update.collision_announcements(universe, view::ViewMode::map, unavailable_camera, {0, 0}) ==
      map
  );

  update.facts.clear();
  collision.episode = CollisionEpisodeId{4};
  collision.contact_phase = ContactPhase::first_impact;
  collision.point_meters = {1000, 0};
  update.facts.emplace_back(collision);
  view::camera::State edge{fixture.ids[0]};
  edge.offset = {10.5, 0};
  edge.lens_span_meters = camera.lens_span_meters;
  CHECK(update.collision_announcements(universe, view::ViewMode::flight, edge, {800, 600}).empty());
  view::camera::State rotated{fixture.ids[0]};
  rotated.offset = edge.offset;
  rotated.lens_span_meters = edge.lens_span_meters;
  rotated.orientation_rad = std::numbers::pi / 2;
  CHECK(
      update.collision_announcements(universe, view::ViewMode::flight, rotated, {800, 600})
          .size() == 1
  );

  // A sprite can remain visible after its craft center and collider leave the viewport.
  craft::plugin::SpriteConfig sprite;
  sprite.quad.size_meters = {4, 4};
  craft::CraftConfig config{
      "Edge sprite",
      craft::CraftOrbitState{"Root", {{3e6 + 9, 0}, {0, 5000}}, 0},
      {},
      {{"Pod", "pod", "Pod", {}, 0, {}, {{"Sprite", true, sprite}}}},
      true
  };
  const std::vector<craft::PartTypeConfig> types{{"Pod", "Pod", 10, true, {}}};
  const auto edge_sprite = universe.add_craft(config, types);
  config.name = "Far craft";
  config.orbit->state.position.x += 100;
  config.parts.front().plugins.clear();
  const auto far = universe.add_craft(config, types);
  update.facts.clear();
  collision.first.craft = edge_sprite;
  collision.second.craft = far;
  update.facts.emplace_back(collision);
  CHECK(update.collision_announcements(universe, view::ViewMode::flight, camera, {800, 600}).empty());
  auto *mutable_edge = static_cast<CraftAccess &>(universe).mutable_craft(edge_sprite);
  mutable_edge->part("pod").get_plugin<craft::plugin::SpritePlugin>()->set_enabled(false);
  CHECK(update.collision_announcements(universe, view::ViewMode::flight, camera, {800, 600}).size() == 1);
}

TEST_CASE("Ground announcements use surface gravity, visibility, control and relative speed") {
  using namespace flop;
  using namespace flop::world;
  double surface_gravity_m_per_s2 = 9.8;
  double below_gate_sec = 3.19;
  double above_gate_sec = 3.20;
  SECTION("Earth-like gravity") {}
  SECTION("low gravity") {
    surface_gravity_m_per_s2 = 1.62;
    below_gate_sec = 7.85;
    above_gate_sec = 7.86;
  }
  world::test::CollisionFixture fixture{
      world::test::CollisionFixture::Kind::centered, 1, 10, true, surface_gravity_m_per_s2
  };
  const auto id = fixture.ids.front();
  const auto &universe = fixture.universe;
  const view::camera::State camera{id};
  view::camera::State distant{id};
  distant.offset = {1000, 0};
  const std::string name{universe.craft(id).name()};
  const std::vector<std::string> touchdown{name + " touched down on Root"};
  const std::vector<std::string> crash{name + " crashed into Root"};
  app::GameUpdate update;
  auto &ground = std::get<TerrainContact>(update.facts.emplace_back(TerrainContact{
      .terrain = {universe.body("Root").id(), 0},
      .part = {id, universe.craft(id).parts().front().part_id()},
      .ut_sec = universe.ut_sec(),
      .frame = {},
      .point_meters = {},
      .outward_normal = {1, 0},
      .incoming_m_per_s = {-5, 0},
      .normal_impulse_newton_sec = 1,
      .continued = false,
      .closing_speed_meters_per_sec = 5,
      .first_impact = true,
      .airborne_sec = below_gate_sec,
      .controlled_at_impact = true
  }));
  const auto announce = [&](const view::camera::State &viewpoint) {
    return update.collision_announcements(universe, view::ViewMode::flight, viewpoint, {800, 600});
  };
  CHECK(announce(camera).empty());
  CHECK(announce(distant).empty());
  ground.first_impact = false;
  ground.sustained_support = true;
  CHECK(announce(camera).empty());
  CHECK(announce(distant) == touchdown);
  ground.controlled_at_impact = false;
  CHECK(announce(camera) == touchdown);
  ground.controlled_at_impact = true;
  ground.airborne_sec = above_gate_sec;
  CHECK(announce(camera) == touchdown);
  ground.incoming_m_per_s = {-6, 8};
  ground.first_impact = true;
  ground.sustained_support = false;
  CHECK(announce(camera) == crash);
}

TEST_CASE("Revisiting an evaluated interval preserves its plugin outputs and settlement") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = steering_burn_craft();
  config.parts.front().plugins.front().values = CommandConfig{true};
  // spinning toward the target, so autosteer enters its braking plan
  config.initial_attitude = {0.0, 1200.0};
  const CraftId id = universe.add_craft(config, craft_types());
  auto &craft = *static_cast<flop::world::CraftAccess &>(universe).mutable_craft(id);
  auto *command = craft.find_auto_steer_command();
  REQUIRE(command != nullptr);
  command->set_auto_steer_enabled(true, 0.0);
  command->set_auto_steer_target(2.0);
  craft.control().set_throttle(1.0);

  constexpr double dt = 0.02;
  bool braking = false;
  for (int i = 0; i < 500 && !braking; ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, dt).blocked);
    braking = craft.control().steering() == -1.0;
  }
  REQUIRE(braking);
  const double mass_after_interval = craft.mass_properties().total_mass_kg;

  // The guard preserves the braking command and the first propellant charge.
  REQUIRE_FALSE(UniverseTickAccess::revisit_interval(universe, dt).blocked);
  CHECK(craft.control().steering() == -1.0);
  CHECK(craft.mass_properties().total_mass_kg == Approx(mass_after_interval));

  // the next interval evaluates normally: still braking, burning again
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, dt).blocked);
  CHECK(craft.control().steering() == -1.0);
  CHECK(craft.mass_properties().total_mass_kg < mass_after_interval);
}


TEST_CASE("A blocked instant remainder preserves the impact and settles the committed duration") {
  using flop::physics::PartColliders;
  using flop::physics::PhysicsNeighborhood;
  using flop::world::CollisionRepresentation;
  using flop::world::CollisionResponse;
  using flop::world::PartCollision;
  using flop::world::TickFact;
  const std::vector<PartColliders> box{{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}};
  Universe universe({.bodies = {root_body()}, .resources = resource_types(),
                     .physics = {.enabled = true}});
  const auto add_pod = [&](Vec2d offset, Vec2d velocity) {
    const auto state = CraftOrbitState{"Hamswell", {Vec2d{3e6, 0} + offset, Vec2d{0, 5000} + velocity}, 0};
    return universe.add_craft(
        {"Pod", state, {}, {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
        {{"Pod", "Pod", 10, true, {}, {}, box.front()}}
    );
  };
  const auto target = add_pod({}, {});
  constexpr double instant_threshold = flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  (void)add_pod({4.5, 1.4}, {-0.6 * instant_threshold, 0});
  const auto downstream = add_pod({-69.7933, -28.8144}, {});
  const auto rapid_target = add_pod({0, 2000}, {});
  const auto rapid_striker = add_pod({3.2, 2000}, {-1.2 * instant_threshold, 0});
  UniversePhysicsAccess::enable(universe, downstream, downstream, box, {5, 4, 0.6f, 0.6f},
                                {100, 10}, 4);

  auto burner = burn_craft();
  burner.orbit->state.position.y = 1000;
  const auto engine_config = std::get<EngineConfig>(burner.parts[1].plugins.front().values);
  const double fuel_per_second = engine_config.thrust_newtons /
                                 (engine_config.isp_sec * 9.8);
  auto burner_types = craft_types();
  for (auto &type : burner_types) type.colliders = box.front();
  const auto burner_id = universe.add_craft(burner, burner_types);
  const std::vector<PartColliders> burner_geometry = {box.front(), box.front()};
  UniversePhysicsAccess::enable(universe, burner_id, burner_id, burner_geometry,
                                {5, 4, 0.6f, 0.6f}, {100, 10}, 4);
  submit_throttle(universe, burner_id, 1.0);
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  const auto *compound = UniversePhysicsAccess::neighborhood(universe, target);
  REQUIRE(compound);
  REQUIRE(compound->representation() == CollisionRepresentation::compound);
  const auto &registered = universe.craft(burner_id);
  const double initial_fuel = tank_fuel(registered);

  std::vector<std::unique_ptr<PhysicsNeighborhood>> occupied;
  while (!PhysicsNeighborhood::at_world_capacity()) {
    occupied.push_back(std::make_unique<PhysicsNeighborhood>(
        universe.orbital_origins(), compound->snapshot()
    ));
  }
  constexpr double requested = 0.6;
  const auto unpowered_velocity = registered.state_at(requested).velocity;
  const double thrust_acceleration = engine_config.thrust_newtons / registered.mass_properties().total_mass_kg;
  const auto blocked = UniverseTickAccess::tick(universe, requested);
  REQUIRE(blocked.blocked);
  REQUIRE(blocked.blocked->reason == TickBlockReason::world_capacity);
  const auto committed = universe.ut_sec();
  REQUIRE(committed > 0);
  REQUIRE(committed < requested);
  const auto instant = [](const TickFact &fact) {
    const auto *collision = std::get_if<PartCollision>(&fact);
    return collision && collision->response == CollisionResponse::instant;
  };
  REQUIRE(std::ranges::count_if(blocked.facts, instant) == 1);
  const auto &impact = std::get<PartCollision>(*std::ranges::find_if(blocked.facts, instant));
  CHECK(impact.first.craft == rapid_target);
  CHECK(impact.second.craft == rapid_striker);
  CHECK(impact.ut_sec > 0);
  CHECK(impact.ut_sec < committed);
  CHECK(blocked.blocked->requested_ut_sec > impact.ut_sec);
  CHECK(tank_fuel(registered) == Approx(initial_fuel - fuel_per_second * committed).epsilon(1e-11));
  CHECK(registered.newtonian().pending_part_loads().empty());
  const auto *engine = registered.parts()[1].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto nozzle = engine->nozzle_frame().lock();
  REQUIRE(nozzle);
  CHECK(nozzle->snapshot().origin.epoch == committed);


  for (const auto id : {target, downstream, burner_id}) {
    const auto *world = UniversePhysicsAccess::neighborhood(universe, id);
    REQUIRE(world);
    CHECK(world->snapshot().origin.epoch == committed);
  }
  const auto sample = universe.sample_live_craft(burner_id);
  REQUIRE(sample);
  const flop::world::CoordFrameSnapshot frame{{committed, sample->state, sample->output_origin_id}};
  CHECK(universe.sample_craft_parts(burner_id, frame).size() == registered.parts().size());

  REQUIRE_FALSE(occupied.empty());
  occupied.pop_back();
  const auto retry = UniverseTickAccess::tick(universe, requested - committed);
  REQUIRE_FALSE(retry.blocked);
  CHECK(std::ranges::none_of(retry.facts, instant));
  CHECK(universe.ut_sec() == Approx(requested));
  const auto final_velocity = registered.state_at(requested).velocity;
  CHECK(final_velocity.x - unpowered_velocity.x == Approx(thrust_acceleration * requested).epsilon(0.05));
  CHECK(tank_fuel(registered) == Approx(initial_fuel - fuel_per_second * requested).epsilon(1e-11));
  CHECK(registered.newtonian().pending_part_loads().empty());
}

TEST_CASE("Velocity reference crossing and manual selection are independent for each craft") {
  using flop::craft::AltitudeReference;
  using flop::craft::VelocityReference;
  Universe world({.bodies = {crossing_root(), crossing_moon()}, .resources = resource_types()});
  auto first_config = burn_craft();
  first_config.orbit->state = {{11200, 0}, {0, 100}};
  auto second_config = first_config;
  second_config.name = "Second";
  second_config.orbit->state = {{0, 11200}, {-100, 0}};
  const auto first = world.add_craft(std::move(first_config), craft_types());
  const auto second = world.add_craft(std::move(second_config), craft_types());
  auto &first_craft = *world.crafts().begin();
  auto &second_craft = *(world.crafts().begin() + 1);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(second_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(first_craft.altitude_reference() == AltitudeReference::datum);
  CHECK(second_craft.altitude_reference() == AltitudeReference::datum);

  const auto session = world.open_control(first);
  REQUIRE(session);
  const auto original = world.sample_live_craft(first)->state;
  world.control(*session)->submit(flop::world::ToggleAltitudeReference{});
  REQUIRE(world.step(flop::world::StepRequest::paused).commands.size() == 1);
  CHECK(first_craft.altitude_reference() == AltitudeReference::terrain);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(second_craft.altitude_reference() == AltitudeReference::datum);
  CHECK(world.sample_live_craft(first)->state == original);
  world.control(*session)->submit(flop::world::ToggleAltitudeReference{});
  REQUIRE(world.step(flop::world::StepRequest::service).commands.size() == 1);
  CHECK(first_craft.altitude_reference() == AltitudeReference::datum);
  world.control(*session)->submit(flop::world::ToggleVelocityReference{});
  const auto result = world.step(flop::world::StepRequest::service);
  REQUIRE_FALSE(result.blocked);
  CHECK(first_craft.velocity_reference() == VelocityReference::surface);
  CHECK(first_craft.altitude_reference() == AltitudeReference::datum);
  CHECK(second_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(world.sample_live_craft(first)->state == original);
  world.control(*session)->submit(flop::world::ToggleVelocityReference{});
  const auto paused = world.step(flop::world::StepRequest::paused);
  CHECK(paused.commands.size() == 1);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(world.sample_live_craft(first)->state == original);

  const auto origin = world.origin_id("Hamswell");
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{10900, 0}, {0, 100}}, origin});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::surface);
  CHECK(first_craft.altitude_reference() == AltitudeReference::terrain);
  CHECK(second_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(second_craft.altitude_reference() == AltitudeReference::datum);
  first_craft.set_velocity_reference(VelocityReference::orbital);
  first_craft.set_altitude_reference(AltitudeReference::datum);
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{10800, 0}, {0, 100}}, origin});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(first_craft.altitude_reference() == AltitudeReference::datum);
  first_craft.set_velocity_reference(VelocityReference::surface);
  first_craft.set_altitude_reference(AltitudeReference::terrain);
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{11100, 0}, {0, 100}}, origin});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(first_craft.altitude_reference() == AltitudeReference::datum);
  CHECK(second_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(world.craft(second).runtime_id() == static_cast<std::uint64_t>(second));
  const auto moon = world.origin_id("Moon");
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{5000, 0}, {0, 100}}, moon});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::surface);
  first_craft.set_velocity_reference(VelocityReference::orbital);
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{10900, 0}, {0, 100}}, origin});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
  UniverseTickAccess::install_seed(world, first, {world.ut_sec(), {{11200, 0}, {0, 100}}, origin});
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(first_craft.velocity_reference() == VelocityReference::orbital);
}

TEST_CASE("Autosteer hold targets use the selected velocity reference") {
  using flop::craft::AutoSteerMode;
  using flop::craft::VelocityReference;
  constexpr double pi = std::numbers::pi;
  Universe world({.bodies = {{"Hamswell", 1000, 100, 10, {}}}, .resources = resource_types()});
  auto config = steering_burn_craft();
  config.orbit->state = {{9000, 0}, {20, 105}};
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = world.add_craft(std::move(config), craft_types());
  auto &vehicle = *world.crafts().begin();
  auto *command = vehicle.find_auto_steer_command();
  REQUIRE(command);
  command->set_auto_steer_enabled(true, 0);
  const auto check_mode = [&](VelocityReference reference, AutoSteerMode mode) {
    vehicle.set_velocity_reference(reference);
    command->set_auto_steer_mode(mode);
    REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.01).blocked);
    const auto sample = world.sample_live_craft(id);
    REQUIRE(sample);
    REQUIRE(sample->craft);
    const auto state = vehicle.reference_state(sample->output_origin_id, sample->state);
    const int orientation = reference == VelocityReference::surface
                                ? flop::orbit::orbital_orientation(state)
                                : sample->craft->orbital_orientation;
    const auto directions = flop::craft::auto_steer_directions(state.velocity, orientation);
    const Vec2d direction = mode == AutoSteerMode::prograde     ? directions.prograde
                            : mode == AutoSteerMode::retrograde ? -directions.prograde
                            : mode == AutoSteerMode::radial_out ? directions.radial_out
                                                                : -directions.radial_out;
    const auto expected = flop::wrap_angle(std::atan2(direction.y, direction.x) - pi / 2);
    CHECK(command->auto_steer_target_rad() == Approx(expected).margin(1e-8));
  };
  for (const auto reference : {VelocityReference::orbital, VelocityReference::surface})
    for (const auto mode :
         {AutoSteerMode::prograde,
          AutoSteerMode::retrograde,
          AutoSteerMode::radial_out,
          AutoSteerMode::radial_in})
      check_mode(reference, mode);
}

TEST_CASE("A rails interval detects both crossings of the velocity reference boundary") {
  using flop::craft::VelocityReference;
  Universe world({.bodies = {crossing_root()}, .resources = resource_types()});
  auto config = burn_craft();
  constexpr double apoapsis_meters = 14000;
  constexpr double periapsis_meters = 8000;
  constexpr double mu = 100 * 1000 * 1000;
  const double speed =
      std::sqrt(mu * (2 / apoapsis_meters - 2 / (apoapsis_meters + periapsis_meters)));
  config.orbit->state = {{apoapsis_meters, 0}, {0, speed}};
  const auto id = world.add_craft(std::move(config), craft_types());
  auto &vehicle = *world.crafts().begin();
  vehicle.set_velocity_reference(VelocityReference::surface);
  const double period =
      2 * std::numbers::pi * std::sqrt(std::pow((apoapsis_meters + periapsis_meters) / 2, 3) / mu);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, period).blocked);
  const auto sample = world.sample_live_craft(id);
  REQUIRE(sample);
  REQUIRE(sample->state.position.length() > 11000);
  CHECK(vehicle.velocity_reference() == VelocityReference::orbital);
}

TEST_CASE("A descending craft switches to surface reference at ten kilometers") {
  using flop::craft::VelocityReference;
  Universe world({.bodies = {crossing_root()}, .resources = resource_types()});
  auto config = burn_craft();
  config.orbit->state = {{11200, 0}, {-50, 40}};
  const auto id = world.add_craft(std::move(config), craft_types());
  REQUIRE(world.craft(id).velocity_reference() == VelocityReference::orbital);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 5).blocked);
  const auto sample = world.sample_live_craft(id);
  REQUIRE(sample);
  CHECK(sample->state.position.length() < 11000);
  CHECK(world.craft(id).velocity_reference() == VelocityReference::surface);
}

TEST_CASE("A craft starting below the boundary resets to surface reference on selection") {
  using flop::craft::AltitudeReference;
  using flop::craft::VelocityReference;
  Universe world({.bodies = {crossing_root()}, .resources = resource_types()});
  auto config = burn_craft();
  // crossing_root has radius 1000, so the boundary sits at 11000 meters
  config.orbit->state = {{5000, 0}, {0, 120}};
  const auto id = world.add_craft(std::move(config), craft_types());
  // a newly added craft keeps its authored default until it is selected or crosses
  CHECK(world.craft(id).velocity_reference() == VelocityReference::orbital);
  // selection, reload and startup all reset the reference mode to the scenario
  world.reset_reference_mode(id);
  CHECK(world.craft(id).velocity_reference() == VelocityReference::surface);
  CHECK(world.craft(id).altitude_reference() == AltitudeReference::terrain);
}

TEST_CASE("Resetting the reference mode re-aligns a manual override to the scenario") {
  using flop::craft::AltitudeReference;
  using flop::craft::VelocityReference;
  Universe world({.bodies = {crossing_root()}, .resources = resource_types()});
  auto below_config = burn_craft();
  below_config.orbit->state = {{5000, 0}, {0, 120}};
  auto above_config = burn_craft();
  above_config.name = "Above";
  above_config.orbit->state = {{11200, 0}, {0, 100}};
  const auto below = world.add_craft(std::move(below_config), craft_types());
  const auto above = world.add_craft(std::move(above_config), craft_types());
  auto &below_craft = *world.crafts().begin();
  auto &above_craft = *(world.crafts().begin() + 1);

  // selecting the below-boundary craft resets it to the scenario surface mode
  world.reset_reference_mode(below);
  CHECK(below_craft.velocity_reference() == VelocityReference::surface);

  // a manual override during flight persists without a boundary crossing
  below_craft.set_velocity_reference(VelocityReference::orbital);
  below_craft.set_altitude_reference(AltitudeReference::datum);
  UniverseTickAccess::publish_at_current_ut(world);
  CHECK(below_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(below_craft.altitude_reference() == AltitudeReference::datum);

  // selecting or reloading the craft resets the ui state back to the scenario
  const auto revision_before = world.automatic_surface_reference_revision(below);
  world.reset_reference_mode(below);
  CHECK(below_craft.velocity_reference() == VelocityReference::surface);
  CHECK(below_craft.altitude_reference() == AltitudeReference::terrain);
  // a reset does not drive the camera reference conversion
  CHECK(world.automatic_surface_reference_revision(below) == revision_before);

  // a manual override on a craft above the boundary is also reset to orbital
  above_craft.set_velocity_reference(VelocityReference::surface);
  above_craft.set_altitude_reference(AltitudeReference::terrain);
  world.reset_reference_mode(above);
  CHECK(above_craft.velocity_reference() == VelocityReference::orbital);
  CHECK(above_craft.altitude_reference() == AltitudeReference::datum);
}
