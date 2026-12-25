// Craft commands and held input enter only through a control session. The router tags each
// command with its session and resolves the session's craft at drain, in submission order, so a
// command never follows a controller to another craft and a closed session fails cleanly.

#include <algorithm>
#include <cmath>
#include <numbers>
#include <type_traits>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/craft/config.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/ids.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/view/input_router.hpp"
#include "flop/world/command_router.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/universe.hpp"

#include "support/universe_tick_access.hpp"

using flop::world::test::UniverseTickAccess;

namespace {

using flop::craft::CraftConfig;
using flop::craft::CraftOrbitState;
using flop::craft::PartId;
using flop::craft::PartTypeConfig;
using flop::craft::PluginId;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;
using flop::craft::plugin::CommandConfig;
using flop::craft::plugin::CommandPlugin;
using flop::craft::plugin::ReactionWheelConfig;
using flop::world::CommandRouter;
using flop::world::ControlSession;
using flop::world::ControlSessionId;
using flop::world::CraftId;
using flop::world::HeldInput;
using flop::world::PluginRef;
using flop::world::Universe;
using Status = flop::world::CommandRouter::Status;

static_assert(!std::is_copy_constructible_v<ControlSession>);
static_assert(!std::is_copy_assignable_v<ControlSession>);
static_assert(!std::is_move_constructible_v<ControlSession>);
static_assert(!std::is_move_assignable_v<ControlSession>);

flop::world::BodyConfig root_body() {
  return {"Hamswell", 1.5e6, 4 * 9.8, 86400, {}};
}

std::vector<ResourceTypeConfig> resource_types() {
  return {{"NTO", "N2O4", 1.0, ResourceFlow::stage}};
}

// one part type "Pod" that installs a command plugin and a reaction wheel, so a
// craft has a command plugin plus a separately toggleable plugin
std::vector<PartTypeConfig> pod_types() {
  return {{"Pod", "Pod", 800, true, {}}};
}

CraftConfig pod_craft(const char *name) {
  CraftConfig config{
      name,
      CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {0.0, 0.0},
      {{"Pod",
        "pod",
        "Pod",
        {0, 0},
        0,
        {},
        {{"CommandPlugin", true, CommandConfig{}},
         {"ReactionWheelPlugin", true, ReactionWheelConfig{40.0}},
         {"ResourcePlugin",
          true,
          flop::craft::plugin::ResourceConfig{{{"NTO", 10.0}}, {{"NTO", 10.0}}, {}}},
         {"EnginePlugin",
          true,
          flop::craft::plugin::EngineConfig{.isp_sec = 100.0, .thrust_newtons = 10.0, .propellant_ratio = {{"NTO", 1.0}}, .nozzle_angle_rad = std::numbers::pi},
          "main-engine"}}}},
  };
  config.plugins_resolved = true;
  return config;
}

// open a session on a craft, requiring success
ControlSession &open(Universe &universe, CraftId craft) {
  const auto id = universe.open_control(craft);
  REQUIRE(id);
  return *universe.control(*id);
}

} // namespace

TEST_CASE("Pilot can switch away from and back to craft with autosteer enabled") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("First");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto first = universe.add_craft(config, pod_types());
  config.name = "Second";
  config.orbit->state.position.x += 40000;
  const auto second = universe.add_craft(config, pod_types());
  flop::input::PilotController pilot;
  REQUIRE(pilot.assign(universe, first));
  universe.control(pilot.session())->submit(ToggleAutoSteer{});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(pilot.assign(universe, second));
  universe.control(pilot.session())->submit(ToggleAutoSteer{});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(pilot.assign(universe, first));
  CHECK(universe.craft(first).find_auto_steer_command()->auto_steer_enabled());
  CHECK(universe.craft(second).find_auto_steer_command()->auto_steer_enabled());
  REQUIRE(pilot.assign(universe, second));
}

TEST_CASE("A queued command keeps its craft after the pilot reassigns") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  flop::input::PilotController pilot;
  REQUIRE(pilot.assign(universe, first));
  // Queue a throttle for the current pilot, then switch the pilot to another craft.
  universe.control(pilot.session())->submit(flop::world::SetThrottle{0.6});
  REQUIRE(pilot.assign(universe, second));
  const auto results = universe.step(flop::world::StepRequest::service).commands;

  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::applied);
  // the command still reached the craft its session controlled, not the new pilot's craft
  CHECK(universe.craft(first).control().throttle() == 0.6);
  CHECK(universe.craft(second).control().throttle() == 0.0);
}

TEST_CASE("Closing a session shuts the craft's controls down, including guidance") {
  using flop::craft::AutoSteerMode;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const CraftId only = universe.add_craft(std::move(config), pod_types());

  auto &session = open(universe, only);
  const auto id = session.id();
  // Drive the craft: throttle, held steering, autosteer in maneuver mode with guidance.
  session.submit(flop::world::SetThrottle{0.5});
  session.submit(flop::world::ToggleAutoSteer{});
  session.submit(flop::world::SelectAutoSteerHold{AutoSteerMode::maneuver, 0.3});
  session.submit(flop::world::SetManeuverGuidance{flop::Vec2d{1, 0}});
  session.hold({std::nullopt, 0, 0.8});
  (void)universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(universe.step().advanced);
  auto *command = universe.craft(only).find_auto_steer_command();
  REQUIRE(command);
  REQUIRE(command->auto_steer_enabled());
  REQUIRE(universe.craft(only).control().throttle() == 0.5);

  const PluginId wheel_id("ReactionWheelPlugin");
  const auto *wheel = universe.craft(only).part("pod").find_plugin(wheel_id);
  REQUIRE(wheel);
  REQUIRE(wheel->enabled());
  // The wheel state survives shutdown, making queued delivery observable.
  session.submit(flop::world::SetPluginEnabled{{PartId("pod"), wheel_id}, true});
  session.submit(flop::world::SetPluginEnabled{{PartId("pod"), wheel_id}, false});
  session.submit(flop::world::SetThrottle{1.0});
  universe.close_control(id);
  CHECK_FALSE(wheel->enabled());

  // Throttle and steering drop to zero, autosteer is off, and a fresh session on the same
  // craft starts with no guidance (autosteer off).
  CHECK(universe.craft(only).control().throttle() == 0.0);
  CHECK(universe.craft(only).control().manual_steering() == 0.0);
  CHECK_FALSE(command->auto_steer_enabled());
  auto &next = open(universe, only);
  CHECK(next.id() != id);
  const auto retained = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(retained.size() == 3);
  for (const auto &result : retained) {
    CHECK(result.session == id);
    CHECK(result.status == Status::applied);
  }
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());
  CHECK(universe.craft(only).control().throttle() == 0.0);
  const auto *reopened = universe.craft(only).find_auto_steer_command();
  REQUIRE(reopened);
  CHECK_FALSE(reopened->auto_steer_enabled());
}

TEST_CASE("SetThrottle clamps values outside [0, 1]") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());
  auto &session = open(universe, only);

  session.submit(flop::world::SetThrottle{1.5});
  (void)universe.step(flop::world::StepRequest::service).commands;
  CHECK(universe.craft(only).control().throttle() == 1.0);

  session.submit(flop::world::SetThrottle{-0.5});
  const auto results = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::applied);
  CHECK(universe.craft(only).control().throttle() == 0.0);
}

TEST_CASE("SetThrottle affects only the session's craft and keeps each craft's level") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());
  auto &first_session = open(universe, first);
  auto &second_session = open(universe, second);

  first_session.submit(flop::world::SetThrottle{0.25});
  second_session.submit(flop::world::SetThrottle{0.75});
  CHECK(universe.craft(first).control().throttle() == 0);
  CHECK(universe.craft(second).control().throttle() == 0);
  const auto first_pass = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(first_pass.size() == 2);
  CHECK(first_pass[0].status == Status::applied);
  CHECK(first_pass[0].session == first_session.id());
  CHECK(first_pass[1].status == Status::applied);
  CHECK(first_pass[1].session == second_session.id());
  CHECK(universe.step(flop::world::StepRequest::service).commands.empty());

  // each craft holds the level it was last given
  CHECK(universe.craft(first).control().throttle() == 0.25);
  CHECK(universe.craft(second).control().throttle() == 0.75);

  first_session.submit(flop::world::SetThrottle{0.5});
  const auto results = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::applied);
  CHECK(universe.craft(first).control().throttle() == 0.5);
  CHECK(universe.craft(second).control().throttle() == 0.75);
}

TEST_CASE("SetPluginEnabled toggles exactly the targeted instance") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());
  auto &session = open(universe, first);

  const PluginRef wheel{PartId("pod"), PluginId("ReactionWheelPlugin")};
  session.submit(flop::world::SetPluginEnabled{wheel, false});
  const auto results = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::applied);

  CHECK_FALSE(
      universe.craft(first).part("pod").find_plugin(PluginId("ReactionWheelPlugin"))->enabled()
  );
  // the same-named plugin on the other craft is unaffected
  CHECK(universe.craft(second).part("pod").find_plugin(PluginId("ReactionWheelPlugin"))->enabled());
  // the command plugin on the targeted craft is unaffected
  CHECK(universe.craft(first).part("pod").find_plugin(PluginId("CommandPlugin"))->enabled());
}

TEST_CASE("engine enable commands clear effects without a world tick") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Engine test");
  flop::craft::plugin::EngineConfig engine_config;
  engine_config.particle_emitters = {"ParticlePlugin"};
  engine_config.flicker_light_id = "LightPlugin";
  config.parts[0].plugins.push_back({"EnginePlugin", true, engine_config});
  config.parts[0].plugins.push_back(
      {"ParticlePlugin", true, flop::craft::plugin::ParticleConfig{}}
  );
  flop::craft::plugin::LightConfig light_config;
  light_config.strength = 0.0;
  config.parts[0].plugins.push_back({"LightPlugin", true, light_config});
  const auto id = universe.add_craft(config, pod_types());
  auto &part = static_cast<flop::world::CraftAccess &>(universe).mutable_craft(id)->part("pod");
  auto *emitter = part.get_plugin<flop::craft::plugin::ParticlePlugin>();
  auto *light = part.get_plugin<flop::craft::plugin::LightPlugin>();
  REQUIRE(emitter);
  REQUIRE(light);
  emitter->set_emission_strength(0.8);
  light->set_strength(0.8);
  auto &session = open(universe, id);
  const PluginRef target{PartId("pod"), PluginId("EnginePlugin")};
  session.submit(flop::world::SetPluginEnabled{target, false});
  session.submit(flop::world::SetPluginEnabled{target, true});
  const auto results = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  CHECK(emitter->emission_strength() == 0.0);
  CHECK(light->strength() == 0.0);
}

TEST_CASE("Stale plugin targets fail cleanly without mutating other craft") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  auto &session = open(universe, first);

  session.submit(
      flop::world::SetPluginEnabled{{PartId("absent"), PluginId("ReactionWheelPlugin")}, false}
  );
  session.submit(flop::world::SetPluginEnabled{{PartId("pod"), PluginId("AbsentPlugin")}, false});
  const auto results = universe.step(flop::world::StepRequest::service).commands;

  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::missing_target);
  CHECK(results[1].status == Status::missing_target);
  // nothing was toggled
  CHECK(universe.craft(first).part("pod").find_plugin(PluginId("ReactionWheelPlugin"))->enabled());
}

TEST_CASE("Only one session may control a craft and a stale id resolves to nothing") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());

  const auto first = universe.open_control(only);
  REQUIRE(first);
  CHECK(universe.session_for_craft(only) == *first);
  CHECK_FALSE(universe.open_control(only));

  universe.close_control(*first);
  CHECK(universe.control(*first) == nullptr);
  CHECK(std::as_const(universe).control(*first) == nullptr);
  CHECK(universe.session_for_craft(only) == ControlSessionId::invalid);

  const auto reopened = universe.open_control(only);
  REQUIRE(reopened);
  CHECK(*reopened > *first);
  CHECK(universe.session_for_craft(only) == *reopened);
  CHECK(universe.control(*first) == nullptr);
}

TEST_CASE("A craft without a command plugin takes a session but refuses pilot commands") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  CraftConfig config{
      "Inert",
      CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {0.0, 0.0},
      {{"Pod", "pod", "Pod", {0, 0}, 0, {}, {}}}
  };
  config.plugins_resolved = true;
  const auto id = universe.add_craft(std::move(config), pod_types());
  // A control session only requests full-detail attention; it does not require a command plugin.
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  // Give the craft a standing throttle directly, as a separated fragment would retain.
  static_cast<CraftAccess &>(universe).mutable_craft(id)->control().set_throttle(0.4);
  // A pilot throttle command is refused and leaves the retained throttle undisturbed.
  session.submit(SetThrottle{1.0});
  const auto result = universe.step(StepRequest::service);
  REQUIRE(result.commands.size() == 1);
  CHECK(result.commands.front().status == Status::unsupported);
  CHECK(universe.craft(id).control().throttle() == 0.4);
}

TEST_CASE("Reassigning a pilot neutralizes the previous craft held input") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  flop::input::PilotController pilot;
  REQUIRE(pilot.assign(universe, first));
  pilot.apply(flop::input::SetThrottle{1.0});
  pilot.apply(flop::input::SetSteering{0.5});
  universe.control(pilot.session())->hold(pilot.sample());
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(first).control().steering() == 0.5);

  REQUIRE(pilot.assign(universe, second));
  // The detached craft keeps its throttle but releases steering; the new craft is untouched.
  CHECK(universe.craft(first).control().steering() == 0);
  CHECK(universe.craft(first).control().throttle() == 1.0);
  universe.control(pilot.session())->hold(pilot.sample());
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(second).control().steering() == 0);
}

TEST_CASE("The high-warp pilot lock clears inputs and rejects craft commands") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("Pilot"), pod_types());
  const auto &craft = universe.craft(id);
  auto &session = open(universe, id);
  const PluginRef wheel{PartId("pod"), PluginId("ReactionWheelPlugin")};

  session.hold({std::nullopt, 0.0, 0.5});
  REQUIRE(universe.step().advanced);
  REQUIRE(craft.control().steering() == 0.5);

  // remove the steering demand before requesting rails.
  session.hold({});
  universe.submit(flop::world::StepWarp{5});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE(universe.warp().rails_only);
  CHECK(craft.control().steering() == 0.0);
  session.submit(flop::world::SetThrottle{1.0});
  session.submit(flop::world::SetPluginEnabled{wheel, false});
  const auto rejected = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(rejected.size() == 2);
  CHECK(rejected[0].status == Status::unsupported);
  CHECK(rejected[1].status == Status::unsupported);
  CHECK(craft.part("pod").find_plugin(wheel.plugin)->enabled());

  session.hold({0.6, 0.0, -0.5});
  REQUIRE(universe.step().advanced);
  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.control().steering() == 0.0);

  universe.submit(flop::world::CancelWarp{});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.control().steering() == 0.0);
  session.hold({0.6, 0.0, -0.5});
  REQUIRE(universe.step().advanced);
  CHECK(craft.control().throttle() == 0.6);
  CHECK(craft.control().steering() == -0.5);
}

TEST_CASE("Reassigning the same craft preserves steering") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("Pilot"), pod_types());
  flop::input::PilotController pilot;
  REQUIRE(pilot.assign(universe, id));
  pilot.apply(flop::input::SetThrottle{0.4});
  pilot.apply(flop::input::SetSteering{0.5});
  universe.control(pilot.session())->hold(pilot.sample());
  REQUIRE(universe.step().advanced);
  // Reassigning to the same craft is a no-op and keeps the session and its input.
  REQUIRE(pilot.assign(universe, id));
  universe.control(pilot.session())->hold(pilot.sample());
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().steering() == 0.5);
  CHECK(universe.craft(id).control().throttle() == 0.4);
}

TEST_CASE("A locked pilot cannot apply autosteer torque through the world tick") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.orbit->state.position = {3.4e6, 0.0};
  config.parts.front().plugins.front().values = CommandConfig{true, 1.0, 0.0, 0.0};
  auto ballast = config.parts.front();
  ballast.id = "ballast";
  ballast.position_meters = {1.0, 0.0};
  ballast.plugins.clear();
  config.parts.push_back(std::move(ballast));

  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &craft = *static_cast<flop::world::CraftAccess &>(universe).mutable_craft(id);
  auto *command = craft.part("pod").get_plugin<CommandPlugin>();
  REQUIRE(command);
  auto &session = open(universe, id);
  universe.submit(flop::world::StepWarp{5});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE(universe.warp().rails_only);
  craft.control().set_throttle(0.5);
  session.submit(flop::world::ToggleAutoSteer{});
  session.submit(flop::world::AimAutoSteer{0.5});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  CHECK(command->auto_steer_enabled());
  CHECK(craft.control().throttle() == 0.5);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == 0.0);

  craft.control().set_throttle(0);
  universe.submit(flop::world::CancelWarp{});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() > 0.0);
  const double momentum_after_steering = craft.newtonian().angular_momentum_kg_m2_per_s();
  CHECK(momentum_after_steering > 0.0);

  command->set_auto_steer_enabled(false, craft.newtonian().angle_rad());
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum_after_steering);
}

TEST_CASE("Autosteer configuration remains available with the pilot locked") {
  using flop::craft::AutoSteerMode;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, id);
  universe.submit(flop::world::StepWarp{5});
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE(universe.warp().rails_only);
  session.submit(flop::world::ToggleAutoSteer{});
  session.submit(flop::world::SelectAutoSteerHold{AutoSteerMode::prograde, -0.4});
  session.submit(flop::world::SetThrottle{1.0});
  const auto results = universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(results.size() == 3);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  // Actuation stays locked while configuration applies.
  CHECK(results[2].status == Status::unsupported);

  const auto *command = universe.craft(id).find_auto_steer_command();
  REQUIRE(command);
  CHECK(command->auto_steer_enabled());
  CHECK(command->auto_steer_mode() == AutoSteerMode::prograde);

  universe.submit(flop::world::StepWarp{-1});
  (void)universe.step(flop::world::StepRequest::service);
  CHECK(command->auto_steer_enabled());
  session.submit(flop::world::SelectAutoSteerHold{AutoSteerMode::prograde, -0.4});
  (void)universe.step(flop::world::StepRequest::service).commands;
  CHECK(command->auto_steer_mode() == AutoSteerMode::manual);

  session.submit(flop::world::SelectAutoSteerHold{AutoSteerMode::radial_in, 1.5});
  session.submit(flop::world::AimAutoSteer{0.75});
  (void)universe.step(flop::world::StepRequest::service).commands;
  CHECK(command->auto_steer_target_rad() == 0.75);
  CHECK(command->auto_steer_mode() == AutoSteerMode::manual);

  session.submit(flop::world::ToggleAutoSteer{});
  (void)universe.step(flop::world::StepRequest::service).commands;
  CHECK_FALSE(command->auto_steer_enabled());
  CHECK(universe.craft(id).control().throttle() == 0.0);
}


TEST_CASE("Inert detached sessions expire after ordered command delivery") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("First"), pod_types());
  const auto other = universe.add_craft(pod_craft("Second"), pod_types());
  flop::input::PilotController pilot;
  REQUIRE(pilot.assign(universe, id));
  const auto old_id = pilot.session();
  auto *old = universe.control(old_id);
  old->submit(SetThrottle{0.6});
  old->submit(SetThrottle{0.0});
  REQUIRE(pilot.assign(universe, other));
  REQUIRE(universe.control(old_id));
  CHECK(universe.step(StepRequest::paused).commands.empty());
  REQUIRE(universe.control(old_id));

  const auto result = universe.step(StepRequest::service);
  REQUIRE(result.commands.size() == 2);
  for (const auto &command : result.commands) {
    CHECK(command.session == old_id);
    CHECK(command.status == Status::applied);
  }
  CHECK(std::get<SetThrottle>(std::get<CraftCommand>(result.commands[0].command)).throttle == 0.6);
  CHECK_FALSE(universe.control(old_id));
  CHECK(universe.control(pilot.session()));
  CHECK(universe.session_for_craft(id) == ControlSessionId::invalid);

  universe.submit(old_id, SetThrottle{1});
  REQUIRE(pilot.assign(universe, id));
  const auto fresh = pilot.session();
  REQUIRE(fresh != old_id);
  universe.submit(fresh, SetThrottle{0.25});
  const auto reopened = universe.step(StepRequest::service);
  REQUIRE(reopened.commands.size() == 2);
  CHECK(reopened.commands[0].session == old_id);
  CHECK(reopened.commands[0].status == Status::missing_target);
  CHECK(reopened.commands[1].session == fresh);
  CHECK(reopened.commands[1].status == Status::applied);
  CHECK(universe.craft(id).control().throttle() == 0.25);
  CHECK(universe.craft(id).control().steering() == 0.0);
  CHECK_FALSE(universe.control(fresh)->held().throttle_set);
}


TEST_CASE("An inert detached session expires before requesting a physics solver") {
  using namespace flop::world;
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(pod_craft("No colliders"), pod_types());
  auto &session = open(universe, id);
  const auto session_id = session.id();
  session.set_attached(false);
  const auto result = universe.step();
  REQUIRE(result.advanced);
  CHECK_FALSE(result.blocked);
  CHECK(result.facts.empty());
  CHECK_FALSE(universe.control(session_id));
}

TEST_CASE("Detached held input and queued part loads defer expiry") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("Delayed"), pod_types());
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
  auto &session = open(universe, id);
  const auto session_id = session.id();
  session.set_attached(false);
  SECTION("held input is retained even while rails-locked") {
    session.hold({0.0, 0.0, 0.0});
    universe.submit(StepWarp{5});
    CHECK_FALSE(universe.step(StepRequest::service).advanced);
    REQUIRE(universe.warp().rails_only);
    REQUIRE(universe.control(session_id));
    CHECK(session.held().throttle_set == 0.0);
    session.set_attached(false);
    CHECK_FALSE(universe.step(StepRequest::service).advanced);
  }
  SECTION("part loads survive a command-only boundary") {
    craft.newtonian().apply_force_at_part(0, {}, {0, 1});
    CHECK_FALSE(universe.step(StepRequest::service).advanced);
    REQUIRE(universe.control(session_id));
    REQUIRE_FALSE(craft.newtonian().pending_part_loads().empty());
    REQUIRE(universe.step().advanced);
    CHECK(craft.newtonian().pending_part_loads().empty());
  }
  CHECK_FALSE(universe.control(session_id));
}

TEST_CASE("Detach releases manual input and keeps maneuver guidance and autosteer armed") {
  using namespace flop::world;
  using flop::craft::AutoSteerMode;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Guided");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, id);
  const auto session_id = session.id();
  const auto *pod = universe.craft(id).find_auto_steer_command();
  REQUIRE(pod);
  session.submit(ToggleAutoSteer{});
  session.submit(SelectAutoSteerHold{AutoSteerMode::maneuver, 0});
  session.submit(SetManeuverGuidance{flop::Vec2d{1, 0}});
  session.hold({std::nullopt, 0.0, 0.5});
  REQUIRE(universe.step().advanced);
  CHECK(universe.craft(id).control().manual_steering() == 0.5);
  session.hold({0.8, 0.2, 0.5});
  session.set_attached(false);
  CHECK_FALSE(session.held().throttle_set);
  CHECK(session.held().throttle_delta == 0.0);
  CHECK(session.held().steering == 0.0);
  CHECK(universe.craft(id).control().manual_steering() == 0.0);
  REQUIRE(pod->auto_steer_enabled());
  CHECK(pod->auto_steer_target_rad() == Catch::Approx(3 * std::numbers::pi / 2));

  session.submit(EndManeuverGuidance{});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.control(session_id));
  CHECK(pod->auto_steer_enabled());
  CHECK(pod->auto_steer_mode() == AutoSteerMode::maneuver);
  CHECK(pod->auto_steer_target_rad() == Catch::Approx(3 * std::numbers::pi / 2));

  session.submit(ToggleAutoSteer{});
  (void)universe.step(StepRequest::service);
  CHECK_FALSE(universe.control(session_id));
  const auto &fresh = open(universe, id);
  CHECK(fresh.id() != session_id);
  CHECK_FALSE(pod->auto_steer_enabled());
  CHECK(pod->auto_steer_mode() == AutoSteerMode::manual);
  CHECK(pod->auto_steer_target_rad() == 0.0);
  CHECK(universe.craft(id).control().throttle() == 0.0);
}

TEST_CASE("An uncommitted orbit does not allow detached session expiry") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("Blocked"), pod_types());
  auto &session = open(universe, id);
  const auto session_id = session.id();
  session.set_attached(false);
  const auto seed = universe.craft(id).orbit_state();
  UniverseTickAccess::install_seed(universe, id, {seed.epoch, {}, seed.origin_id});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.control(session_id));
  REQUIRE(UniverseTickAccess::tick(universe, 1.0).blocked);
  REQUIRE(universe.control(session_id));

  UniverseTickAccess::install_seed(universe, id, seed);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK_FALSE(universe.control(session_id));
}

TEST_CASE("Propellant exhaustion cuts throttle at the committed boundary") {
  using namespace flop::world;
  using flop::craft::plugin::ResourcePlugin;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(pod_craft("Fuel limited"), pod_types());
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
  auto *fuel = craft.part("pod").get_plugin<ResourcePlugin>()->find_slot("NTO");
  const auto *engine = craft.part("pod").get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(fuel);
  REQUIRE(engine);
  REQUIRE(engine->enabled());
  fuel->amount_units = 0.001;
  ControlSessionId attached{};
  ControlSessionId detached{};
  SECTION("with an attached session") {
    attached = open(universe, id).id();
  }
  SECTION("with a detached session") {
    auto &session = open(universe, id);
    detached = session.id();
    session.set_attached(false);
  }
  SECTION("without a session") {}
  craft.control().set_throttle(1.0);

  const auto result = UniverseTickAccess::tick(universe, 1.0);
  REQUIRE_FALSE(result.blocked);
  CHECK(fuel->amount_units == 0.0);
  CHECK_FALSE(engine->enabled());
  CHECK(craft.control().throttle() == 0.0);
  REQUIRE(result.facts.size() == 1);
  const auto *ceased = std::get_if<ActuationCeased>(&result.facts.front());
  REQUIRE(ceased);
  CHECK(ceased->craft_id == id);
  CHECK(ceased->ut_sec == universe.ut_sec());
  CHECK(ceased->throttle);
  if (attached != ControlSessionId::invalid) CHECK(universe.control(attached));
  if (detached != ControlSessionId::invalid) CHECK_FALSE(universe.control(detached));

  fuel->amount_units = 1.0;
  craft.control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK_FALSE(engine->enabled());
  CHECK(craft.control().throttle() == 0.0);
  CHECK(fuel->amount_units == 1.0);
}


TEST_CASE("An engine with fuel preserves the detached burn when another runs dry") {
  using namespace flop::world;
  auto types = resource_types();
  types.front().flow = ResourceFlow::none;
  Universe universe({.bodies = {root_body()}, .resources = std::move(types)});
  auto config = pod_craft("Two tanks");
  auto backup = config.parts.front();
  backup.id = "backup";
  backup.position_meters = {0, -3};
  backup.plugins.erase(backup.plugins.begin(), backup.plugins.begin() + 2);
  backup.plugins.back().id = "backup-engine";
  config.parts.push_back(std::move(backup));
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
  auto *limited =
      craft.part("pod").get_plugin<flop::craft::plugin::ResourcePlugin>()->find_slot("NTO");
  auto *reserve =
      craft.part("backup").get_plugin<flop::craft::plugin::ResourcePlugin>()->find_slot("NTO");
  const auto *first_engine = craft.part("pod").get_plugin<flop::craft::plugin::EnginePlugin>();
  const auto *backup_engine = craft.part("backup").get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(limited);
  REQUIRE(reserve);
  REQUIRE(first_engine);
  REQUIRE(backup_engine);
  REQUIRE(first_engine->enabled());
  REQUIRE(backup_engine->enabled());
  limited->amount_units = 0.001;

  auto &session = open(universe, id);
  const auto session_id = session.id();
  session.submit(SetThrottle{1.0});
  session.set_attached(false);
  const auto burn = UniverseTickAccess::tick(universe, 1.0);
  REQUIRE_FALSE(burn.blocked);
  CHECK(burn.facts.empty());
  CHECK(limited->amount_units == 0.0);
  CHECK_FALSE(first_engine->enabled());
  CHECK(backup_engine->enabled());
  CHECK(reserve->amount_units < 10.0);
  CHECK(craft.control().throttle() == 1.0);
  REQUIRE(universe.control(session_id));

  reserve->amount_units = 0.0;
  const auto dry = universe.step(StepRequest::service);
  REQUIRE(dry.facts.size() == 1);
  REQUIRE(std::get<ActuationCeased>(dry.facts.front()).throttle);
  CHECK_FALSE(backup_engine->enabled());
  CHECK(craft.control().throttle() == 0.0);
  CHECK_FALSE(universe.control(session_id));
}

TEST_CASE("Steering cessation disables autosteer only after the last actuator is lost") {
  using namespace flop::world;
  using flop::craft::AutoSteerMode;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Two wheels");
  config.parts.front().plugins.front().values = CommandConfig{true};
  config.parts.front().plugins.push_back(
      {"ReactionWheelPlugin", true, ReactionWheelConfig{20.0}, "backup"}
  );
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, id);
  const auto *pod = universe.craft(id).find_auto_steer_command();
  REQUIRE(pod);
  session.submit(ToggleAutoSteer{});
  session.submit(SelectAutoSteerHold{AutoSteerMode::maneuver, 0.0});
  session.submit(SetManeuverGuidance{flop::Vec2d{1, 0}});
  session.submit(SetPluginEnabled{{PartId("pod"), PluginId("ReactionWheelPlugin")}, false});
  CHECK(universe.step(StepRequest::service).facts.empty());
  REQUIRE(pod->auto_steer_enabled());

  const auto detached = session.id();
  session.set_attached(false);
  session.submit(SetPluginEnabled{{PartId("pod"), PluginId("backup")}, false});
  const auto lost = universe.step(StepRequest::service);
  REQUIRE(lost.facts.size() == 1);
  const auto *ceased = std::get_if<ActuationCeased>(&lost.facts.front());
  REQUIRE(ceased);
  CHECK(ceased->craft_id == id);
  CHECK(ceased->autosteer);
  CHECK_FALSE(pod->auto_steer_enabled());

  CHECK_FALSE(universe.control(detached));
  auto &fresh = open(universe, id);
  fresh.submit(SetPluginEnabled{{PartId("pod"), PluginId("backup")}, true});
  fresh.submit(SetManeuverGuidance{flop::Vec2d{0, 1}});
  CHECK(universe.step(StepRequest::service).facts.empty());
  CHECK_FALSE(pod->auto_steer_enabled());
}

TEST_CASE("Closing a session publishes its ordered prefix on the next step") {
  using namespace flop::world;
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto a = universe.add_craft(pod_craft("A"), pod_types());
  const auto b = universe.add_craft(pod_craft("B"), pod_types());
  auto &first = open(universe, a);
  auto &second = open(universe, b);
  const auto closed = first.id();
  first.submit(SetPluginEnabled{{PartId("pod"), PluginId("ReactionWheelPlugin")}, false});
  universe.submit(StepWarp{2});
  second.submit(SetThrottle{0.4});
  universe.close_control(closed);
  universe.close_control(closed);
  CHECK(universe.control(closed) == nullptr);
  CHECK(universe.warp().warp == 1);
  CHECK(universe.craft(b).control().throttle() == 0.4);
  CHECK(universe.open_control(a).value() != closed);
  universe.submit(CancelWarp{});

  const auto result = universe.step(StepRequest::service);
  REQUIRE(result.commands.size() == 4);
  CHECK(result.commands[0].session == closed);
  CHECK(result.commands[0].status == Status::applied);
  REQUIRE(result.commands[1].warp);
  CHECK(result.commands[1].warp->effective == 5);
  CHECK(result.commands[2].session == second.id());
  CHECK(result.commands[2].status == Status::applied);
  REQUIRE(result.commands[3].warp);
  CHECK(result.commands[3].warp->effective == 1);
  CHECK(universe.warp().warp == 1);
  CHECK(universe.ut_sec() == 0);
  CHECK(universe.step(StepRequest::service).commands.empty());
}


TEST_CASE("Committing an autosteer aim enables and selects the manual bearing") {
  using namespace flop;
  for (const bool initially_enabled : {false, true}) {
    world::Universe universe({.bodies = {root_body()}, .resources = resource_types()});
    auto config = pod_craft("Only");
    config.parts.front().plugins.front().values = CommandConfig{true};
    const auto id = universe.add_craft(std::move(config), pod_types());
    auto &session = open(universe, id);
    auto &craft = *static_cast<world::CraftAccess &>(universe).mutable_craft(id);
    auto *command = craft.find_auto_steer_command();
    REQUIRE(command);
    command->set_auto_steer_enabled(initially_enabled, 0.0);
    command->set_auto_steer_mode(craft::AutoSteerMode::prograde);
    command->set_auto_steer_target(1.25);
    view::InputRouteContext context{.logical = {100, 100}, .drawable = {100, 100}, .pilot = id};
    context.pilot_pixels = Vec2d{50, 50};
    view::InputRouter router;
    const Vec2d pointer{50 - 30 * std::sin(0.5), 50 - 30 * std::cos(0.5)};
    const std::vector<platform::InputEvent> down{
        platform::PointerMotion{pointer, {}}, platform::KeyInput{platform::InputKey::e, true}
    };
    CHECK(router.route(down, context).commands.empty());
    context.real_elapsed = input::gesture_hold_threshold_sec;
    const auto held = router.route({}, context);
    REQUIRE(held.commands.size() == 1);
    session.submit(std::get<world::CraftCommand>(held.commands[0]));
    const auto begin_results = universe.step(world::StepRequest::service).commands;
    REQUIRE(begin_results.size() == 1);
    REQUIRE(begin_results[0].status == Status::applied);
    CHECK(command->auto_steer_enabled());
    CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
    CHECK(command->auto_steer_target_rad() == Catch::Approx(0.5));
    context.real_elapsed = 0;
    const Vec2d moved_pointer{50 - 30 * std::sin(1.0), 50 - 30 * std::cos(1.0)};
    const std::vector<platform::InputEvent> move{platform::PointerMotion{moved_pointer, {}}};
    const auto moved = router.route(move, context);
    REQUIRE(moved.commands.size() == 1);
    session.submit(std::get<world::CraftCommand>(moved.commands[0]));
    const auto move_results = universe.step(world::StepRequest::service).commands;
    REQUIRE(move_results.size() == 1);
    REQUIRE(move_results[0].status == Status::applied);
    CHECK(command->auto_steer_target_rad() == Catch::Approx(1.0));
    const std::vector<platform::InputEvent> up{platform::KeyInput{platform::InputKey::e, false}};
    const auto routed = router.route(up, context);
    REQUIRE(routed.commands.size() == 1);
    session.submit(std::get<world::CraftCommand>(routed.commands[0]));
    const auto results = universe.step(world::StepRequest::service).commands;
    REQUIRE(results.size() == 1);
    CHECK(results[0].status == Status::applied);
    CHECK(command->auto_steer_enabled());
    CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
    CHECK(command->auto_steer_target_rad() == Catch::Approx(1.0));
  }
}

TEST_CASE("Cancelled autosteer aim leaves craft configuration unchanged") {
  using namespace flop;
  using namespace platform;
  for (const bool initially_enabled : {false, true}) {
    world::Universe universe({.bodies = {root_body()}, .resources = resource_types()});
    auto config = pod_craft("Only");
    config.parts.front().plugins.front().values = CommandConfig{true};
    const auto id = universe.add_craft(std::move(config), pod_types());
    auto &session = open(universe, id);
    auto &craft = *static_cast<world::CraftAccess &>(universe).mutable_craft(id);
    auto *command = craft.find_auto_steer_command();
    REQUIRE(command);
    command->set_auto_steer_enabled(initially_enabled, 0.0);
    command->set_auto_steer_mode(craft::AutoSteerMode::prograde);
    command->set_auto_steer_target(1.25);
    view::InputRouteContext context{.logical = {100, 100}, .drawable = {100, 100}, .pilot = id};
    context.pilot_pixels = Vec2d{50, 50};
    view::InputRouter router;
    const std::vector<InputEvent> down{PointerMotion{{80, 30}, {}}, KeyInput{InputKey::e, true}};
    (void)router.route(down, context);
    context.real_elapsed = input::gesture_hold_threshold_sec;
    const auto held = router.route({}, context);
    REQUIRE(held.commands.size() == 1);
    session.submit(std::get<world::CraftCommand>(held.commands[0]));
    const auto begin_results = universe.step(world::StepRequest::service).commands;
    REQUIRE(begin_results.size() == 1);
    REQUIRE(begin_results[0].status == Status::applied);
    CHECK(command->auto_steer_enabled());
    CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
    context.real_elapsed = 0;
    const std::vector<InputEvent> cancel{
        KeyInput{InputKey::escape, true}, KeyInput{InputKey::e, false}
    };
    const auto result = router.route(cancel, context);
    for (const auto &action : result.commands)
      session.submit(std::get<world::CraftCommand>(action));
    const auto results = universe.step(world::StepRequest::service).commands;
    REQUIRE(results.size() == 1);
    CHECK(results[0].status == Status::applied);
    CHECK(command->auto_steer_enabled() == initially_enabled);
    CHECK(command->auto_steer_mode() == craft::AutoSteerMode::prograde);
    CHECK(command->auto_steer_target_rad() == Catch::Approx(1.25));
  }
}

TEST_CASE("Committing an autosteer aim while suspended changes configuration without torque") {
  using namespace flop;
  world::Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.orbit->state.position = {3.4e6, 0.0};
  config.parts.front().plugins.front().values = CommandConfig{true, 1.0, 0.0, 0.0};
  auto ballast = config.parts.front();
  ballast.id = "ballast";
  ballast.position_meters = {1.0, 0.0};
  ballast.plugins.clear();
  config.parts.push_back(std::move(ballast));
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &craft = *static_cast<world::CraftAccess &>(universe).mutable_craft(id);
  auto &session = open(universe, id);
  universe.submit(world::StepWarp{5});
  REQUIRE_FALSE(universe.step(world::StepRequest::service).blocked);
  REQUIRE(universe.warp().rails_only);
  REQUIRE_FALSE(universe.autosteer_actuation_permitted(id));
  view::InputRouteContext context{.logical = {100, 100}, .drawable = {100, 100}, .pilot = id};
  context.pilot_pixels = Vec2d{50, 50};
  view::InputRouter router;
  const Vec2d pointer{50 - 30 * std::sin(0.5), 50 - 30 * std::cos(0.5)};
  const std::vector<platform::InputEvent> down{
      platform::PointerMotion{pointer, {}}, platform::KeyInput{platform::InputKey::e, true}
  };
  CHECK(router.route(down, context).commands.empty());
  context.real_elapsed = input::gesture_hold_threshold_sec;
  const auto held = router.route({}, context);
  REQUIRE(held.commands.size() == 1);
  session.submit(std::get<world::CraftCommand>(held.commands[0]));
  const auto begin_results = universe.step(world::StepRequest::service).commands;
  REQUIRE(begin_results.size() == 1);
  REQUIRE(begin_results[0].status == Status::applied);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  context.real_elapsed = 0;
  const std::vector<platform::InputEvent> up{platform::KeyInput{platform::InputKey::e, false}};
  const auto routed = router.route(up, context);
  REQUIRE(routed.commands.size() == 1);
  session.submit(std::get<world::CraftCommand>(routed.commands[0]));
  const auto results = universe.step(world::StepRequest::service).commands;
  REQUIRE(results.size() == 1);
  REQUIRE(results[0].status == Status::applied);
  const auto *command = craft.find_auto_steer_command();
  REQUIRE(command);
  CHECK(command->auto_steer_enabled());
  CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
  CHECK(command->auto_steer_target_rad() == Catch::Approx(0.5));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == 0.0);
  universe.submit(world::CancelWarp{});
  REQUIRE_FALSE(universe.step(world::StepRequest::service).blocked);
  CHECK(universe.autosteer_actuation_permitted(id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1.0).blocked);
  CHECK(craft.control().steering() > 0.0);
}


TEST_CASE("A short autosteer gesture toggles without starting aim") {
  using namespace flop;
  world::Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, id);
  view::InputRouteContext context{.logical = {100, 100}, .drawable = {100, 100}, .pilot = id};
  view::InputRouter router;
  for (const bool enabled : {true, false}) {
    const std::vector<platform::InputEvent> down{platform::KeyInput{platform::InputKey::e, true}};
    const auto start = router.route(down, context);
    CHECK(start.commands.empty());
    REQUIRE(start.auto_steer_aim.size() == 1);
    CHECK(std::holds_alternative<view::ShowAutoSteerAim>(start.auto_steer_aim[0]));
    context.real_elapsed = input::gesture_hold_threshold_sec / 2;
    const std::vector<platform::InputEvent> up{platform::KeyInput{platform::InputKey::e, false}};
    const auto end = router.route(up, context);
    context.real_elapsed = 0;
    REQUIRE(end.commands.size() == 1);
    REQUIRE(end.auto_steer_aim.size() == 1);
    CHECK(std::holds_alternative<view::CancelAutoSteerAim>(end.auto_steer_aim[0]));
    session.submit(std::get<world::CraftCommand>(end.commands[0]));
    REQUIRE(universe.step(world::StepRequest::service).commands.size() == 1);
    CHECK(universe.craft(id).find_auto_steer_command()->auto_steer_enabled() == enabled);
  }
}


TEST_CASE("A quick autosteer gesture enables steering toward the pointer") {
  using namespace flop;
  using namespace platform;
  world::Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("Only");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, id);
  view::InputRouteContext context{.logical = {100, 100}, .drawable = {100, 100}, .pilot = id};
  context.pilot_pixels = Vec2d{50, 50};
  view::InputRouter router;
  const std::vector<InputEvent> events{
      PointerMotion{{50, 30}, {}},
      KeyInput{InputKey::e, true},
      PointerMotion{{30, 50}, {-20, 20}},
      KeyInput{InputKey::e, false}
  };
  const auto result = router.route(events, context);
  REQUIRE(result.commands.size() == 2);
  for (const auto &action : result.commands)
    session.submit(std::get<world::CraftCommand>(action));
  const auto results = universe.step(world::StepRequest::service).commands;
  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  const auto *command = universe.craft(id).find_auto_steer_command();
  REQUIRE(command);
  CHECK(command->auto_steer_enabled());
  CHECK(command->auto_steer_mode() == craft::AutoSteerMode::manual);
  CHECK(command->auto_steer_target_rad() == Catch::Approx(std::numbers::pi / 2));
}

TEST_CASE("a gimbal-only craft steers while burning and expires at zero throttle") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  auto config = pod_craft("GimbalOnly");
  auto &plugins = config.parts.front().plugins;
  plugins.front().values = CommandConfig{true};
  plugins.erase(plugins.begin() + 1); // no reaction wheel: gimbal is the only steering
  auto &engine = std::get<flop::craft::plugin::EngineConfig>(plugins.back().values);
  engine.thrust_newtons = 1000.0;
  engine.nozzle_position_meters = {0.0, -0.75};
  engine.gimbal = flop::craft::plugin::GimbalConfig{
      .max_angle_rad = 0.25,
      .max_rate_rad_per_s = 1.0,
      .max_rate_time_sec = 0.2,
      .nozzle_sprite_id = "nozzle",
      .pivot_meters = {0.0, 0.5625},
  };
  flop::craft::plugin::PartPluginConfig sprite{
      "SpritePlugin", true, flop::craft::plugin::SpriteConfig{}
  };
  sprite.id = "nozzle";
  plugins.push_back(sprite);
  const CraftId only = universe.add_craft(std::move(config), pod_types());
  auto &session = open(universe, only);

  // burning: autosteer survives reconcile on gimbal authority alone
  session.submit(flop::world::SetThrottle{0.5});
  session.submit(flop::world::ToggleAutoSteer{});
  (void)universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(universe.step().advanced);
  auto *command = universe.craft(only).find_auto_steer_command();
  REQUIRE(command);
  CHECK(command->auto_steer_enabled());
  CHECK(universe.craft(only).actuation_capability().can_actuate_steering);

  // zero throttle: steering capability expires and autosteer is cleared
  session.submit(flop::world::SetThrottle{0.0});
  (void)universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(universe.step().advanced);
  CHECK_FALSE(command->auto_steer_enabled());
  CHECK_FALSE(universe.craft(only).actuation_capability().can_actuate_steering);
}
