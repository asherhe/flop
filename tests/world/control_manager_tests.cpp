// ControlManager: typed commands resolve against live craft at
// execution, in submit order, affecting exactly the intended instance once. A
// stale target fails cleanly without touching another craft, and changing the
// active selection neutralizes the previous craft's held pilot input.

#include <numbers>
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
#include "flop/craft/resource_type_config.hpp"
#include "flop/world/control_manager.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/plugin_target.hpp"
#include "flop/world/universe.hpp"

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
using flop::world::ControlManager;
using flop::world::CraftId;
using flop::world::PilotSample;
using flop::world::PluginTarget;
using flop::world::Universe;
using Status = flop::world::ControlManager::Status;

flop::world::BodyConfig root_body() {
  return {"Hamswell", 3.0e6, 9.8, 86400, {}};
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
         {"ReactionWheelPlugin", true, ReactionWheelConfig{40.0}}}}},
  };
  config.plugins_resolved = true;
  return config;
}

} // namespace

TEST_CASE("Selecting a craft directs pilot throttle commands to it") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  CHECK(controls.active_craft_id() == CraftId::invalid);

  controls.submit(ControlManager::SelectCraft{first});
  controls.submit(ControlManager::SetThrottle{0.6});
  const auto results = controls.apply_commands();

  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  CHECK(controls.active_craft_id() == first);
  CHECK(universe.craft(first).control().throttle() == 0.6);
  // the non-selected craft is untouched
  CHECK(universe.craft(second).control().throttle() == 0.0);
}

TEST_CASE("A pilot throttle command with no active craft is unsupported") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());

  controls.submit(ControlManager::SetThrottle{0.5});
  const auto results = controls.apply_commands();
  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::unsupported);
  // the rejected command left the craft's throttle at its initial value
  CHECK(universe.craft(only).control().throttle() == 0.0);
}

TEST_CASE("SetThrottle replaces the active craft's persistent throttle") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());

  controls.submit(ControlManager::SelectCraft{only});
  controls.submit(ControlManager::SetThrottle{0.4});
  (void)controls.apply_commands();
  CHECK(universe.craft(only).control().throttle() == 0.4);

  // a second write sets the level rather than adding to the first
  controls.submit(ControlManager::SetThrottle{0.75});
  (void)controls.apply_commands();
  CHECK(universe.craft(only).control().throttle() == 0.75);
}

TEST_CASE("SetThrottle clamps values outside [0, 1]") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());

  controls.submit(ControlManager::SelectCraft{only});
  controls.submit(ControlManager::SetThrottle{1.5});
  (void)controls.apply_commands();
  CHECK(universe.craft(only).control().throttle() == 1.0);

  controls.submit(ControlManager::SetThrottle{-0.5});
  const auto results = controls.apply_commands();
  REQUIRE(results.size() == 1);
  CHECK(results[0].status == Status::applied);
  CHECK(universe.craft(only).control().throttle() == 0.0);
}

TEST_CASE("SetThrottle affects only the active craft and keeps each craft's level on reselection") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  controls.submit(ControlManager::SelectCraft{first});
  controls.submit(ControlManager::SetThrottle{0.25});
  controls.submit(ControlManager::SelectCraft{second});
  controls.submit(ControlManager::SetThrottle{0.75});
  (void)controls.apply_commands();

  // deselecting a craft does not reset its throttle; each craft holds the
  // level it was last given
  CHECK(universe.craft(first).control().throttle() == 0.25);
  CHECK(universe.craft(second).control().throttle() == 0.75);

  // reselecting first and writing again changes only first
  controls.submit(ControlManager::SelectCraft{first});
  controls.submit(ControlManager::SetThrottle{0.5});
  const auto results = controls.apply_commands();
  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  CHECK(universe.craft(first).control().throttle() == 0.5);
  CHECK(universe.craft(second).control().throttle() == 0.75);
}

TEST_CASE("SetPluginEnabled toggles exactly the targeted instance") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  const PluginTarget wheel{first, PartId("pod"), PluginId("ReactionWheelPlugin")};
  controls.submit(ControlManager::SetPluginEnabled{wheel, false});
  const auto results = controls.apply_commands();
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
  Universe universe({root_body()}, resource_types());
  auto config = pod_craft("Engine test");
  flop::craft::plugin::EngineConfig engine_config;
  engine_config.particle_emitters = {"ParticlePlugin"};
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
  const PluginTarget target{id, PartId("pod"), PluginId("EnginePlugin")};
  auto &controls = universe.controls();
  controls.submit(ControlManager::SetPluginEnabled{target, false});
  controls.submit(ControlManager::SetPluginEnabled{target, true});
  const auto results = controls.apply_commands();
  REQUIRE(results.size() == 2);
  CHECK(results[0].status == Status::applied);
  CHECK(results[1].status == Status::applied);
  CHECK(emitter->emission_strength() == 0.0);
  CHECK(light->strength() == 0.0);
}

TEST_CASE("Stale targets fail cleanly without mutating other craft") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());

  const auto missing_craft = static_cast<CraftId>(static_cast<std::uint64_t>(first) + 500);
  controls.submit(
      ControlManager::SetPluginEnabled{
          {missing_craft, PartId("pod"), PluginId("ReactionWheelPlugin")}, false
      }
  );
  controls.submit(
      ControlManager::SetPluginEnabled{
          {first, PartId("absent"), PluginId("ReactionWheelPlugin")}, false
      }
  );
  controls.submit(
      ControlManager::SetPluginEnabled{{first, PartId("pod"), PluginId("AbsentPlugin")}, false}
  );
  controls.submit(ControlManager::SelectCraft{missing_craft});
  const auto results = controls.apply_commands();

  REQUIRE(results.size() == 4);
  CHECK(results[0].status == Status::missing_target);
  CHECK(results[1].status == Status::missing_target);
  CHECK(results[2].status == Status::missing_target);
  CHECK(results[3].status == Status::missing_target);
  // nothing was toggled and no craft became active
  CHECK(universe.craft(first).part("pod").find_plugin(PluginId("ReactionWheelPlugin"))->enabled());
  CHECK(controls.active_craft_id() == CraftId::invalid);
}

TEST_CASE("Changing the active craft neutralizes the previous craft held input") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(pod_craft("First"), pod_types());
  const CraftId second = universe.add_craft(pod_craft("Second"), pod_types());

  controls.submit(ControlManager::SelectCraft{first});
  (void)controls.apply_commands();

  // hold steering on the first craft through a step, as the pilot would
  controls.set_pilot_sample(PilotSample{0.0, 0.5});
  controls.apply_pilot_sample();
  universe.tick(0.02);
  REQUIRE(universe.craft(first).control().steering() == 0.5);

  controls.submit(ControlManager::SelectCraft{second});
  (void)controls.apply_commands();

  // leaving the first craft cleared its steering so it coasts
  CHECK(universe.craft(first).control().steering() == 0.0);
  CHECK(controls.active_craft_id() == second);
}

TEST_CASE("The high-warp pilot lock clears inputs and rejects craft commands") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const auto id = universe.add_craft(pod_craft("Pilot"), pod_types());
  const auto &craft = universe.craft(id);
  const PluginTarget wheel{id, PartId("pod"), PluginId("ReactionWheelPlugin")};

  controls.submit(ControlManager::SelectCraft{id});
  (void)controls.apply_commands();
  controls.set_pilot_sample({0.0, 0.5});
  controls.apply_pilot_sample();
  REQUIRE(craft.control().steering() == 0.5);

  controls.set_pilot_locked(true);
  CHECK(craft.control().steering() == 0.0);
  controls.submit(ControlManager::SetThrottle{1.0});
  controls.submit(ControlManager::SetPluginEnabled{wheel, false});
  const auto rejected = controls.apply_commands();
  REQUIRE(rejected.size() == 2);
  CHECK(rejected[0].status == Status::unsupported);
  CHECK(rejected[1].status == Status::unsupported);
  CHECK(craft.part("pod").find_plugin(wheel.plugin)->enabled());

  controls.set_pilot_sample({0.6, -0.5});
  controls.apply_pilot_sample();
  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.control().steering() == 0.0);

  controls.set_pilot_locked(false);
  controls.apply_pilot_sample();
  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.control().steering() == 0.0);
  controls.set_pilot_sample({0.6, -0.5});
  controls.apply_pilot_sample();
  CHECK(craft.control().throttle() == 0.6);
  CHECK(craft.control().steering() == -0.5);
}

TEST_CASE("apply_commands leaves the queue empty and preserves submit order") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId only = universe.add_craft(pod_craft("Only"), pod_types());

  controls.submit(ControlManager::SelectCraft{only});
  CHECK(controls.has_pending());
  const auto first_pass = controls.apply_commands();
  CHECK_FALSE(controls.has_pending());
  REQUIRE(first_pass.size() == 1);

  // a second drain with nothing queued returns no results
  CHECK(controls.apply_commands().empty());
}

TEST_CASE("Reselecting the active craft preserves steering") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const auto id = universe.add_craft(pod_craft("Pilot"), pod_types());
  controls.submit(ControlManager::SelectCraft{id});
  (void)controls.apply_commands();
  controls.set_pilot_sample(PilotSample{0.4, 0.5});
  controls.apply_pilot_sample();
  controls.submit(ControlManager::SelectCraft{id});
  (void)controls.apply_commands();
  CHECK(universe.craft(id).control().steering() == 0.5);
  CHECK(universe.craft(id).control().throttle() == 0.4);
}

TEST_CASE("A locked pilot cannot apply autosteer torque through the world tick") {
  Universe universe({root_body()}, resource_types());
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
  command->set_auto_steer_enabled(true, craft.newtonian().angle_rad());
  command->set_auto_steer_target(0.5);

  auto &controls = universe.controls();
  controls.submit(ControlManager::SelectCraft{id});
  controls.submit(ControlManager::SetThrottle{0.5});
  (void)controls.apply_commands();
  controls.set_pilot_locked(true);
  REQUIRE_FALSE(universe.tick(1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == 0.0);

  controls.set_pilot_locked(false);
  REQUIRE_FALSE(universe.tick(1.0).blocked);
  CHECK(craft.control().steering() > 0.0);
  const double momentum_after_steering = craft.newtonian().angular_momentum_kg_m2_per_s();
  CHECK(momentum_after_steering > 0.0);

  command->set_auto_steer_enabled(false, craft.newtonian().angle_rad());
  REQUIRE_FALSE(universe.tick(1.0).blocked);
  CHECK(craft.control().steering() == 0.0);
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == momentum_after_steering);
}

TEST_CASE("Autosteer configuration and hold tween remain available with the pilot locked") {
  using flop::craft::AutoSteerMode;
  Universe universe({root_body()}, resource_types());
  auto config = pod_craft("Only");
  config.parts.front().plugins.front().values = CommandConfig{true};
  const auto id = universe.add_craft(std::move(config), pod_types());
  auto &controls = universe.controls();
  controls.set_pilot_locked(true);
  controls.submit(ControlManager::SelectCraft{id});
  controls.submit(ControlManager::ToggleAutoSteer{});
  controls.submit(ControlManager::SelectAutoSteerHold{id, AutoSteerMode::prograde, -0.4});
  controls.submit(ControlManager::SetThrottle{1.0});
  const auto results = controls.apply_commands();
  REQUIRE(results.size() == 4);
  CHECK(results[1].status == Status::applied);
  CHECK(results[2].status == Status::applied);
  CHECK(results[3].status == Status::unsupported);

  const auto *command = universe.craft(id).find_auto_steer_command();
  REQUIRE(command);
  CHECK(command->auto_steer_enabled());
  CHECK(command->auto_steer_mode() == AutoSteerMode::prograde);
  CHECK(command->auto_steer_target_rad() == 0.0);
  controls.advance_auto_steer(0.05);
  CHECK(command->auto_steer_target_rad() == Catch::Approx(2.0 * std::numbers::pi - 0.35));

  controls.submit(ControlManager::SelectAutoSteerHold{id, AutoSteerMode::prograde, -0.4});
  (void)controls.apply_commands();
  CHECK(command->auto_steer_mode() == AutoSteerMode::manual);
  controls.advance_auto_steer(0.2);
  CHECK(command->auto_steer_target_rad() == Catch::Approx(2.0 * std::numbers::pi - 0.35));

  controls.submit(ControlManager::SelectAutoSteerHold{id, AutoSteerMode::radial_in, 1.5});
  controls.submit(ControlManager::AimAutoSteer{id, 0.75});
  (void)controls.apply_commands();
  controls.advance_auto_steer(0.2);
  CHECK(command->auto_steer_target_rad() == 0.75);
  CHECK(command->auto_steer_mode() == AutoSteerMode::manual);
  controls.submit(ControlManager::ToggleAutoSteer{});
  (void)controls.apply_commands();
  CHECK_FALSE(command->auto_steer_enabled());
  CHECK(universe.craft(id).control().throttle() == 0.0);
}
