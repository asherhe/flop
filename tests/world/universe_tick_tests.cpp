// world stepping and explicit control handoff

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/warp_policy.hpp"
#include "flop/craft/config.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/math/utils.hpp"
#include "flop/world/control_manager.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/universe.hpp"

namespace {

using Catch::Approx;
using flop::craft::CraftConfig;
using flop::craft::CraftOrbitState;
using flop::craft::PartTypeConfig;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;
using flop::craft::plugin::CommandConfig;
using flop::craft::plugin::EngineConfig;
using flop::craft::plugin::ResourceConfig;
using flop::craft::plugin::ResourcePlugin;
using flop::world::ControlManager;
using flop::world::CraftId;
using flop::world::PilotSample;
using flop::world::Universe;

flop::world::BodyConfig root_body() {
  return {"Hamswell", 3.0e6, 9.8, 86400, {}};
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
           {{"EnginePlugin", true, EngineConfig{100.0, 980.0, {1, 0}, {{"NTO", 1.0}}}},
            {"ResourceContainerPlugin",
             true,
             ResourceConfig{{{"NTO", 100.0}}, {{"NTO", 100.0}}, {}}}}},
      },
  };
  config.plugins_resolved = true;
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

} // namespace

TEST_CASE("tick advances UT by the simulation duration") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  universe.tick(0.4);
  CHECK(universe.ut_sec() == Approx(0.4));
  universe.tick(0.4);
  CHECK(universe.ut_sec() == Approx(0.8));
}

TEST_CASE("A zero-duration tick drains commands in order without stepping craft") {
  Universe universe({root_body()}, resource_types(), 10.0);
  ControlManager &controls = universe.controls();
  const CraftId id = universe.add_craft(burn_craft(), craft_types());
  const auto &craft = universe.craft(id);
  const auto seed_before = craft.orbit_state();
  const double fuel_before = tank_fuel(craft);
  const double angle_before_rad = craft.newtonian().angle_rad();

  controls.submit(ControlManager::SelectCraft{id});
  controls.submit(ControlManager::SetThrottle{0.25});
  controls.submit(ControlManager::SetThrottle{0.75});
  universe.tick(0.0);

  CHECK(controls.active_craft_id() == id);
  CHECK(craft.control().throttle() == 0.75);
  CHECK_FALSE(controls.has_pending());
  CHECK(universe.ut_sec() == 10.0);
  CHECK(craft.orbit_state().epoch == seed_before.epoch);
  CHECK(craft.orbit_state().state == seed_before.state);
  CHECK(craft.orbit_state().frame_id == seed_before.frame_id);
  CHECK(craft.newtonian().angle_rad() == angle_before_rad);
  CHECK(tank_fuel(craft) == fuel_before);
}

TEST_CASE("Invalid tick durations leave queued commands untouched") {
  Universe universe({root_body()}, resource_types(), 1.0);
  ControlManager &controls = universe.controls();
  const CraftId id = universe.add_craft(burn_craft(), craft_types());
  controls.submit(ControlManager::SelectCraft{id});
  controls.submit(ControlManager::SetThrottle{0.5});

  for (double dt_sec :
       {-0.4,
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::denorm_min()}) {
    CAPTURE(dt_sec);
    CHECK_THROWS_AS(universe.tick(dt_sec), std::invalid_argument);
    CHECK(controls.has_pending());
    CHECK(controls.active_craft_id() == CraftId::invalid);
    CHECK(universe.ut_sec() == 1.0);
  }

  universe.tick(0.0);
  CHECK(controls.active_craft_id() == id);
  CHECK(universe.craft(id).control().throttle() == 0.5);
  CHECK_FALSE(controls.has_pending());
}

TEST_CASE("The pilot throttle is written to the craft before the step and burns over the step") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId id = universe.add_craft(burn_craft(), craft_types());
  controls.submit(ControlManager::SelectCraft{id});
  (void)controls.apply_commands();

  // an absolute throttle of 0.6 from the pilot sample
  const double throttle = 0.6;
  controls.set_pilot_sample(PilotSample{throttle, 0.0});

  const double fuel_before = tank_fuel(universe.craft(id));

  // one step at 20x warp: the simulation duration is 0.4 s
  controls.apply_pilot_sample();
  universe.tick(0.4);

  CHECK(universe.craft(id).control().throttle() == Approx(throttle));
  // UT advanced by the simulation duration
  CHECK(universe.ut_sec() == Approx(0.4));
  // the engine burned fuel over the step at the throttle written before it:
  // units = dt * thrust * throttle / (isp * g0)
  const double expected_burn = 0.4 * 980.0 * throttle / (100.0 * 9.8);
  CHECK(tank_fuel(universe.craft(id)) == Approx(fuel_before - expected_burn));
  CHECK(expected_burn > 0.0);
}

TEST_CASE("Held pilot input only reaches the active craft") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(burn_craft(), craft_types());
  const CraftId second = universe.add_craft(burn_craft(), craft_types());

  controls.submit(ControlManager::SelectCraft{first});
  (void)controls.apply_commands();
  controls.set_pilot_sample(PilotSample{0.5, 0.0});
  controls.apply_pilot_sample();
  universe.tick(0.02);

  CHECK(universe.craft(first).control().throttle() == Approx(0.5));
  // the unselected craft received no held input
  CHECK(universe.craft(second).control().throttle() == 0.0);
}

TEST_CASE("The pilot steering is written to the active craft before the step") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId first = universe.add_craft(burn_craft(), craft_types());
  const CraftId second = universe.add_craft(burn_craft(), craft_types());

  controls.submit(ControlManager::SelectCraft{first});
  (void)controls.apply_commands();
  controls.set_pilot_sample(PilotSample{0.0, -0.25});
  controls.apply_pilot_sample();
  universe.tick(0.02);

  CHECK(universe.craft(first).control().steering() == Approx(-0.25));
  CHECK(universe.craft(second).control().steering() == 0.0);
}

TEST_CASE("The warp ceiling drops to the powered limit when a craft is burning") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const CraftId id = universe.add_craft(burn_craft(), craft_types());

  // no craft powered yet: no ceiling
  CHECK(universe.any_craft_powered() == false);
  CHECK(std::isinf(flop::app::warp_ceiling(universe)));

  // open the throttle on the craft
  controls.submit(ControlManager::SelectCraft{id});
  controls.submit(ControlManager::SetThrottle{0.5});
  (void)controls.apply_commands();

  CHECK(universe.any_craft_powered());
  CHECK(flop::app::warp_ceiling(universe) == flop::app::POWERED_WARP_CEILING);
}

TEST_CASE("Inactive powered craft continues burning and limits warp") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const auto burning = universe.add_craft(burn_craft(), craft_types());
  const auto other = universe.add_craft(burn_craft(), craft_types());
  controls.submit(ControlManager::SelectCraft{burning});
  controls.submit(ControlManager::SetThrottle{0.5});
  controls.submit(ControlManager::SelectCraft{other});
  (void)controls.apply_commands();
  const double before = tank_fuel(universe.craft(burning));
  universe.tick(0.4);
  CHECK(tank_fuel(universe.craft(burning)) < before);
  CHECK(flop::app::warp_ceiling(universe) == flop::app::POWERED_WARP_CEILING);
}

TEST_CASE("World tick does not apply a held pilot sample") {
  Universe universe({root_body()}, resource_types());
  ControlManager &controls = universe.controls();
  const auto id = universe.add_craft(burn_craft(), craft_types());
  controls.submit(ControlManager::SelectCraft{id});
  (void)controls.apply_commands();
  controls.set_pilot_sample(PilotSample{0.7, 0.5});
  universe.tick(0.02);
  CHECK(universe.craft(id).control().throttle() == 0.0);
  CHECK(universe.craft(id).control().steering() == 0.0);
}

TEST_CASE("Every craft actuates at the same endpoint UT") {
  Universe universe({root_body()}, resource_types(), 10.0);
  ControlManager &controls = universe.controls();
  const auto first = universe.add_craft(burn_craft(), craft_types());
  const auto second = universe.add_craft(burn_craft(), craft_types());
  controls.submit(ControlManager::SelectCraft{first});
  controls.submit(ControlManager::SetThrottle{0.5});
  controls.submit(ControlManager::SelectCraft{second});
  controls.submit(ControlManager::SetThrottle{0.5});
  universe.tick(0.4);
  CHECK_FALSE(controls.has_pending());
  CHECK(controls.active_craft_id() == second);
  CHECK(universe.craft(first).orbit_state().epoch == Approx(10.4));
  CHECK(universe.craft(second).orbit_state().epoch == Approx(10.4));
  CHECK(universe.ut_sec() == Approx(10.4));
}

TEST_CASE("Live craft queries publish the completed tick's UT and seed revision") {
  const flop::world::BodyConfig moon{
      "moon", 10, 1, 100, flop::world::BodyOrbitConfig{"Hamswell", 1e7, 0, 0, 0, 0}
  };
  Universe universe({root_body(), moon}, resource_types(), 10.0);
  auto config = burn_craft();
  config.initial_attitude = {0.2, 250};
  const auto id = universe.add_craft(config, craft_types());
  auto crafts = universe.crafts();
  auto &craft = *crafts.begin();
  const auto initial = universe.sample_live_craft(id);
  REQUIRE(initial);
  REQUIRE(initial->craft);
  CHECK(initial->ut_sec == 10.0);
  CHECK(initial->output_frame_id == craft.frame_id());
  CHECK(initial->craft->primary_frame_id == craft.frame_id());
  CHECK(initial->craft->seed_revision == craft.seed_revision());

  universe.controls().submit(ControlManager::SelectCraft{id});
  universe.controls().submit(ControlManager::SetThrottle{0.5});
  constexpr double DT_SEC = 0.4;
  const auto seed_before = craft.orbit_state();
  const auto mu = universe.reference_frames().frame(craft.frame_id()).gravitational_parameter;
  const auto coast_state =
      flop::orbit::UniversalPropagator(mu, seed_before).state_at(initial->ut_sec + DT_SEC);
  const auto mass_before = craft.mass_properties();
  const double coast_angle = flop::wrap_angle(
      config.initial_attitude.angle_rad + config.initial_attitude.angular_momentum_kg_m2_per_s /
                                              mass_before.moment_of_inertia_kg_m2 * DT_SEC
  );
  const auto &forecast = craft.predict_patches(initial->ut_sec, initial->ut_sec + 10.0);
  REQUIRE(forecast.segments.patch_at(initial->ut_sec + DT_SEC));
  universe.tick(DT_SEC);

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
  CHECK(burned->state.velocity.approx(coast_state.velocity + delta_v));
  CHECK_FALSE(craft.forecast().source_seed_revision);
  CHECK(craft.forecast().segments.patches.empty());
  const flop::orbit::UniversalPropagator orbit_after_burn(mu, craft.orbit_state());
  CHECK(burned->state.approx(orbit_after_burn.state_at(burned->ut_sec)));

  const auto moon_frame = universe.frame_id("moon");
  const auto relative = universe.sample_live_craft(id, moon_frame);
  REQUIRE(relative);
  REQUIRE(relative->craft);
  CHECK(relative->output_frame_id == moon_frame);
  CHECK(relative->craft->primary_frame_id == craft.frame_id());
  CHECK(relative->ut_sec == burned->ut_sec);
  const auto moon_state = universe.body_state("moon", relative->ut_sec);
  CHECK(relative->state.position.approx(burned->state.position - moon_state.position));
  CHECK(relative->state.velocity.approx(burned->state.velocity - moon_state.velocity));

  universe.controls().submit(ControlManager::SetThrottle{0});
  universe.tick(0.4);
  const auto coast = universe.sample_live_craft(id);
  REQUIRE(coast);
  REQUIRE(coast->craft);
  CHECK(coast->ut_sec == Approx(10.8));
  CHECK(coast->craft->seed_revision == burned->craft->seed_revision);
  CHECK(coast->state.approx(orbit_after_burn.state_at(coast->ut_sec)));
}

TEST_CASE("Endpoint torque preserves the coasted attitude and exact orbital seed") {
  Universe universe({root_body()}, resource_types(), 10.0);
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

  universe.controls().submit(ControlManager::SelectCraft{id});
  universe.tick(0.0);
  universe.controls().set_pilot_sample(PilotSample{0.0, 0.5});
  universe.controls().apply_pilot_sample();
  universe.tick(DT_SEC);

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

TEST_CASE("A failed world tick leaves the last committed orbit readable") {
  Universe universe({root_body()}, resource_types(), 10.0);
  const auto first = universe.add_craft(burn_craft(), craft_types());
  auto overflowing = burn_craft();
  // finite components whose orbital radius cannot be represented
  const double largest = std::numeric_limits<double>::max();
  overflowing.orbit->state.position = {largest, largest};
  universe.add_craft(overflowing, craft_types());

  const auto before = universe.sample_live_craft(first);
  REQUIRE(before);
  REQUIRE(before->craft);
  universe.controls().submit(ControlManager::SelectCraft{first});
  universe.controls().submit(ControlManager::SetThrottle{0.5});
  CHECK_THROWS_AS(universe.tick(0.4), std::domain_error);

  const auto after = universe.sample_live_craft(first);
  REQUIRE(after);
  REQUIRE(after->craft);
  CHECK(universe.ut_sec() == before->ut_sec);
  CHECK(after->ut_sec == before->ut_sec);
  CHECK(after->craft->seed_revision == before->craft->seed_revision);
  CHECK(after->state == before->state);
}
