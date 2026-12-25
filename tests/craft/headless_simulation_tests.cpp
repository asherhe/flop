// headless craft simulation acceptance checks.
//
// These exercise the full simulation loop through a real Craft and the public
// API: command input updates CraftControl, actuators drain propellant and
// accumulate force/torque, CraftNewtonian integrates motion from a fresh
// post-drain mass snapshot and conditionally reseeds the orbit, and an
// exhausted engine flames out. Every numerical expectation is computed
// independently from the fixture constants, never by calling the production
// mass aggregator or Newtonian integrator.

#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/math/utils.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/orbit/state.hpp"

#include "support/stub_universe_context.hpp"

namespace {

using flop::Vec2d;
using flop::wrap_angle;
using flop::craft::Craft;
using flop::craft::CraftConfig;
using flop::craft::PartTypeConfig;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;
using flop::craft::plugin::CommandConfig;
using flop::craft::plugin::CommandPlugin;
using flop::craft::plugin::EngineConfig;
using flop::craft::plugin::EnginePlugin;
using flop::craft::plugin::ReactionWheelConfig;
using flop::craft::plugin::ResourceConfig;
using flop::craft::plugin::ResourcePlugin;

// synthetic Hamswell frame used by every scenario: a single infinite-SOI parent
constexpr double mu_hamswell = 8.82e13;

flop::orbit::OriginHierarchy origins() {
  return flop::orbit::OriginHierarchy(
      {{"Hamswell", mu_hamswell, {}, {}, std::numeric_limits<double>::infinity()}}
  );
}

// fixture constants shared by the primary numerical scenarios
constexpr double engine_thrust_newtons = 980.0;
constexpr double engine_isp_sec = 100.0;
constexpr double standard_gravity = 9.8; // the g0 the engine model uses
constexpr double wheel_torque_newton_meters = 40.0;
constexpr double pod_dry_kg = 400.0;
constexpr double tank_dry_kg = 300.0;
constexpr double engine_dry_kg = 200.0;
const Vec2d engine_position{1.0, -3.0};
const Vec2d tank_position{0.0, -2.0};
const Vec2d pod_position{0.0, 0.0};
constexpr double nto_density_kg_per_unit = 1.0;
constexpr double initial_fuel_units = 10.0;
constexpr double initial_attitude_rad = 0.25;

// the craft orbit seed, identical across scenarios. a cartesian seed in
// Hamswell's frame equivalent to the elements h=1.73e10, e=0.08, omega=1, M0=1.
flop::craft::CraftOrbitState orbit_seed() {
  return {
      "Hamswell",
      {{-1775017.642566629, 2763005.5625398336}, {-4632.602307965213, -2535.239056863811}},
      0,
  };
}

// engine craft-space thrust direction: local (1,0) rotated by the engine's
// pi/2 part angle lands on +y
Vec2d craft_thrust_unit() {
  return Vec2d{1.0, 0.0}.rotate(std::numbers::pi / 2.0);
}

// install the parts in the deliberately adversarial order: engine, then tank,
// then the command pod last, so that correct command-before-actuator ordering
// cannot depend on part order
CraftConfig primary_config(double fuel_units = initial_fuel_units) {
  CraftConfig config{"Primary", orbit_seed(), {initial_attitude_rad, 0.0}, {}};
  config.plugins_resolved = true;
  config.parts = {
      {"Engine",
       "engine",
       "Engine",
       engine_position,
       std::numbers::pi / 2.0,
       {{"fwd", "tank", "aft"}},
       {{"EnginePlugin",
         true,
         EngineConfig{.isp_sec = engine_isp_sec, .thrust_newtons = engine_thrust_newtons, .propellant_ratio = {{"NTO", 1.0}}, .nozzle_angle_rad = std::numbers::pi / 2}}}},
      {"Tank",
       "tank",
       "Tank",
       tank_position,
       0.0,
       {{"aft", "engine", "fwd"}, {"fwd", "pod", "aft"}},
       {{"ResourceContainerPlugin",
         true,
         ResourceConfig{{{"NTO", initial_fuel_units}}, {{"NTO", fuel_units}}, {}}}}},
      {"Pod",
       "pod",
       "Pod",
       pod_position,
       0.0,
       {{"aft", "tank", "fwd"}},
       {{"CommandPlugin", true, CommandConfig{}},
        {"ReactionWheelPlugin", true, ReactionWheelConfig{wheel_torque_newton_meters}}}},
  };
  return config;
}

std::vector<PartTypeConfig> primary_types() {
  return {
      {"Engine", "Engine", engine_dry_kg, true, {{"fwd", {0, 1}}}},
      {"Tank", "Tank", tank_dry_kg, true, {{"aft", {0, -1}}, {"fwd", {0, 1}}}},
      {"Pod", "Pod", pod_dry_kg, true, {{"aft", {0, -1}}}},
  };
}

// the same craft with the pod placed first, used to prove the physical outcome
// does not depend on part ordering
CraftConfig pod_first_config(double fuel_units = initial_fuel_units) {
  CraftConfig config{"PodFirst", orbit_seed(), {initial_attitude_rad, 0.0}, {}};
  config.plugins_resolved = true;
  config.parts = {
      {"Pod",
       "pod",
       "Pod",
       pod_position,
       0.0,
       {{"aft", "tank", "fwd"}},
       {{"CommandPlugin", true, CommandConfig{}},
        {"ReactionWheelPlugin", true, ReactionWheelConfig{wheel_torque_newton_meters}}}},
      {"Tank",
       "tank",
       "Tank",
       tank_position,
       0.0,
       {{"aft", "engine", "fwd"}, {"fwd", "pod", "aft"}},
       {{"ResourceContainerPlugin",
         true,
         ResourceConfig{{{"NTO", initial_fuel_units}}, {{"NTO", fuel_units}}, {}}}}},
      {"Engine",
       "engine",
       "Engine",
       engine_position,
       std::numbers::pi / 2.0,
       {{"fwd", "tank", "aft"}},
       {{"EnginePlugin",
         true,
         EngineConfig{.isp_sec = engine_isp_sec, .thrust_newtons = engine_thrust_newtons, .propellant_ratio = {{"NTO", 1.0}}, .nozzle_angle_rad = std::numbers::pi / 2}}}},
  };
  return config;
}

flop::testing::StubUniverseContext primary_context() {
  return flop::testing::StubUniverseContext(
      origins(), {{"NTO", "N2O4", nto_density_kg_per_unit, ResourceFlow::stage}}
  );
}

const EnginePlugin &engine_of(const Craft &craft) {
  for (const auto &plugin : craft.part("engine").installed_plugins()) {
    if (const auto *engine = dynamic_cast<const EnginePlugin *>(plugin.get())) {
      return *engine;
    }
  }
  FAIL("engine has no engine plugin");
  throw std::logic_error("unreachable");
}

// live NTO units reachable through any container on the tank
double fuel_units_of(const Craft &craft) {
  for (const auto &plugin : craft.part("tank").installed_plugins()) {
    if (const auto *container = dynamic_cast<const ResourcePlugin *>(plugin.get())) {
      if (const auto *slot = container->find_slot("NTO")) {
        return slot->amount_units;
      }
    }
  }
  FAIL("tank has no NTO slot");
  throw std::logic_error("unreachable");
}

// independently computed point-mass properties for the primary fixture, given
// the post-drain fuel quantity on the tank
struct Oracle {
  double total_mass_kg;
  Vec2d com;
  double moment_of_inertia_kg_m2;
};

Oracle mass_oracle(double fuel_units) {
  const double engine_mass = engine_dry_kg;
  const double tank_mass = tank_dry_kg + fuel_units * nto_density_kg_per_unit;
  const double pod_mass = pod_dry_kg;
  const double total = engine_mass + tank_mass + pod_mass;
  const Vec2d weighted =
      engine_mass * engine_position + tank_mass * tank_position + pod_mass * pod_position;
  const Vec2d com = weighted / total;
  const double inertia = engine_mass * (engine_position - com).dot(engine_position - com) +
                         tank_mass * (tank_position - com).dot(tank_position - com) +
                         pod_mass * (pod_position - com).dot(pod_position - com);
  return {total, com, inertia};
}

} // namespace

TEST_CASE("Headless burn integrates fresh mass, combined torque, and reseeds each step") {
  const auto context = primary_context();
  Craft craft(primary_config(), context, primary_types());

  // hold the throttle at 0.5 for every step
  craft.control().set_throttle(0.5);
  craft.control().set_steering(0.25);

  const double steering = 0.25;
  const double dt = 1.0;
  const double mu = mu_hamswell;

  double fuel_before = initial_fuel_units;
  double prev_momentum = 0.0;
  double prev_angle = initial_attitude_rad;
  double prev_kick_magnitude = 0.0;

  for (int step_index = 0; step_index < 3; ++step_index) {

    const double now_ut = dt * (step_index + 1);

    // copy the prior seed and propagate it analytically to the upcoming epoch;
    // this is the coast state the kick is added onto
    const auto seed_before = craft.orbit_state();
    const flop::orbit::UniversalPropagator coast(mu, seed_before);
    const auto coast_state = coast.state_at(now_ut);
    CHECK(craft.state_at(now_ut).approx(coast_state));

    craft.step(now_ut, dt);

    // the throttle stays at 0.5 across steps
    CHECK(craft.control().throttle() == Catch::Approx(0.5).epsilon(1e-9));
    CHECK(craft.control().steering() == Catch::Approx(steering).epsilon(1e-9));

    // this step consumes 0.5 units, including the first despite the pod running
    // its control phase after the engine's actuation phase would have appeared
    const double fuel_after = fuel_before - 0.5;
    CHECK(fuel_units_of(craft) == Catch::Approx(fuel_after).epsilon(1e-9));

    // post-drain mass properties drive the integration this step
    const Oracle oracle = mass_oracle(fuel_after);
    const auto mass = craft.mass_properties();
    CHECK(mass.total_mass_kg == Catch::Approx(oracle.total_mass_kg).epsilon(1e-9));
    CHECK(mass.center_of_mass_meters.approx(oracle.com, 1e-9));
    CHECK(
        mass.moment_of_inertia_kg_m2 == Catch::Approx(oracle.moment_of_inertia_kg_m2).epsilon(1e-9)
    );

    // craft-space thrust along +y, applied off-center at the engine
    const Vec2d craft_force = 0.5 * engine_thrust_newtons * craft_thrust_unit();
    const Vec2d arm = engine_position - oracle.com;
    const double force_torque = arm.cross(craft_force);
    const double wheel_torque = wheel_torque_newton_meters * steering;
    CHECK(wheel_torque == Catch::Approx(10.0).epsilon(1e-9));
    const double net_torque = force_torque + wheel_torque;

    const double momentum = prev_momentum + net_torque * dt;
    const double omega = momentum / oracle.moment_of_inertia_kg_m2;
    const double coast_omega = prev_momentum / mass_oracle(fuel_before).moment_of_inertia_kg_m2;
    const double angle = wrap_angle(prev_angle + coast_omega * dt);
    CHECK(
        craft.newtonian().angular_momentum_kg_m2_per_s() == Catch::Approx(momentum).epsilon(1e-9)
    );
    CHECK(craft.newtonian().angular_velocity_rad_per_s() == Catch::Approx(omega).epsilon(1e-9));
    CHECK(craft.newtonian().angle_rad() == Catch::Approx(angle).epsilon(1e-9));

    // the velocity kick uses the coasted attitude and the post-drain mass
    const Vec2d kick = craft_force.rotate(angle) * dt / oracle.total_mass_kg;

    const auto seed_after = craft.orbit_state();
    CHECK(seed_after.epoch == Catch::Approx(now_ut));
    CHECK(seed_after.origin_id == seed_before.origin_id);
    CHECK(seed_after.state.position.approx(coast_state.position, 1e-9, 1e-6));
    CHECK((seed_after.state.velocity - coast_state.velocity).approx(kick, 1e-9, 1e-8));
    CHECK(craft.state_at(now_ut) == seed_after.state);

    // equal thrust against a lightening craft gives a growing kick
    const double kick_magnitude = kick.length();
    if (step_index > 0) {
      CHECK(kick_magnitude > prev_kick_magnitude);
    }

    fuel_before = fuel_after;
    prev_momentum = momentum;
    prev_angle = angle;
    prev_kick_magnitude = kick_magnitude;
  }
}

TEST_CASE("Headless control-phase ordering is independent of part ordering") {
  const auto context = primary_context();
  Craft engine_first(primary_config(), context, primary_types());
  Craft pod_first(pod_first_config(), context, primary_types());

  for (Craft *craft : {&engine_first, &pod_first}) {
    craft->control().set_throttle(0.5);
    craft->control().set_steering(0.25);
    craft->step(1.0, 1.0);
  }

  CHECK(engine_first.control().throttle() == Catch::Approx(pod_first.control().throttle()));
  CHECK(engine_first.control().steering() == Catch::Approx(pod_first.control().steering()));
  CHECK(fuel_units_of(engine_first) == Catch::Approx(fuel_units_of(pod_first)).epsilon(1e-12));

  const auto mass_a = engine_first.mass_properties();
  const auto mass_b = pod_first.mass_properties();
  CHECK(mass_a.total_mass_kg == Catch::Approx(mass_b.total_mass_kg).epsilon(1e-12));
  CHECK(mass_a.center_of_mass_meters.approx(mass_b.center_of_mass_meters, 1e-12));
  CHECK(
      mass_a.moment_of_inertia_kg_m2 == Catch::Approx(mass_b.moment_of_inertia_kg_m2).epsilon(1e-12)
  );

  CHECK(
      engine_first.newtonian().angle_rad() ==
      Catch::Approx(pod_first.newtonian().angle_rad()).epsilon(1e-12)
  );
  CHECK(
      engine_first.newtonian().angular_momentum_kg_m2_per_s() ==
      Catch::Approx(pod_first.newtonian().angular_momentum_kg_m2_per_s()).epsilon(1e-12)
  );
  CHECK(engine_first.orbit_state().epoch == pod_first.orbit_state().epoch);
  CHECK(engine_first.orbit_state().state.approx(pod_first.orbit_state().state, 1e-12, 1e-12));
}

TEST_CASE("Headless pure steering spins the craft without burning or reseeding") {
  const auto context = primary_context();

  for (const double steering : {0.25, -0.25}) {
    Craft craft(primary_config(), context, primary_types());
    craft.control().set_steering(steering);

    const auto seed_before = craft.orbit_state();
    const double fuel_before = fuel_units_of(craft);

    const double dt = 1.0;
    const double momentum_before = craft.newtonian().angular_momentum_kg_m2_per_s();
    craft.step(1.0, dt);

    // wheel-only torque: delta L = 40 * steering * dt = +/-10
    const double expected_delta = wheel_torque_newton_meters * steering * dt;
    CHECK(
        craft.newtonian().angular_momentum_kg_m2_per_s() - momentum_before ==
        Catch::Approx(expected_delta).epsilon(1e-9)
    );
    CHECK(std::abs(expected_delta) == Catch::Approx(10.0).epsilon(1e-9));

    // no throttle: no drain and no reseed, so the seed is untouched
    CHECK(fuel_units_of(craft) == fuel_before);
    CHECK(craft.orbit_state().epoch == seed_before.epoch);
    CHECK(craft.orbit_state().state == seed_before.state);

    // neutralize steering and step again: momentum holds (torque was cleared),
    // but attitude keeps advancing from the standing spin
    craft.control().set_steering(0.0);
    const double momentum_latched = craft.newtonian().angular_momentum_kg_m2_per_s();
    const double angle_before = craft.newtonian().angle_rad();
    const double omega = craft.newtonian().angular_velocity_rad_per_s();
    craft.step(2.0, dt);
    CHECK(
        craft.newtonian().angular_momentum_kg_m2_per_s() ==
        Catch::Approx(momentum_latched).epsilon(1e-12)
    );
    CHECK(
        craft.newtonian().angle_rad() ==
        Catch::Approx(wrap_angle(angle_before + omega * dt)).epsilon(1e-9)
    );
    CHECK(craft.orbit_state().epoch == seed_before.epoch);
  }
}

TEST_CASE("Headless throttle cut stops the burn and holds the seed while coasting") {
  const auto context = primary_context();
  Craft craft(primary_config(), context, primary_types());

  // a powered step first
  craft.control().set_throttle(0.5);
  craft.control().set_steering(0.0);
  craft.step(1.0, 1.0);
  REQUIRE(craft.orbit_state().epoch == Catch::Approx(1.0));
  const double fuel_after_burn = fuel_units_of(craft);

  // cut the throttle to zero before the step
  craft.control().set_throttle(0.0);
  craft.step(2.0, 1.0);
  REQUIRE(craft.control().throttle() == Catch::Approx(0.0));
  // this step still drew nothing: the engine saw the cut throttle of zero
  const double fuel_after_cut = fuel_units_of(craft);

  // from here the craft coasts: the seed must be preserved exactly
  const auto coasting_seed = craft.orbit_state();
  const auto coasting_revision = craft.seed_revision();
  const auto forecast_revision = craft.predict_patches(2.0, 20.0).forecast_revision;
  const double fuel_coasting = fuel_units_of(craft);
  for (double ut = 3.0; ut <= 8.0; ut += 1.0) {
    craft.step(ut, 1.0);
    CHECK(craft.orbit_state().epoch == coasting_seed.epoch);
    CHECK(craft.orbit_state().state == coasting_seed.state);
    CHECK(craft.orbit_state().origin_id == coasting_seed.origin_id);
    CHECK(craft.seed_revision() == coasting_revision);
    CHECK(craft.forecast().forecast_revision == forecast_revision);
    CHECK(craft.forecast().source_seed_revision == coasting_revision);
    CHECK(fuel_units_of(craft) == fuel_coasting);
  }
  CHECK(fuel_after_cut == Catch::Approx(fuel_after_burn).epsilon(1e-12));
}

TEST_CASE("Headless partial final burn scales thrust and latches flame-out on the next step") {
  const auto context = primary_context();
  Craft craft(primary_config(0.25), context, primary_types());

  // full throttle in one step; only 0.25 units are available
  craft.control().set_throttle(1.0);
  craft.control().set_steering(0.0);

  const auto seed_before = craft.orbit_state();
  const flop::orbit::UniversalPropagator coast(mu_hamswell, seed_before);
  const auto coast_state = coast.state_at(1.0);

  craft.step(1.0, 1.0);

  // nominal full-throttle flow is 1 unit/s, only 0.25 available: factor 0.25
  const double factor = 0.25;
  CHECK(craft.control().throttle() == Catch::Approx(1.0));
  CHECK(fuel_units_of(craft) == Catch::Approx(0.0).margin(1e-12));
  CHECK(fuel_units_of(craft) >= 0.0);

  // post-drain mass is dry mass only
  const Oracle oracle = mass_oracle(0.0);
  CHECK(oracle.total_mass_kg == Catch::Approx(pod_dry_kg + tank_dry_kg + engine_dry_kg));
  const auto mass = craft.mass_properties();
  CHECK(mass.total_mass_kg == Catch::Approx(oracle.total_mass_kg).epsilon(1e-9));
  CHECK(mass.center_of_mass_meters.approx(oracle.com, 1e-9));

  // scaled thrust of 245 N and its torque drove the step
  const Vec2d craft_force = factor * engine_thrust_newtons * craft_thrust_unit();
  CHECK((factor * engine_thrust_newtons) == Catch::Approx(245.0));
  const double net_torque = (engine_position - oracle.com).cross(craft_force);
  const double momentum = net_torque * 1.0;
  const double omega = momentum / oracle.moment_of_inertia_kg_m2;
  CHECK(craft.newtonian().angular_momentum_kg_m2_per_s() == Catch::Approx(momentum));
  CHECK(craft.newtonian().angular_velocity_rad_per_s() == Catch::Approx(omega));
  CHECK(craft.newtonian().angle_rad() == Catch::Approx(initial_attitude_rad));
  const Vec2d kick = craft_force.rotate(initial_attitude_rad) / oracle.total_mass_kg;

  CHECK(craft.orbit_state().epoch == Catch::Approx(1.0));
  CHECK((craft.orbit_state().state.velocity - coast_state.velocity).approx(kick, 1e-9, 1e-8));

  // the engine stays enabled after a propellant-limited but nonzero burn
  CHECK(engine_of(craft).enabled());

  // next positive-throttle step: now there is no fuel, so the engine disables,
  // nothing drains, and the seed is left exactly where the burn put it
  const auto latched_seed = craft.orbit_state();

  craft.step(2.0, 1.0);
  CHECK_FALSE(engine_of(craft).enabled());
  CHECK(fuel_units_of(craft) == Catch::Approx(0.0).margin(1e-12));
  CHECK(craft.orbit_state().epoch == latched_seed.epoch);
  CHECK(craft.orbit_state().state == latched_seed.state);

  // several further steps keep both mass and seed stable (spin may continue)
  const double stable_mass = craft.mass_properties().total_mass_kg;
  for (double ut = 3.0; ut <= 6.0; ut += 1.0) {
    craft.step(ut, 1.0);
    CHECK(craft.mass_properties().total_mass_kg == Catch::Approx(stable_mass).epsilon(1e-12));
    CHECK(craft.orbit_state().state == latched_seed.state);
  }
}

TEST_CASE("Headless mixed-density burn preserves the configured unit ratio") {
  // two stage-flow propellants with densities 1 and 2 kg/unit, ratio 1:1
  flop::testing::StubUniverseContext context(
      origins(),
      {{"NTO", "N2O4", 1.0, ResourceFlow::stage}, {"UDMH", "UDMH", 2.0, ResourceFlow::stage}}
  );

  CraftConfig config{"Mixed", orbit_seed(), {initial_attitude_rad, 0.0}, {}};
  config.plugins_resolved = true;
  const double nto_start = 10.0;
  const double udmh_start = 1.0 / 24.0;
  config.parts = {
      {"Engine",
       "engine",
       "Engine",
       engine_position,
       std::numbers::pi / 2.0,
       {{"fwd", "tank", "aft"}},
       {{"EnginePlugin",
         true,
         EngineConfig{
             .isp_sec = engine_isp_sec,
             .thrust_newtons = engine_thrust_newtons,
             .propellant_ratio = {{"NTO", 1.0}, {"UDMH", 1.0}},
             .nozzle_angle_rad = std::numbers::pi / 2
         }}}},
      {"Tank",
       "tank",
       "Tank",
       tank_position,
       0.0,
       {{"aft", "engine", "fwd"}, {"fwd", "pod", "aft"}},
       {{"ResourceContainerPlugin",
         true,
         ResourceConfig{
             {{"NTO", nto_start}, {"UDMH", udmh_start}},
             {{"NTO", nto_start}, {"UDMH", udmh_start}},
             {}
         }}}},
      {"Pod",
       "pod",
       "Pod",
       pod_position,
       0.0,
       {{"aft", "tank", "fwd"}},
       {{"CommandPlugin", true, CommandConfig{}}}},
  };
  const std::vector<PartTypeConfig> types = primary_types();

  Craft craft(config, context, types);
  craft.control().set_throttle(1.0);

  const double mass_before_kg = craft.mass_properties().total_mass_kg;
  const auto seed_before = craft.orbit_state();
  const flop::orbit::UniversalPropagator coast(mu_hamswell, seed_before);
  const auto coast_state = coast.state_at(1.0);

  craft.step(1.0, 1.0);

  // full thrust for one second needs 1 kg, or 1/3 unit of each propellant.
  // the available UDMH limits the burn to 1/24 unit of each, or 1/8 kg total.
  double nto_live = 0.0;
  double udmh_live = 0.0;
  for (const auto &plugin : craft.part("tank").installed_plugins()) {
    if (const auto *container = dynamic_cast<const ResourcePlugin *>(plugin.get())) {
      nto_live = container->find_slot("NTO")->amount_units;
      udmh_live = container->find_slot("UDMH")->amount_units;
    }
  }
  CHECK(nto_live == Catch::Approx(nto_start - 1.0 / 24.0).epsilon(1e-12));
  CHECK(udmh_live == Catch::Approx(0.0).margin(1e-12));

  const double expected_mass_kg = mass_before_kg - 1.0 / 8.0;
  CHECK(craft.mass_properties().total_mass_kg == Catch::Approx(expected_mass_kg).epsilon(1e-9));

  // the limiting propellant supports 1/8 of the requested 980 N
  const Vec2d craft_force = 122.5 * craft_thrust_unit();
  const double angle = craft.newtonian().angle_rad();
  const Vec2d kick = craft_force.rotate(angle) * 1.0 / expected_mass_kg;
  CHECK((craft.orbit_state().state.velocity - coast_state.velocity).approx(kick, 1e-9, 1e-8));

  // flame-out on the next step despite NTO leftovers (UDMH is gone)
  craft.step(2.0, 1.0);
  CHECK_FALSE(engine_of(craft).enabled());
  CHECK(nto_live > 0.0);
}

TEST_CASE("Orbital hold uses the coasted velocity before the engine impulse") {
  const auto context = primary_context();
  auto config = primary_config();
  config.parts.back().plugins.front().values = CommandConfig{true};
  Craft craft(std::move(config), context, primary_types());
  auto *command = craft.part("pod").get_plugin<CommandPlugin>();
  REQUIRE(command);
  command->set_auto_steer_enabled(true, craft.newtonian().angle_rad());
  command->set_auto_steer_mode(flop::craft::AutoSteerMode::prograde);
  craft.control().set_throttle(1.0);

  const auto before_impulse = craft.state_at(1.0).velocity;
  REQUIRE(craft.step(1.0, 1.0) != Vec2d{});
  const auto after_impulse = craft.state_at(1.0).velocity;
  CHECK_FALSE(after_impulse.approx(before_impulse));
  CHECK(
      command->auto_steer_target_rad() ==
      Catch::Approx(
          wrap_angle(std::atan2(before_impulse.y, before_impulse.x) - std::numbers::pi / 2.0)
      )
  );
}
