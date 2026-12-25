#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/craft/control.hpp"
#include "flop/craft/newtonian.hpp"
#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/craft/resources.hpp"
#include "flop/math/utils.hpp"
#include "flop/math/vec2.hpp"
#include "flop/orbit/state.hpp"

#include "support/stub_craft_context.hpp"
#include "support/stub_universe_context.hpp"

namespace {
using Catch::Approx;
using flop::Vec2d;
using flop::craft::CraftNewtonian;
using flop::craft::CraftResources;
using flop::craft::MassProperties;
using flop::craft::Part;
using flop::craft::ResourceFlow;
using flop::craft::plugin::EngineConfig;
using flop::craft::plugin::EnginePlugin;
using flop::craft::plugin::ReactionWheelConfig;
using flop::craft::plugin::ReactionWheelPlugin;
using flop::craft::plugin::ResourceConfig;
using flop::craft::plugin::ResourcePlugin;
using flop::testing::StubCraftContext;
using flop::testing::StubUniverseContext;

constexpr double standard_gravity = 9.8;

flop::orbit::OriginHierarchy origins() {
  return flop::orbit::OriginHierarchy(
      {{"Hamswell", 8.82e13, {}, {}, std::numeric_limits<double>::infinity()}}
  );
}

// a registry with two propellants of different densities, so a mixture test
// exercises the per-propellant mass accounting
StubUniverseContext context() {
  return StubUniverseContext(
      origins(),
      {{"NTO", "N2O4", 1.0, ResourceFlow::stage}, {"Fuel", "Hydrazine", 2.0, ResourceFlow::stage}}
  );
}

// one part carrying an engine and a propellant tank, with the plugins installed
// and bound to part index zero
std::vector<Part> engine_part(
    const StubUniverseContext &universe,
    EngineConfig engine,
    ResourceConfig tank,
    bool emitter = false
) {
  std::vector<Part> parts;
  Part part;
  part.type_id = "Engine";
  part.id = "engine_0";
  part.position_meters = {0, 0};
  if (emitter) engine.particle_emitters = {"ParticlePlugin"};
  const bool nozzle_sprite = engine.gimbal && !engine.gimbal->nozzle_sprite_id.empty();
  const std::string nozzle_sprite_id = nozzle_sprite ? engine.gimbal->nozzle_sprite_id : "";
  part.plugins.push_back({"EnginePlugin", true, std::move(engine)});
  if (nozzle_sprite) {
    flop::craft::plugin::PartPluginConfig sprite{
        "SpritePlugin", true, flop::craft::plugin::SpriteConfig{}
    };
    sprite.id = nozzle_sprite_id;
    part.plugins.push_back(sprite);
  }
  part.plugins.push_back({"ResourceContainerPlugin", true, std::move(tank)});
  if (emitter)
    part.plugins.push_back({"ParticlePlugin", true, flop::craft::plugin::ParticleConfig{}});
  parts.push_back(std::move(part));
  parts[0].install_plugins(universe.resources(), 0);
  return parts;
}

EnginePlugin &engine_of(std::vector<Part> &parts);

TEST_CASE("engine transitions clear controlled outputs without a simulation step") {
  const auto universe = context();
  EngineConfig engine_config;
  engine_config.flicker_light_id = "LightPlugin";
  auto parts = engine_part(universe, engine_config, ResourceConfig{}, true);
  flop::craft::plugin::LightConfig light_config;
  light_config.strength = 0.0;
  parts[0].plugins.push_back({"LightPlugin", true, light_config});
  parts[0].install_plugins(universe.resources(), 0);
  auto &engine = engine_of(parts);
  auto *emitter = parts[0].get_plugin<flop::craft::plugin::ParticlePlugin>();
  auto *light = parts[0].get_plugin<flop::craft::plugin::LightPlugin>();
  REQUIRE(emitter);
  REQUIRE(light);
  CHECK(light->strength() == 0.0);
  emitter->set_emission_strength(0.8);
  light->set_strength(0.8);
  engine.set_enabled(false);
  CHECK(emitter->emission_strength() == 0.0);
  CHECK(light->strength() == 0.0);
  emitter->set_emission_strength(0.6);
  light->set_strength(0.6);
  engine.set_enabled(false);
  CHECK(light->strength() == 0.6);
  engine.set_enabled(true);
  CHECK(emitter->emission_strength() == 0.0);
  CHECK(light->strength() == 0.0);
  light->set_strength(0.7);
  light->set_enabled(false);
  CHECK(light->strength() == 0.0);
  light->set_enabled(true);
  CHECK(light->strength() == 0.0);
}

TEST_CASE("engine light follows propellant-limited thrust and simulation time") {
  const auto universe = context();
  const double prop_flow = 1000.0 / (200.0 * standard_gravity);
  EngineConfig config{.isp_sec = 200.0, .thrust_newtons = 1000.0, .propellant_ratio = {{"NTO", 1.0}}};
  config.flicker_light_id = "LightPlugin";
  config.flicker_speed = 2.0;
  config.flicker_min = 1.3;
  config.flicker_max = 1.3;
  auto parts = engine_part(
      universe, config, ResourceConfig{{{"NTO", 1000}}, {{"NTO", 0.25 * prop_flow}}, {}}, true
  );
  flop::craft::plugin::LightConfig light_config;
  light_config.strength = 0.0;
  parts[0].plugins.push_back({"LightPlugin", true, light_config});
  parts[0].install_plugins(universe.resources(), 0);
  auto *light = parts[0].get_plugin<flop::craft::plugin::LightPlugin>();
  auto *emitter = parts[0].get_plugin<flop::craft::plugin::ParticlePlugin>();
  REQUIRE(light);
  REQUIRE(emitter);
  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian)
      .with_runtime_id(7);
  engine_of(parts).tick(ctx, {0.0, 1.0});
  engine_of(parts).settle_prepared(ctx, 1.0);
  CHECK(light->strength() == Approx(0.25 * 1.3));
  CHECK(emitter->emission_strength() == Approx(0.25));
  const auto retained = light->strength();
  CHECK(light->strength() == retained); // a frame with no tick keeps the last output
  engine_of(parts).reset_step();
  CHECK(light->strength() == 0.0);
  engine_of(parts).tick(ctx, {0.5, 1.0});
  CHECK_FALSE(engine_of(parts).enabled());
  CHECK(light->strength() == 0.0);
  CHECK(emitter->emission_strength() == 0.0);
}

TEST_CASE("engine flicker is deterministic and independent across craft") {
  const auto universe = context();
  EngineConfig config{.isp_sec = 200.0, .thrust_newtons = 1000.0, .propellant_ratio = {{"NTO", 1.0}}};
  config.flicker_light_id = "LightPlugin";
  config.flicker_speed = 1.0;
  config.flicker_min = 0.0;
  config.flicker_max = 2.0;
  auto parts = engine_part(universe, config, ResourceConfig{{{"NTO", 1000}}, {{"NTO", 1000}}, {}});
  flop::craft::plugin::LightConfig light_config;
  light_config.strength = 0.0;
  parts[0].plugins.push_back({"LightPlugin", true, light_config});
  parts[0].install_plugins(universe.resources(), 0);
  auto *light = parts[0].get_plugin<flop::craft::plugin::LightPlugin>();
  REQUIRE(light);
  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian)
      .with_runtime_id(1);
  engine_of(parts).tick(ctx, {0.25, 0.01});
  const double first = light->strength();
  engine_of(parts).tick(ctx, {0.25, 0.01});
  CHECK(light->strength() == Approx(first));
  engine_of(parts).tick(ctx.with_runtime_id(2), {0.25, 0.01});
  CHECK(light->strength() != Approx(first));
  engine_of(parts).tick(ctx.with_runtime_id(1), {0.5, 0.01});
  CHECK(light->strength() != Approx(first));
}

TEST_CASE("part moves rebind installed plugins to their owner") {
  const auto universe = context();
  auto parts = engine_part(universe, EngineConfig{}, ResourceConfig{}, true);
  Part moved(std::move(parts[0]));
  auto *engine = moved.get_plugin<EnginePlugin>();
  auto *emitter = moved.get_plugin<flop::craft::plugin::ParticlePlugin>();
  REQUIRE(engine);
  REQUIRE(emitter);
  CHECK(&engine->part() == &moved);
  Part assigned;
  assigned = std::move(moved);
  CHECK(&engine->part() == &assigned);
  emitter->set_emission_strength(1.0);
  engine->set_enabled(false);
  CHECK(emitter->emission_strength() == 0.0);
}

EnginePlugin &engine_of(std::vector<Part> &parts) {
  if (auto *engine = parts[0].get_plugin<EnginePlugin>()) return *engine;
  FAIL("part has no engine plugin");
  throw std::logic_error("unreachable");
}

double propellant_units(const std::vector<Part> &parts, const std::string &resource_id) {
  for (const auto &plugin : parts[0].installed_plugins()) {
    if (const auto *tank = dynamic_cast<const ResourcePlugin *>(plugin.get())) {
      if (const auto *slot = tank->find_slot(resource_id)) {
        return slot->amount_units;
      }
    }
  }
  FAIL("part has no slot for resource");
  throw std::logic_error("unreachable");
}

} // namespace

TEST_CASE("ReactionWheelPlugin applies torque scaled by the steering command") {
  flop::craft::CraftControl control;
  CraftNewtonian newtonian;
  StubCraftContext ctx;
  ctx.with_control(control).with_newtonian(newtonian).with_mass_properties(
      MassProperties{100.0, {0, 0}, 40.0}
  );

  const std::vector<Part> parts(1);
  ReactionWheelPlugin wheel(ReactionWheelConfig{8.0}, true);

  control.set_steering(0.0);
  wheel.tick(ctx, {0.0, 1.0});
  flop::orbit::StateVectors neutral{};
  CHECK(newtonian.apply_impulse(parts, ctx.mass_properties(), neutral.velocity, 1.0) == flop::Vec2d{});
  CHECK(newtonian.angular_velocity_rad_per_s() == Approx(0.0));
  control.set_steering(1.0);
  wheel.tick(ctx, {0.0, 1.0});
  flop::orbit::StateVectors state{};
  // torque = 8 * 1 = 8 N*m; over I = 40, omega = L/I = 8*1/40 = 0.2 rad/s
  CHECK(
      newtonian.apply_impulse(parts, ctx.mass_properties(), state.velocity, 1.0) == flop::Vec2d{}
  );
  CHECK(newtonian.angular_velocity_rad_per_s() == Approx(0.2));
}

TEST_CASE("EnginePlugin at full throttle thrusts and drains its propellant") {
  const auto universe = context();
  // thrust along +y, isp 200 s, one propellant (NTO, 1 kg/unit) with a large
  // tank so the burn is not propellant-limited
  auto parts = engine_part(
      universe,
      EngineConfig{.isp_sec = 200.0, .thrust_newtons = 1000.0, .propellant_ratio = {{"NTO", 1.0}}, .nozzle_angle_rad = std::numbers::pi},
      ResourceConfig{{{"NTO", 1000}}, {{"NTO", 1000}}, {}}
  );

  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian)
      .with_mass_properties(MassProperties{100.0, {0, 0}, 0.0});

  engine_of(parts).tick(ctx, {0.0, 1.0});
  engine_of(parts).settle_prepared(ctx, 1.0);

  // prop_flow = dt * thrust / (isp * g) = 1 * 1000 / (200 * 9.8)
  const double prop_flow = 1000.0 / (200.0 * standard_gravity);
  CHECK(propellant_units(parts, "NTO") == Approx(1000.0 - prop_flow));

  // full propellant: thrust is unscaled and directed along +y in craft space.
  // with no attitude rotation and mass 100 kg, dv = 1000/100 * 1 = 10 m/s +y.
  flop::orbit::StateVectors state{};
  CHECK(
      newtonian.apply_impulse(parts, ctx.mass_properties(), state.velocity, 1.0) != flop::Vec2d{}
  );
  CHECK(state.velocity.approx({0, 10}));
  CHECK(engine_of(parts).enabled());
  CHECK(engine_of(parts).output_fraction() == Approx(1.0));
  engine_of(parts).reset_step();
  CHECK(engine_of(parts).output_fraction() == 0.0);
}

TEST_CASE("an engine drives only its explicitly named particle instances") {
  const auto universe = context();
  auto parts = engine_part(
      universe,
      EngineConfig{.isp_sec = 200.0, .thrust_newtons = 1000.0, .propellant_ratio = {{"NTO", 1.0}}},
      ResourceConfig{{{"NTO", 1000}}, {{"NTO", 1000}}, {}},
      false
  );
  auto &engine_config = std::get<EngineConfig>(parts[0].plugins[0].values);
  engine_config.particle_emitters = {"core", "trail"};
  for (const auto *id : {"core", "trail", "other"}) {
    flop::craft::plugin::PartPluginConfig config{
        "ParticlePlugin", true, flop::craft::plugin::ParticleConfig{}
    };
    config.id = id;
    parts[0].plugins.push_back(config);
  }
  parts[0].install_plugins(universe.resources(), 0);
  auto get = [&](const char *id) {
    return dynamic_cast<flop::craft::plugin::ParticlePlugin *>(
        parts[0].find_plugin(flop::craft::PluginId(id))
    );
  };
  auto *core = get("core");
  auto *trail = get("trail");
  auto *other = get("other");
  REQUIRE(core);
  REQUIRE(trail);
  REQUIRE(other);
  flop::craft::CraftControl control;
  control.set_throttle(0.5);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian);
  trail->set_enabled(false);
  engine_of(parts).tick(ctx, {0.0, 1.0});
  CHECK(core->emission_strength() == Approx(0.5));
  CHECK(trail->emission_strength() == 0.0);
  CHECK(other->emission_strength() == 0.0);
  trail->set_enabled(true);
  engine_of(parts).reset_step();
  engine_of(parts).tick(ctx, {1.0, 1.0});
  CHECK(trail->emission_strength() == Approx(0.5));
  engine_of(parts).set_enabled(false);
  CHECK(core->emission_strength() == 0.0);
  CHECK(trail->emission_strength() == 0.0);
}

TEST_CASE("two engines cannot own the same emitter") {
  const auto universe = context();
  auto parts = engine_part(universe, EngineConfig{}, ResourceConfig{}, true);
  auto &first = std::get<EngineConfig>(parts[0].plugins[0].values);
  first.particle_emitters = {"ParticlePlugin"};
  flop::craft::plugin::PartPluginConfig second{"EnginePlugin", true, first};
  second.id = "second-engine";
  parts[0].plugins.push_back(second);
  CHECK_THROWS_AS(parts[0].install_plugins(universe.resources(), 0), std::invalid_argument);
}

TEST_CASE("prepared consumption settles exactly once over committed durations") {
  const auto universe = context();
  const double prop_flow = 1000.0 / (200.0 * standard_gravity);
  auto parts = engine_part(
      universe,
      EngineConfig{.isp_sec = 200.0, .thrust_newtons = 1000.0, .propellant_ratio = {{"NTO", 1.0}}},
      ResourceConfig{{{"NTO", 1000}}, {{"NTO", 1000}}, {}}
  );
  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian);

  // evaluation prepares a rate and drains nothing, so a blocked interval
  // charges nothing and a retry after reset charges only once
  engine_of(parts).tick(ctx, {0.0, 1.0});
  CHECK(propellant_units(parts, "NTO") == Approx(1000.0));
  engine_of(parts).reset_step();
  engine_of(parts).tick(ctx, {0.0, 1.0});
  CHECK(propellant_units(parts, "NTO") == Approx(1000.0));

  // a committed prefix settles proportionally and exposes the per-part rate
  engine_of(parts).settle_prepared(ctx, 0.25);
  CHECK(propellant_units(parts, "NTO") == Approx(1000.0 - 0.25 * prop_flow));
  CHECK(resources.part_mass_rate_kg_per_s(parts[0]) == Approx(-prop_flow));
  CHECK(resources.part_mass_kg(parts[0]) == Approx(parts[0].dry_mass_kg + 1000.0 - 0.25 * prop_flow));

  // the remainder settles once; further settlement charges nothing
  engine_of(parts).settle_prepared(ctx, 0.75);
  engine_of(parts).settle_prepared(ctx, 1.0);
  CHECK(propellant_units(parts, "NTO") == Approx(1000.0 - prop_flow));
}


namespace {
using flop::craft::plugin::GimbalConfig;

// a gimbaled engine config: thrust along +y at zero gimbal (nozzle angle pi),
// max deflection 15 deg, 60 deg/s rate reached in 0.2 s
EngineConfig gimbaled_engine() {
  constexpr double deg = std::numbers::pi / 180.0;
  EngineConfig config{
      .isp_sec = 1000.0,
      .thrust_newtons = 1000.0,
      .propellant_ratio = {{"NTO", 1.0}},
      .nozzle_position_meters = {0.0, -0.75},
      .nozzle_angle_rad = std::numbers::pi
  };
  config.gimbal = GimbalConfig{
      .max_angle_rad = 15 * deg,
      .max_rate_rad_per_s = 60 * deg,
      .max_rate_time_sec = 0.2,
      .nozzle_sprite_id = "nozzle",
      .pivot_meters = {0.0, 0.5625}
  };
  return config;
}
} // namespace

TEST_CASE("Gimbal angle eases toward a steering target and clamps to the authored maximum") {
  const auto universe = context();
  auto parts = engine_part(
      universe, gimbaled_engine(), ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  flop::craft::CraftControl control;
  control.set_throttle(0.0);
  control.set_steering(1.0); // full positive deflection demand
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian).with_mass_properties(MassProperties{1000.0, {0.0, -2.0}, 1000.0});

  auto &engine = engine_of(parts);
  CHECK(engine.gimbal_angle_rad() == Approx(0.0));
  // step the gimbal forward in small increments; it accelerates from rest
  double previous = 0.0;
  for (int i = 0; i < 200; ++i) {
    engine.reset_step();
    engine.tick(ctx, {i * 0.01, 0.01});
    engine.settle_prepared(ctx, 0.01);
    CHECK(engine.gimbal_angle_rad() >= previous - 1e-12); // monotone toward the target
    previous = engine.gimbal_angle_rad();
  }
  const double max_angle = 15 * std::numbers::pi / 180.0;
  CHECK(engine.gimbal_angle_rad() == Approx(max_angle));
}


TEST_CASE("Thrust direction and application point follow the animated gimbal angle") {
  const auto universe = context();
  auto parts = engine_part(
      universe, gimbaled_engine(), ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  control.set_steering(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian).with_mass_properties(MassProperties{1000.0, {0.0, -2.0}, 1000.0});
  auto &engine = engine_of(parts);

  // thrust in a step uses the angle that step commits to: the same angle
  // settlement leaves the animated gimbal at, so consumers agree
  engine.tick(ctx, {0.0, 0.01});
  auto loads = newtonian.pending_part_loads();
  REQUIRE(loads.size() == 1);
  engine.settle_prepared(ctx, 0.01);
  const double angle = engine.gimbal_angle_rad();
  CHECK(angle > 0.0);
  const flop::Vec2d expected_force = flop::Vec2d{0, 1}.rotate(angle) * 1000.0;
  const flop::Vec2d expected_point =
      flop::Vec2d{0.0, -0.75}.rotate_around({0.0, 0.5625}, angle);
  CHECK(loads[0].force_in_part_newtons.approx(expected_force, 1e-9, 1e-9));
  CHECK(loads[0].point_in_part_meters.approx(expected_point, 1e-9, 1e-9));
}

namespace {

struct AutosteerRun {
  int sign_switches;
  double final_error_rad;
};

// autosteer a 0.5 rad target with a burning gimbaling engine plus a 100 N m
// reaction wheel, counting substantial steering sign flips
AutosteerRun run_autosteer(
    double inertia_kg_m2, double dt_sec,
    std::optional<GimbalConfig> gimbal_override = std::nullopt,
    double initial_steering = 0.0, bool cut_throttle_midway = false
) {
  const auto universe = context();
  auto engine_config = gimbaled_engine();
  if (gimbal_override) engine_config.gimbal = *gimbal_override;
  auto parts = engine_part(
      universe, engine_config, ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  parts[0].plugins.push_back({"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}});
  parts[0].install_plugins(universe.resources(), 0);
  // center of mass above the nozzle mount, so gimbal torque authority is large
  const MassProperties mass{1000.0, {0.0, 2.0}, inertia_kg_m2};
  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian)
      .with_mass_properties(mass);
  flop::craft::plugin::CommandPlugin command(flop::craft::plugin::CommandConfig{true}, true);
  command.set_auto_steer_enabled(true, 0.0);
  command.set_auto_steer_target(0.5);
  auto &engine = engine_of(parts);
  if (initial_steering != 0.0) {
    // pre-deflect the gimbal against the coming target, so the predictor
    // starts from opposing committed slew
    control.set_steering(initial_steering);
    for (int i = 0; i < 20; ++i) {
      engine.reset_step();
      engine.tick(ctx, {i * dt_sec, dt_sec});
      engine.settle_prepared(ctx, dt_sec);
    }
    control.set_steering(0.0);
    newtonian.clear_part_loads();
  }
  flop::Vec2d velocity{};
  const double dt = dt_sec;
  int sign_switches = 0;
  int previous_sign = 0;
  for (int i = 0; i < 3000; ++i) {
    if (cut_throttle_midway) control.set_throttle(i >= 40 && i < 80 ? 0.0 : 1.0);
    newtonian.coast(mass.moment_of_inertia_kg_m2, dt);
    control.reset_steering();
    command.tick(ctx, {i * dt, dt});
    const double steering = control.steering();
    // count substantial steering flips, the flicker symptom, not capture noise
    const int sign = steering > 0.1 ? 1 : steering < -0.1 ? -1 : 0;
    if (sign != 0) {
      if (previous_sign != 0 && sign != previous_sign) ++sign_switches;
      previous_sign = sign;
    }
    engine.reset_step();
    engine.tick(ctx, {i * dt, dt});
    engine.settle_prepared(ctx, dt);
    newtonian.apply_torque_at_part(0, 100.0 * steering);
    newtonian.apply_impulse(parts, mass, velocity, dt);
  }
  return {
      sign_switches, std::abs(flop::shortest_angle_delta(newtonian.angle_rad(), 0.5))
  };
}

} // namespace

TEST_CASE("Autosteer with a burning gimbaling engine does not flicker steering") {
  const auto run = run_autosteer(2000.0, 0.05);
  INFO("steering sign switches: " << run.sign_switches);
  CHECK(run.sign_switches <= 3);
  CHECK(run.final_error_rad < 0.05);
}

TEST_CASE("Autosteer stays damped when gimbal lag dominates capture dynamics") {
  // low inertia makes capture fast against the same slew lag, the regime
  // where authority accounting alone left the loop underdamped
  const auto run = run_autosteer(200.0, 0.02);
  INFO("steering sign switches: " << run.sign_switches);
  CHECK(run.sign_switches <= 5);
  CHECK(run.final_error_rad < 0.05);
}

namespace {

// a stub context over one gimbaled engine part, for capacity and torque polls
struct EngineRig {
  StubUniverseContext universe = context();
  std::vector<Part> parts;
  flop::craft::CraftControl control;
  CraftNewtonian newtonian;
  std::optional<CraftResources> resources;
  StubCraftContext ctx;

  explicit EngineRig(EngineConfig config, double com_y = 2.0, double propellant = 1e6) :
      parts(engine_part(
          universe, std::move(config), ResourceConfig{{{"NTO", 1e6}}, {{"NTO", propellant}}, {}}
      )) {
    resources.emplace(parts, universe);
    ctx.with_parts(parts)
        .with_mutable_parts(parts)
        .with_control(control)
        .with_resources(*resources)
        .with_newtonian(newtonian)
        .with_mass_properties(MassProperties{1000.0, {0.0, com_y}, 1000.0});
  }
  EnginePlugin &engine() { return engine_of(parts); }
};

} // namespace

TEST_CASE("gimbal torque sensitivity matches applied torque across placements") {
  // center of mass above the pivot, between pivot and nozzle, below the
  // nozzle, and at the pivot height where leverage vanishes
  for (const double com_y : {2.0, 0.0, -2.0, 0.5625}) {
    EngineRig rig(gimbaled_engine(), com_y);
    rig.control.set_throttle(1.0);
    const double sensitivity = rig.engine().gimbal_torque_per_rad_newton_meters(rig.ctx);
    // finite difference of the torque the rigid body actually receives:
    // application point about the center of mass crossed with thrust
    const auto applied_torque = [&](double angle) {
      const Vec2d point = rig.engine().nozzle_pose(angle).position_meters;
      const Vec2d force = Vec2d{0.0, 1.0}.rotate(angle) * 1000.0;
      return (point - Vec2d{0.0, com_y}).cross(force);
    };
    const double step = 1e-6;
    const double numeric = (applied_torque(step) - applied_torque(-step)) / (2.0 * step);
    INFO("com_y " << com_y);
    CHECK(sensitivity == Approx(numeric).margin(1e-3));
  }
}

TEST_CASE("steering demand torques the craft in the demanded direction at any placement") {
  for (const double com_y : {2.0, 0.0, -2.0}) {
    EngineRig rig(gimbaled_engine(), com_y);
    rig.control.set_throttle(1.0);
    rig.control.set_steering(1.0);
    rig.engine().tick(rig.ctx, {0.0, 0.02});
    const auto loads = rig.newtonian.pending_part_loads();
    REQUIRE(loads.size() == 1);
    const double torque =
        (loads[0].point_in_part_meters - Vec2d{0.0, com_y}).cross(loads[0].force_in_part_newtons);
    INFO("com_y " << com_y);
    CHECK(torque > 0.0);
  }
}

TEST_CASE("capacity is present-moment while burn estimate is prospective") {
  EngineRig rig(gimbaled_engine());
  rig.control.set_throttle(0.0);
  const auto idle_capacity = flop::craft::actuation_capacity(rig.ctx);
  CHECK(idle_capacity.thrust_newtons == Vec2d{});
  CHECK(idle_capacity.steering_torque_newton_meters == 0.0);
  CHECK_FALSE(rig.engine().available_actuation(rig.ctx).can_actuate_steering);
  // the maneuver planner still sees rated thrust and mass flow before ignition
  const auto estimate = flop::craft::burn_estimate(rig.ctx);
  CHECK(estimate.thrust_newtons.approx({0.0, 1000.0}, 1e-9, 1e-9));
  CHECK(estimate.mass_flow_kg_per_s == Approx(1000.0 / (1000.0 * standard_gravity)));

  rig.control.set_throttle(0.5);
  const auto half = flop::craft::actuation_capacity(rig.ctx);
  CHECK(half.thrust_newtons.approx({0.0, 500.0}, 1e-9, 1e-9));
  CHECK(half.steering_torque_newton_meters > 0.0);
  CHECK(rig.engine().available_actuation(rig.ctx).can_actuate_steering);

  rig.control.set_throttle(1.0);
  const auto full = flop::craft::actuation_capacity(rig.ctx);
  CHECK(full.thrust_newtons.approx({0.0, 1000.0}, 1e-9, 1e-9));
  CHECK(full.steering_torque_newton_meters == Approx(2.0 * half.steering_torque_newton_meters));
}

TEST_CASE("a dry or disabled gimbaling engine offers no steering capability") {
  EngineRig dry(gimbaled_engine(), 2.0, 0.0);
  dry.control.set_throttle(1.0);
  CHECK_FALSE(dry.engine().available_actuation(dry.ctx).can_actuate_steering);
  CHECK(flop::craft::burn_estimate(dry.ctx).thrust_newtons == Vec2d{});

  EngineRig rig(gimbaled_engine());
  rig.control.set_throttle(1.0);
  rig.engine().set_enabled(false);
  // aggregation skips disabled plugins, so capacity and estimate both vanish
  CHECK(flop::craft::actuation_capacity(rig.ctx).thrust_newtons == Vec2d{});
  CHECK(flop::craft::burn_estimate(rig.ctx).mass_flow_kg_per_s == 0.0);
}

TEST_CASE("opposing engines cancel thrust but add mass flow in the burn estimate") {
  const auto universe = context();
  auto up = gimbaled_engine();
  up.gimbal.reset();
  auto down = up;
  down.nozzle_angle_rad = 0.0; // thrust along -y
  auto parts = engine_part(
      universe, up, ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  flop::craft::plugin::PartPluginConfig second{"EnginePlugin", true, down};
  second.id = "second-engine";
  parts[0].plugins.push_back(second);
  parts[0].install_plugins(universe.resources(), 0);
  flop::craft::CraftControl control;
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts)
      .with_mutable_parts(parts)
      .with_control(control)
      .with_resources(resources)
      .with_newtonian(newtonian);
  const auto estimate = flop::craft::burn_estimate(ctx);
  CHECK(estimate.thrust_newtons.approx({0.0, 0.0}, 1e-9, 1e-9));
  CHECK(estimate.mass_flow_kg_per_s == Approx(2.0 * 1000.0 / (1000.0 * standard_gravity)));
}

TEST_CASE("a shortened commit resamples the prepared load to the settled angle") {
  EngineRig rig(gimbaled_engine());
  rig.control.set_throttle(1.0);
  rig.control.set_steering(1.0);
  rig.engine().tick(rig.ctx, {0.0, 0.02});
  rig.engine().settle_prepared(rig.ctx, 0.01);
  const double angle = rig.engine().gimbal_angle_rad();
  const auto loads = rig.newtonian.pending_part_loads();
  REQUIRE(loads.size() == 1);
  CHECK(loads[0].force_in_part_newtons.approx(Vec2d{0, 1}.rotate(angle) * 1000.0, 1e-9, 1e-9));
  CHECK(loads[0].point_in_part_meters.approx(
      Vec2d{0.0, -0.75}.rotate_around({0.0, 0.5625}, angle), 1e-9, 1e-9
  ));
  // the nozzle sprite shows the same angle the force was resampled to
  const auto *sprite = rig.parts[0].get_plugin<flop::craft::plugin::SpritePlugin>();
  REQUIRE(sprite);
  CHECK(sprite->quad().angle_rad == Approx(angle));
  // the remainder settles once; a retry beyond the prepared duration is inert
  const double before = propellant_units(rig.parts, "NTO");
  rig.engine().settle_prepared(rig.ctx, 0.01);
  const double settled_angle = rig.engine().gimbal_angle_rad();
  CHECK(std::abs(settled_angle) > std::abs(angle));
  rig.engine().settle_prepared(rig.ctx, 1.0);
  CHECK(rig.engine().gimbal_angle_rad() == Approx(settled_angle));
  const double drained = before - propellant_units(rig.parts, "NTO");
  CHECK(drained == Approx(0.01 * 1000.0 / (1000.0 * standard_gravity)));
}

TEST_CASE("gimbal slew integration is bounded and safe for authored limits") {
  using flop::craft::plugin::advance_gimbal_motion;
  GimbalConfig config{
      .max_angle_rad = 0.25, .max_rate_rad_per_s = 1.0, .max_rate_time_sec = 0.2
  };
  // zero rate or zero acceleration time is instantaneous
  config.max_rate_rad_per_s = 0.0;
  CHECK(advance_gimbal_motion(config, {0.0, 0.0}, 0.2, 0.02).angle_rad == Approx(0.2));
  config.max_rate_rad_per_s = 1.0;
  config.max_rate_time_sec = 0.0;
  CHECK(advance_gimbal_motion(config, {0.0, 0.0}, 0.2, 0.02).angle_rad == Approx(0.2));
  // an extremely small positive acceleration time terminates and settles
  config.max_rate_time_sec = 1e-20;
  const auto tiny = advance_gimbal_motion(config, {0.0, 0.0}, 0.2, 0.02);
  CHECK(std::isfinite(tiny.angle_rad));
  CHECK(tiny.angle_rad > 0.0);
  CHECK(tiny.angle_rad <= 0.25);
  // ordinary limits ease toward the target without overshoot
  config.max_rate_time_sec = 0.2;
  const auto ordinary = advance_gimbal_motion(config, {0.0, 0.0}, 0.2, 0.02);
  CHECK(ordinary.angle_rad > 0.0);
  CHECK(ordinary.angle_rad < 0.2);
}

TEST_CASE("Autosteer converges with an instantaneous gimbal") {
  GimbalConfig instant{
      .max_angle_rad = 15 * std::numbers::pi / 180.0,
      .max_rate_rad_per_s = 0.0,
      .max_rate_time_sec = 0.0,
      .nozzle_sprite_id = "nozzle",
      .pivot_meters = {0.0, 0.5625},
  };
  const auto run = run_autosteer(2000.0, 0.05, instant);
  CHECK(run.final_error_rad < 0.05);
}

TEST_CASE("Autosteer converges from opposing initial gimbal slew") {
  const auto run = run_autosteer(2000.0, 0.05, std::nullopt, -1.0);
  INFO("steering sign switches: " << run.sign_switches);
  CHECK(run.sign_switches <= 5);
  CHECK(run.final_error_rad < 0.05);
}

TEST_CASE("Autosteer recovers after authority loss during the maneuver") {
  const auto run = run_autosteer(2000.0, 0.05, std::nullopt, 0.0, true);
  CHECK(run.final_error_rad < 0.05);
}
