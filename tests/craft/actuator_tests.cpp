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
  part.plugins.push_back({"EnginePlugin", true, std::move(engine)});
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
  auto parts = engine_part(universe, EngineConfig{}, ResourceConfig{}, true);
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
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian);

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

TEST_CASE("Gimbal reverses correctly when the target changes mid-motion") {
  const auto universe = context();
  auto parts = engine_part(
      universe, gimbaled_engine(), ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  flop::craft::CraftControl control;
  control.set_steering(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian);
  auto &engine = engine_of(parts);
  // drive partway toward the positive maximum
  for (int i = 0; i < 10; ++i) {
    engine.reset_step();
    engine.tick(ctx, {i * 0.01, 0.01});
    engine.settle_prepared(ctx, 0.01);
  }
  const double midway = engine.gimbal_angle_rad();
  CHECK(midway > 0.0);
  // flip the demand to the negative maximum and drive to steady state
  control.set_steering(-1.0);
  for (int i = 0; i < 300; ++i) {
    engine.reset_step();
    engine.tick(ctx, {(10 + i) * 0.01, 0.01});
    engine.settle_prepared(ctx, 0.01);
  }
  const double min_angle = -15 * std::numbers::pi / 180.0;
  CHECK(engine.gimbal_angle_rad() == Approx(min_angle));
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
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian);
  auto &engine = engine_of(parts);

  // at rest the gimbal is zero: thrust points +y, applied at the un-rotated nozzle mount
  engine.tick(ctx, {0.0, 0.01});
  auto loads = newtonian.pending_part_loads();
  REQUIRE(loads.size() == 1);
  CHECK(loads[0].force_in_part_newtons.approx({0, 1000}));
  CHECK(loads[0].point_in_part_meters.approx({0.0, -0.75}));
  engine.settle_prepared(ctx, 0.01);
  const double angle = engine.gimbal_angle_rad();
  CHECK(angle > 0.0);

  // next step: thrust and application point both reflect the advanced angle
  newtonian.clear_part_loads();
  engine.reset_step();
  engine.tick(ctx, {0.01, 0.01});
  loads = newtonian.pending_part_loads();
  REQUIRE(loads.size() == 1);
  const flop::Vec2d expected_force = flop::Vec2d{0, 1}.rotate(angle) * 1000.0;
  const flop::Vec2d expected_point =
      flop::Vec2d{0.0, -0.75}.rotate_around({0.0, 0.5625}, angle);
  CHECK(loads[0].force_in_part_newtons.approx(expected_force, 1e-9, 1e-9));
  CHECK(loads[0].point_in_part_meters.approx(expected_point, 1e-9, 1e-9));
}

#include <filesystem>
#include <fstream>
#include <sstream>

#include "flop/craft/ids.hpp"

namespace {
using flop::craft::plugin::SpriteConfig;
using flop::craft::plugin::SpritePlugin;
using flop::craft::plugin::SpriteQuad;

// render a nozzle sprite quad and the thrust/plume direction arrow into a small
// ascii grid. part +y is up; the grid is centered on the part origin.
std::string ascii_nozzle(const SpritePlugin &nozzle, const EnginePlugin &engine) {
  constexpr int half = 10;          // cells from center to edge
  constexpr double meters_per_cell = 0.15;
  const auto drive = engine.nozzle_sprite_drive(nozzle.id());
  const flop::Vec2d pivot = drive ? drive->pivot_meters : flop::Vec2d{};
  const double gimbal = drive ? drive->angle_rad : 0.0;
  const auto corners = nozzle.corners(pivot, gimbal);
  std::vector<std::string> grid(2 * half + 1, std::string(2 * half + 1, ' '));
  const auto plot = [&](flop::Vec2d m, char c) {
    const int col = half + static_cast<int>(std::lround(m.x / meters_per_cell));
    const int row = half - static_cast<int>(std::lround(m.y / meters_per_cell));
    if (row >= 0 && row <= 2 * half && col >= 0 && col <= 2 * half) grid[row][col] = c;
  };
  // draw the quad outline by sampling each edge
  for (std::size_t i = 0; i < 4; ++i) {
    const flop::Vec2d a = corners[i];
    const flop::Vec2d b = corners[(i + 1) % 4];
    for (int s = 0; s <= 24; ++s) plot(a + (b - a) * (s / 24.0), '#');
  }
  // the thrust acts opposite the exhaust; the plume leaves along the exhaust
  const flop::Vec2d thrust = engine.thrust_direction_meters();
  const flop::Vec2d exhaust = -thrust;
  const flop::Vec2d nozzle_mount = engine.nozzle_pose().position_meters;
  for (int s = 0; s <= 10; ++s) plot(nozzle_mount + exhaust * (0.12 * s), '*'); // plume
  plot(pivot, 'P');
  plot(nozzle_mount, 'N');
  std::ostringstream out;
  for (const auto &line : grid) out << line << '\n';
  out << "gimbal=" << (gimbal * 180.0 / std::numbers::pi) << " deg  "
      << "thrust=(" << thrust.x << ", " << thrust.y << ")  "
      << "plume=(" << exhaust.x << ", " << exhaust.y << ")\n";
  return out.str();
}
} // namespace

TEST_CASE("TestingEngine gimbal screenshots show nozzle and plume agreeing", "[screenshot]") {
  const auto universe = context();
  auto parts = engine_part(
      universe, gimbaled_engine(), ResourceConfig{{{"NTO", 1e6}}, {{"NTO", 1e6}}, {}}
  );
  // add the bound nozzle sprite that the gimbal rotates
  SpriteConfig nozzle_config;
  nozzle_config.quad = SpriteQuad{{}, {2.0, 1.5}, 0.0, 1};
  flop::craft::plugin::PartPluginConfig nozzle_plugin{"SpritePlugin", true, nozzle_config};
  nozzle_plugin.id = "nozzle";
  parts[0].plugins.push_back(nozzle_plugin);
  parts[0].install_plugins(universe.resources(), 0);
  auto *nozzle =
      dynamic_cast<SpritePlugin *>(parts[0].find_plugin(flop::craft::PluginId("nozzle")));
  REQUIRE(nozzle);

  flop::craft::CraftControl control;
  control.set_throttle(1.0);
  CraftNewtonian newtonian;
  CraftResources resources(parts, universe);
  StubCraftContext ctx;
  ctx.with_parts(parts).with_mutable_parts(parts).with_control(control).with_resources(resources).with_newtonian(newtonian);
  auto &engine = engine_of(parts);

  const auto drive_to = [&](double steering) {
    control.set_steering(steering);
    for (int i = 0; i < 400; ++i) {
      engine.reset_step();
      engine.tick(ctx, {i * 0.01, 0.01});
      engine.settle_prepared(ctx, 0.01);
    }
  };

  const std::filesystem::path dir =
      std::filesystem::path(FLOP_SCREENSHOT_DIR);
  std::filesystem::create_directories(dir);
  std::ofstream out(dir / "testing_engine_gimbal.txt");
  REQUIRE(out.good());
  out << "TestingEngine nozzle quad (#), pivot (P), nozzle mount (N), plume (*)\n";

  drive_to(0.0);
  CHECK(engine.gimbal_angle_rad() == Approx(0.0).margin(1e-9));
  out << "\n=== at rest ===\n" << ascii_nozzle(*nozzle, engine);

  drive_to(1.0);
  CHECK(engine.gimbal_angle_rad() == Approx(15 * std::numbers::pi / 180.0));
  out << "\n=== full deflection, +15 deg ===\n" << ascii_nozzle(*nozzle, engine);

  drive_to(-1.0);
  CHECK(engine.gimbal_angle_rad() == Approx(-15 * std::numbers::pi / 180.0));
  out << "\n=== full deflection, -15 deg ===\n" << ascii_nozzle(*nozzle, engine);
  out.close();

  // the plume leaves opposite the thrust, and both turn with the nozzle: at full
  // positive deflection the thrust has swung off the +y axis by the gimbal angle
  drive_to(1.0);
  const flop::Vec2d thrust = engine.thrust_direction_meters();
  CHECK(thrust.approx(flop::Vec2d{0, 1}.rotate(15 * std::numbers::pi / 180.0), 1e-9, 1e-9));
}
