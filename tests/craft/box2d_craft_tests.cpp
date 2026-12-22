#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/physics_neighborhood.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/universe.hpp"

#include "fixtures/weld-v1.hpp"
#include "support/orbital_scene.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::craft::Craft;
using flop::physics::PartColliders;
using flop::physics::PhysicsNeighborhood;
using flop::physics::WeldSeparation;
using flop::world::CommandRouter;
using flop::world::CraftId;
using flop::world::LocalPhysicsPolicy;
using flop::world::Universe;

constexpr float DT_SEC = 1.0f / 60.0f;
constexpr int SUBSTEPS = flop::test::weld_v1::substeps;
constexpr int STEPS = 180;
const PartColliders BOX_COLLIDER{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
constexpr auto WELD = flop::test::weld_v1::settings;

void enable_self_anchored_physics(
    Universe &universe,
    CraftId id,
    std::span<const PartColliders> colliders,
    const flop::world::RecenterThresholds &thresholds,
    LocalPhysicsPolicy policy
) {
  UniversePhysicsAccess::enable(universe, id, id, colliders, WELD, thresholds, SUBSTEPS, policy);
}

Craft &add_stack(Universe &universe, Vec2d offset_meters = {}) {
  auto config = flop::test::powered_stack(std::to_string(universe.craft_count()) + "-");
  config.orbit->state.position += offset_meters;
  config.initial_attitude.angular_momentum_kg_m2_per_s = 0;
  const auto id = universe.add_craft(std::move(config), flop::test::stack_types());
  return *static_cast<flop::world::CraftAccess &>(universe).mutable_craft(id);
}

struct OrbitalCraftFixture {
  Universe universe{flop::test::orbital_system()};
  Craft &craft = add_stack(universe);
  const std::vector<PartColliders> colliders = craft.part_colliders();
  const CraftId id = static_cast<CraftId>(craft.runtime_id());
  PhysicsNeighborhood physics{
      universe.orbital_origins(),
      flop::physics::coasting_frame(universe.orbital_origins(), craft.orbit_state())
  };

  OrbitalCraftFixture() { physics.add_craft(craft, craft.orbit_state(), colliders, WELD); }
};

struct AssemblySample {
  double mass_kg{};
  Vec2d center_of_mass_meters;
  Vec2d momentum_kg_m_per_s;
  double angular_momentum_kg_m2_per_s{};
};

AssemblySample sample_assembly(const PhysicsNeighborhood &physics, CraftId id) {
  AssemblySample sample;
  const auto states = physics.part_states(id);
  for (std::size_t index = 0; index < states.size(); ++index) {
    const auto &state = states[index];
    REQUIRE(flop::is_finite(state.pose.position_meters));
    REQUIRE(std::isfinite(state.pose.angle_rad));
    REQUIRE(flop::is_finite(state.velocity_m_per_s));
    REQUIRE(std::isfinite(state.angular_velocity_rad_per_s));

    const double mass_kg = physics.part_mass_kg(id, index);
    sample.mass_kg += mass_kg;
    sample.center_of_mass_meters += mass_kg * state.pose.position_meters;
    const Vec2d momentum = mass_kg * state.velocity_m_per_s;
    sample.momentum_kg_m_per_s += momentum;
    sample.angular_momentum_kg_m2_per_s +=
        state.pose.position_meters.cross(momentum) +
        physics.part_inertia_kg_m2(id, index) * state.angular_velocity_rad_per_s;
  }
  sample.center_of_mass_meters = sample.center_of_mass_meters / sample.mass_kg;
  return sample;
}

WeldSeparation peak_separation(const PhysicsNeighborhood &physics, CraftId id) {
  const auto welds = physics.weld_separations(id);
  REQUIRE(welds.size() == 2);
  WeldSeparation peak{};
  for (const auto &weld : welds) {
    REQUIRE(std::isfinite(weld.linear_meters));
    REQUIRE(std::isfinite(weld.angular_rad));
    peak.linear_meters = std::max(peak.linear_meters, weld.linear_meters);
    peak.angular_rad = std::max(peak.angular_rad, weld.angular_rad);
  }
  return peak;
}

} // namespace

TEST_CASE("The three-part craft coasts in Box2D without startup preload") {
  OrbitalCraftFixture fixture;
  auto &physics = fixture.physics;
  const auto id = fixture.id;
  const auto &origins = fixture.universe.orbital_origins();
  const auto &seed = fixture.craft.orbit_state();
  const auto root = origins.origin_id("Sun");

  CAPTURE(DT_SEC, SUBSTEPS, STEPS);
  const auto expected = fixture.craft.sample_parts(seed, physics.snapshot());
  const auto initial_states = physics.part_states(id);
  REQUIRE(initial_states.size() == 3);
  for (std::size_t index = 0; index < initial_states.size(); ++index) {
    const auto &state = initial_states[index];
    CHECK(state.pose.position_meters.approx(expected[index].pose.position_meters, 0, 1e-6));
    CHECK(state.pose.angle_rad == Approx(expected[index].pose.angle_rad).margin(1e-6));
    CHECK(state.velocity_m_per_s == Vec2d{});
    CHECK(state.angular_velocity_rad_per_s == 0);
  }

  const auto initial = sample_assembly(physics, id);
  CHECK(physics.part_mass_kg(id, 1) > fixture.craft.parts()[1].dry_mass_kg);
  CHECK(initial.mass_kg == Approx(fixture.craft.mass_properties().total_mass_kg));
  CHECK(initial.center_of_mass_meters.length() < 1e-6);
  CHECK(peak_separation(physics, id).linear_meters < 1e-6);
  CHECK(physics.snapshot().origin.origin_id == root);

  WeldSeparation peak{};
  double peak_speed_m_per_s{};
  for (int index = 0; index < STEPS; ++index) {
    physics.step(DT_SEC, SUBSTEPS);
    const auto current = peak_separation(physics, id);
    peak.linear_meters = std::max(peak.linear_meters, current.linear_meters);
    peak.angular_rad = std::max(peak.angular_rad, current.angular_rad);
    for (const auto &part : physics.part_states(id)) {
      peak_speed_m_per_s = std::max(peak_speed_m_per_s, part.velocity_m_per_s.length());
    }
  }

  const auto final = sample_assembly(physics, id);
  CHECK(peak.linear_meters < 1e-4);
  CHECK(peak.angular_rad < 1e-4);
  CHECK(peak_speed_m_per_s < 1e-4);
  CHECK((final.center_of_mass_meters - initial.center_of_mass_meters).length() < 1e-5);

  const double elapsed_sec = STEPS * static_cast<double>(DT_SEC);
  CHECK(physics.snapshot().origin.epoch == Approx(seed.epoch + elapsed_sec));
  const auto root_offset = origins.offset(seed.origin_id, root, seed.epoch);
  const Vec2d velocity_m_per_s = seed.state.velocity + root_offset.velocity;
  const auto absolute = physics.snapshot().from_local(
      origins, {final.center_of_mass_meters, final.momentum_kg_m_per_s / final.mass_kg}, root
  );
  CHECK(absolute.state.velocity.approx(velocity_m_per_s, 0, 1e-5));
  CHECK(absolute.state.position.approx(
      seed.state.position + root_offset.position + velocity_m_per_s * elapsed_sec, 0, 5e-3
  ));
}

TEST_CASE("A neighborhood preserves 550 m/s coasting motion") {
  // by default, Box2D imposes a 400 m/s linear velocity cap on bodies
  // PhysicsNeighborhood ups this cap to 2000 m/s
  Universe universe{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  auto seed = craft.orbit_state();
  const auto frame = flop::physics::coasting_frame(universe.orbital_origins(), seed);
  seed.state.velocity += Vec2d{550, 0};
  PhysicsNeighborhood physics{universe.orbital_origins(), frame};
  physics.add_craft(craft, seed, craft.part_colliders(), WELD);

  physics.step(DT_SEC, SUBSTEPS);
  const auto motion = physics.assembly_motion(id).center_of_mass;
  CHECK(motion.velocity.approx({550, 0}, 0, 0.001));
  CHECK(motion.position.approx({550 * DT_SEC, 0}, 0, 0.001));
}

TEST_CASE("A failed reseed preserves the live assembly until a valid replacement is ready") {
  OrbitalCraftFixture fixture;
  auto &physics = fixture.physics;
  const auto id = fixture.id;
  const auto &seed = fixture.craft.orbit_state();
  physics.apply_impulse_at_part_center(id, 0, {120, 0});
  const auto disturbed = physics.part_state(id, 0);
  REQUIRE(disturbed.velocity_m_per_s.x > 0);

  auto invalid = fixture.colliders;
  invalid.back().polygons.clear();
  CHECK_THROWS_AS(physics.reseed(fixture.craft, seed, invalid, WELD), std::invalid_argument);
  CHECK(physics.part_state(id, 0).velocity_m_per_s == disturbed.velocity_m_per_s);
  CHECK(physics.weld_separations(id).size() == 2);
  CHECK(physics.snapshot().origin.epoch == seed.epoch);

  physics.reseed(fixture.craft, seed, fixture.colliders, WELD);
  CHECK(physics.part_state(id, 0).velocity_m_per_s == Vec2d{});
  physics.step(DT_SEC, SUBSTEPS);
  CHECK(peak_separation(physics, id).linear_meters < 1e-6);
  CHECK(physics.snapshot().origin.epoch == Approx(seed.epoch + DT_SEC));
}

TEST_CASE("The three-part craft's Box2D welds settle after a transverse disturbance") {
  OrbitalCraftFixture fixture;
  auto &physics = fixture.physics;
  const auto id = fixture.id;
  constexpr double IMPULSE_NEWTON_SEC = flop::test::weld_v1::impulse_newton_sec;
  const auto states = physics.part_states(id);
  const auto pod_to_tank = states[0].pose.position_meters - states[1].pose.position_meters;
  const auto tank_to_engine = states[1].pose.position_meters - states[2].pose.position_meters;
  const double ratio = pod_to_tank.length() / tank_to_engine.length();

  // bend the assembly with a balanced set of impulses
  const Vec2d transverse = Vec2d{IMPULSE_NEWTON_SEC, 0}.rotate(states[0].pose.angle_rad);
  physics.apply_impulse_at_part_center(id, 0, transverse);
  physics.apply_impulse_at_part_center(id, 1, -transverse * (1.0 + ratio));
  physics.apply_impulse_at_part_center(id, 2, transverse * ratio);
  const auto initial = sample_assembly(physics, id);

  CAPTURE(DT_SEC, SUBSTEPS, STEPS, IMPULSE_NEWTON_SEC);
  const auto peak_before = peak_separation(physics, id);
  WeldSeparation peak = peak_before;
  double momentum_error_kg_m_per_s{};
  for (int index = 0; index < STEPS; ++index) {
    physics.step(DT_SEC, SUBSTEPS);
    const auto current = peak_separation(physics, id);
    peak.linear_meters = std::max(peak.linear_meters, current.linear_meters);
    peak.angular_rad = std::max(peak.angular_rad, current.angular_rad);
    const auto sample = sample_assembly(physics, id);
    momentum_error_kg_m_per_s = std::max(
        momentum_error_kg_m_per_s,
        (sample.momentum_kg_m_per_s - initial.momentum_kg_m_per_s).length()
    );
  }

  const auto settled = peak_separation(physics, id);
  CHECK(peak.linear_meters > peak_before.linear_meters + 1e-4);
  CHECK(peak.angular_rad > peak_before.angular_rad + 1e-4);
  CHECK(peak.linear_meters < 0.1);
  CHECK(peak.angular_rad < 0.15);
  CHECK(settled.linear_meters < peak.linear_meters * 0.1);
  CHECK(settled.angular_rad < peak.angular_rad * 0.1);
  CHECK(momentum_error_kg_m_per_s < 1e-4 * IMPULSE_NEWTON_SEC);
}

namespace {

flop::physics::AssemblyStep coasting_input(const Craft &craft) {
  flop::physics::AssemblyStep input;
  input.loads = craft.newtonian().pending_part_loads();
  input.accelerations_m_per_s2.resize(craft.parts().size());
  for (const auto &part : craft.parts()) {
    input.part_masses_kg.push_back(craft.resources().part_mass_kg(part));
  }
  return input;
}

void step_with_actuators(Craft &craft, PhysicsNeighborhood &physics) {
  const auto &seed = craft.orbit_state();
  const flop::craft::plugin::StepState actuation{
      physics.snapshot().origin.epoch,
      DT_SEC,
      seed.origin_id,
      seed.state,
      false,
      flop::orbit::orbital_orientation(seed.state),
  };

  // run the existing plugin phases without advancing the rails model
  for (auto &part : craft.mutable_parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      plugin->reset_step();
    }
  }
  craft.control().reset_steering();
  using flop::craft::plugin::TickPhase;
  for (const auto phase : {TickPhase::control, TickPhase::actuation}) {
    for (auto &part : craft.mutable_parts()) {
      part.step_phase(craft, actuation, phase);
    }
  }

  for (auto &part : craft.mutable_parts())
    for (const auto &plugin : part.installed_plugins()) plugin->settle_prepared(craft, DT_SEC);

  auto &newtonian = craft.newtonian();
  const auto id = static_cast<CraftId>(craft.runtime_id());
  physics.step({{id, coasting_input(craft)}}, DT_SEC, SUBSTEPS);
  newtonian.clear_part_loads();
}

} // namespace

TEST_CASE(
    "Box2D consumes engine loads from a craft away from the frame anchor and command target"
) {
  Universe universe{flop::test::orbital_system()};
  auto &anchor = add_stack(universe);
  const Vec2d displacement_meters{24, -12};
  auto &craft = add_stack(universe, displacement_meters);
  const auto anchor_id = static_cast<CraftId>(anchor.runtime_id());
  const auto anchor_session = universe.open_control(anchor_id);
  REQUIRE(anchor_session);
  universe.control(*anchor_session)->submit(flop::world::SetThrottle{0.25});
  (void)universe.step(flop::world::StepRequest::service).commands;
  REQUIRE(anchor.control().throttle() == 0.25);

  const auto &origins = universe.orbital_origins();
  const auto id = static_cast<CraftId>(craft.runtime_id());
  PhysicsNeighborhood physics{
      origins, flop::physics::coasting_frame(origins, anchor.orbit_state())
  };
  physics.add_craft(craft, craft.orbit_state(), craft.part_colliders(), WELD);
  const auto initial = sample_assembly(physics, id);
  CHECK(initial.center_of_mass_meters.approx(displacement_meters, 0, 3e-6));
  REQUIRE_THROWS_AS(
      physics.step({{anchor_id, coasting_input(anchor)}}, DT_SEC, SUBSTEPS), std::invalid_argument
  );

  constexpr std::size_t TANK = 1;
  constexpr std::size_t ENGINE = 2;
  const auto *engine = craft.parts()[ENGINE].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto &config = engine->config();
  const double initial_tank_mass_kg = physics.part_mass_kg(id, TANK);
  const double engine_angle_rad = physics.part_states(id)[ENGINE].pose.angle_rad;
  const Vec2d impulse =
      config.thrust_direction.rotate(engine_angle_rad) * (config.thrust_newtons * DT_SEC);

  craft.control().set_throttle(1);
  step_with_actuators(craft, physics);

  const auto powered = sample_assembly(physics, id);
  CHECK((powered.momentum_kg_m_per_s - initial.momentum_kg_m_per_s).approx(impulse, 1e-5, 0.01));
  const double spent_kg = config.thrust_newtons * DT_SEC / (config.isp_sec * 9.8);
  CHECK(physics.part_mass_kg(id, TANK) == Approx(initial_tank_mass_kg - spent_kg).margin(1e-3));
  CHECK(
      physics.part_mass_kg(id, TANK) ==
      Approx(craft.resources().part_mass_kg(craft.parts()[TANK])).margin(1e-3)
  );
  CHECK(
      physics.snapshot().origin_offset_velocity_m_per_s.approx(anchor.orbit_state().state.velocity)
  );
  CHECK(craft.newtonian().pending_part_loads().empty());

  craft.control().set_throttle(0);
  step_with_actuators(craft, physics);
  const auto coasting = sample_assembly(physics, id);
  CHECK(coasting.momentum_kg_m_per_s.approx(powered.momentum_kg_m_per_s, 1e-5, 0.01));
  CHECK(coasting.mass_kg == powered.mass_kg);
}

TEST_CASE("Box2D applies part-local forces and torques to the addressed bodies") {
  OrbitalCraftFixture fixture;
  auto &craft = fixture.craft;
  auto &physics = fixture.physics;
  const auto id = fixture.id;
  const auto initial = sample_assembly(physics, id);
  const auto states = physics.part_states(id);

  SECTION("an off-center load produces force and torque") {
    constexpr std::size_t ENGINE = 2;
    const Vec2d local_point_meters{0, 0.6};
    const Vec2d local_force_newtons{4000, 0};
    const auto &pose = states[ENGINE].pose;
    const Vec2d point_meters = pose.position_meters + local_point_meters.rotate(pose.angle_rad);
    const Vec2d impulse = local_force_newtons.rotate(pose.angle_rad) * DT_SEC;
    craft.newtonian().apply_force_at_part(ENGINE, local_point_meters, local_force_newtons);

    step_with_actuators(craft, physics);
    const auto result = sample_assembly(physics, id);
    CHECK((result.momentum_kg_m_per_s - initial.momentum_kg_m_per_s).approx(impulse, 1e-5, 0.01));
    CHECK(
        result.angular_momentum_kg_m2_per_s ==
        Approx(initial.angular_momentum_kg_m2_per_s + point_meters.cross(impulse)).margin(0.1)
    );
    CHECK(craft.newtonian().pending_part_loads().empty());
  }

  SECTION("manual steering applies the installed wheel torque to the command pod") {
    constexpr std::size_t POD = 0;
    constexpr std::size_t ENGINE = 2;
    const auto *wheel = craft.parts()[POD].get_plugin<flop::craft::plugin::ReactionWheelPlugin>();
    REQUIRE(wheel);
    craft.control().set_steering(1);

    step_with_actuators(craft, physics);
    const auto result = sample_assembly(physics, id);
    const auto solved = physics.part_states(id);
    CHECK(solved[POD].angular_velocity_rad_per_s > solved[ENGINE].angular_velocity_rad_per_s);
    CHECK(result.momentum_kg_m_per_s.approx(initial.momentum_kg_m_per_s, 0, 0.01));
    // the unmodeled rotor carries the opposite angular impulse
    const double rotor_momentum = -wheel->config().torque_newton_meters * DT_SEC;
    CHECK(
        result.angular_momentum_kg_m2_per_s + rotor_momentum ==
        Approx(initial.angular_momentum_kg_m2_per_s).margin(0.1)
    );
    CHECK(craft.newtonian().pending_part_loads().empty());
  }
}

TEST_CASE("A shared solver validates the whole batch before applying any craft loads") {
  OrbitalCraftFixture fixture;
  auto &world = fixture.physics;
  const auto a = fixture.id;
  auto &other = add_stack(fixture.universe, {24, 0});
  const auto b = static_cast<CraftId>(other.runtime_id());
  world.add_craft(other, other.orbit_state(), fixture.colliders, WELD);
  REQUIRE_THROWS_AS(
      world.add_craft(other, other.orbit_state(), fixture.colliders, WELD), std::invalid_argument
  );
  const double mass = world.part_mass_kg(a, 0);
  const auto start_ut = world.snapshot().origin.epoch;
  fixture.craft.newtonian().apply_force_at_part(0, {}, {1000, 0});
  flop::physics::AssemblySteps inputs;
  inputs[a] = coasting_input(fixture.craft);
  inputs[a].part_masses_kg[0] = mass * 2;
  REQUIRE_THROWS_AS(world.step(inputs, DT_SEC, SUBSTEPS), std::invalid_argument);
  inputs[b] = coasting_input(other);
  inputs[b].part_masses_kg.back() = -1;
  REQUIRE_THROWS_AS(world.step(inputs, DT_SEC, SUBSTEPS), std::invalid_argument);
  CHECK(world.part_mass_kg(a, 0) == mass);
  CHECK(world.snapshot().origin.epoch == start_ut);
  world.step(DT_SEC, SUBSTEPS);
  CHECK(world.assembly_motion(a).center_of_mass.velocity.length() < 1e-6);
  CHECK(world.assembly_motion(b).center_of_mass.velocity.length() < 1e-6);
}

TEST_CASE("Reseeding and removing a neighbor preserves the other assembly and its welds") {
  OrbitalCraftFixture fixture;
  auto &world = fixture.physics;
  auto &other = add_stack(fixture.universe, {24, 0});
  const auto b = static_cast<CraftId>(other.runtime_id());
  world.add_craft(other, other.orbit_state(), fixture.colliders, WELD);
  world.apply_impulse_at_part_center(b, 0, {60, 0});
  world.apply_impulse_at_part_center(fixture.id, 0, {-60, 0});
  const auto velocity = world.part_state(b, 0).velocity_m_per_s;
  REQUIRE(velocity.x > 0);
  world.reseed(fixture.craft, fixture.craft.orbit_state(), fixture.colliders, WELD);
  CHECK(world.part_state(fixture.id, 0).velocity_m_per_s == Vec2d{});
  CHECK(world.part_state(b, 0).velocity_m_per_s == velocity);
  world.remove_craft(fixture.id);
  CHECK_FALSE(world.contains(fixture.id));
  CHECK_THROWS_AS(world.part_state(fixture.id, 0), std::out_of_range);
  REQUIRE(world.contains(b));
  CHECK(world.weld_separations(b).size() == 2);
  world.step(DT_SEC, SUBSTEPS);
  CHECK(sample_assembly(world, b).momentum_kg_m_per_s.approx({60, 0}, 0, 0.001));
}

TEST_CASE("A neighbor can join and leave at committed UT without interrupting a powered anchor") {
  Universe universe{flop::test::orbital_system()};
  auto &anchor = add_stack(universe);
  const auto &neighbor = add_stack(universe, {16, 0});
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(neighbor.runtime_id());
  const auto colliders = anchor.part_colliders();
  const auto policy = LocalPhysicsPolicy::event_driven;
  enable_self_anchored_physics(universe, a, colliders, {100, 10}, policy);
  const auto *world = UniversePhysicsAccess::neighborhood(universe);
  anchor.control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::authoritative(universe, a));
  REQUIRE_THROWS_AS(
      UniversePhysicsAccess::add(universe, b, {}, WELD, policy), std::invalid_argument
  );
  CHECK_FALSE(world->contains(b));
  for (int pass = 0; pass < 2; ++pass) {
    const auto before = world->part_state(a, 0);
    const auto center = universe.sample_live_craft(b).value();
    UniversePhysicsAccess::add(universe, b, colliders, WELD, policy);
    REQUIRE(world->contains(b));
    CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, b));
    CHECK(world->part_state(a, 0).velocity_m_per_s == before.velocity_m_per_s);
    const auto expected = world->snapshot().to_local(
        universe.orbital_origins(), {center.ut_sec, center.state, center.output_origin_id}
    );
    CHECK(world->assembly_motion(b).center_of_mass.approx(expected, 0, 3e-6));
    const double mass = world->part_mass_kg(a, 1);
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    CHECK(world->part_mass_kg(a, 1) < mass);
    CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, a));
    REQUIRE(UniversePhysicsAccess::return_to_rails(universe, b));
    REQUIRE(UniversePhysicsAccess::neighborhood(universe) == world);
    CHECK_FALSE(world->contains(b));
    CHECK(UniversePhysicsAccess::authoritative(universe, a));
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
}

TEST_CASE("New passive neighbors remain in the same world when returning from rails warp") {
  auto scene = flop::test::orbital_scene(true);
  auto &universe = *scene.universe;
  universe.submit(flop::world::StepWarp{5});
  CHECK_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  REQUIRE(universe.warp().warp == 50);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe));
  const auto near_id = static_cast<CraftId>(add_stack(universe, {5, 0}).runtime_id());
  const auto far_id = static_cast<CraftId>(add_stack(universe, {500, 0}).runtime_id());
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1).blocked);
  const auto *before = UniversePhysicsAccess::neighborhood(universe, near_id);
  REQUIRE(before);
  universe.submit(flop::world::CancelWarp{});
  const auto restored = universe.step(flop::world::StepRequest::service);
  CHECK_FALSE(restored.blocked);
  CHECK_FALSE(restored.advanced);
  CHECK(std::ranges::none_of(restored.facts, [](const auto &fact) {
    return std::holds_alternative<flop::world::PhysicsStop>(fact);
  }));
  REQUIRE(universe.warp().warp == 1);
  const auto *world = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(world == before);
  CHECK(world->contains(near_id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(world->contains(scene.craft.front()));
  CHECK(world->contains(near_id));
  CHECK_FALSE(world->contains(far_id));
}

TEST_CASE("A distant encounter preserves a neighborhood with mandatory physics") {
  auto config = flop::test::orbital_system();
  config.physics.enabled = true;
  Universe universe{std::move(config)};
  auto &anchor = add_stack(universe);
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(add_stack(universe, {6, 0}).runtime_id());
  anchor.control().set_throttle(1);
  REQUIRE_FALSE(universe.step(flop::world::StepRequest::service).blocked);
  const auto *original = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(original);
  REQUIRE(original->contains(b));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::authoritative(universe, a));

  const auto before = original->part_state(a, 1);
  const auto distant = static_cast<CraftId>(add_stack(universe, {100000, 0}).runtime_id());
  const auto companion = static_cast<CraftId>(add_stack(universe, {100006, 0}).runtime_id());
  const auto now = universe.ut_sec();
  const auto check = universe.step(flop::world::StepRequest::service);
  REQUIRE_FALSE(check.blocked);
  CHECK(std::ranges::none_of(check.facts, [](const auto &fact) {
    return std::holds_alternative<flop::world::PhysicsStop>(fact);
  }));
  CHECK(universe.ut_sec() == now);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe) == original);
  CHECK(UniversePhysicsAccess::authoritative(universe, a));
  CHECK(original->contains(b));
  CHECK_FALSE(original->contains(distant));
  CHECK_FALSE(original->contains(companion));
  const auto *encounter = UniversePhysicsAccess::neighborhood(universe, distant);
  REQUIRE(encounter);
  CHECK(encounter->contains(companion));
  CHECK(original->part_state(a, 1).pose.position_meters == before.pose.position_meters);
  CHECK(original->part_state(a, 1).velocity_m_per_s == before.velocity_m_per_s);
}

TEST_CASE("A shared contact promotes both participants and leaves a third craft on rails") {
  Universe universe{flop::test::orbital_system()};
  const auto add_box = [&](double x, double vx) {
    return universe.add_craft(
        {
            .name = "Contact fixture",
            .orbit =
                flop::craft::CraftOrbitState{
                    "Hamswell", {{-1775017.64 + x, 2763005.56}, {-4632.60 + vx, -2535.24}}, 0
                },
            .initial_attitude = {},
            .parts = {{.type_id = "box", .id = "box", .name = "Box", .position_meters = {}}},
        },
        {{"box", "Box", 100, false, {}, {}, BOX_COLLIDER}}
    );
  };
  const auto a = add_box(0, 0);
  const auto b = add_box(2.08, -2);
  const auto c = add_box(12, 0);
  const auto coast = universe.craft(c).orbit_state();
  const std::vector boxes{BOX_COLLIDER};
  const auto policy = LocalPhysicsPolicy::event_driven;
  enable_self_anchored_physics(universe, a, boxes, {100, 10}, policy);
  UniversePhysicsAccess::add(universe, b, boxes, WELD, policy);
  UniversePhysicsAccess::add(universe, c, boxes, WELD, policy);
  const auto &world = *UniversePhysicsAccess::neighborhood(universe);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, a));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, b));
  for (int i = 0; i < 5 && !world.had_contact_impulse(a); ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  REQUIRE(world.had_contact_impulse(a));
  CHECK(world.had_contact_impulse(b));
  CHECK_FALSE(world.had_contact_impulse(c));
  CHECK(UniversePhysicsAccess::authoritative(universe, a));
  CHECK(UniversePhysicsAccess::authoritative(universe, b));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, c));
  CHECK(universe.craft(c).orbit_state() == coast);
  const auto va = world.assembly_motion(a).center_of_mass.velocity;
  const auto vb = world.assembly_motion(b).center_of_mass.velocity;
  CHECK(va.x < -0.5);
  CHECK(vb.x > -1.5);
  CHECK((va + vb).approx({-2, 0}, 0, 1e-4));
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, a));
  REQUIRE(UniversePhysicsAccess::return_to_rails(universe, c));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe) == &world);
  CHECK_FALSE(world.contains(c));
  CHECK(world.contains(a));
  CHECK(world.contains(b));
}

TEST_CASE("Shared physics advances each engine once and rebases all assemblies together") {
  Universe shared{flop::test::orbital_system()};
  Universe reference{flop::test::orbital_system()};
  auto &anchor = add_stack(shared);
  auto &neighbor = add_stack(shared, {10, 0});
  auto &solo = add_stack(reference, {10, 0});
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(neighbor.runtime_id());
  const auto s = static_cast<CraftId>(solo.runtime_id());
  const auto colliders = anchor.part_colliders();
  enable_self_anchored_physics(shared, a, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  UniversePhysicsAccess::add(shared, b, colliders, WELD, LocalPhysicsPolicy::event_driven);
  enable_self_anchored_physics(reference, s, colliders, {1e6, 1e6}, LocalPhysicsPolicy::manual);
  const auto &world = *UniversePhysicsAccess::neighborhood(shared);
  const double initial_mass = world.part_mass_kg(a, 1);
  anchor.control().set_throttle(1);
  neighbor.control().set_throttle(0.5);
  solo.control().set_throttle(0.5);
  for (int i = 0; i < 3; ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(shared, DT_SEC).blocked);
    REQUIRE_FALSE(UniverseTickAccess::tick(reference, DT_SEC).blocked);
    CHECK(shared.ut_sec() == reference.ut_sec());
    CHECK(world.snapshot().origin.epoch == shared.ut_sec());
    REQUIRE(UniversePhysicsAccess::authoritative(shared, b));
    CHECK(world.assembly_motion(a).center_of_mass.velocity.length() < 2e-6);
    CHECK(
        shared.sample_live_craft(b)->state.approx(reference.sample_live_craft(s)->state, 0, 3e-5)
    );
    const auto parts = shared.sample_craft_parts(b, world.snapshot());
    const auto expected = reference.sample_craft_parts(s, world.snapshot());
    REQUIRE(parts.size() == expected.size());
    for (std::size_t j = 0; j < parts.size(); ++j) {
      CHECK(parts[j].pose.position_meters.approx(expected[j].pose.position_meters, 0, 3e-5));
      CHECK(parts[j].velocity_m_per_s.approx(expected[j].velocity_m_per_s, 0, 3e-5));
    }
    CHECK(neighbor.newtonian().pending_part_loads().empty());
    CHECK(anchor.newtonian().pending_part_loads().empty());
  }
  const double fuel_a = initial_mass - world.part_mass_kg(a, 1);
  const double fuel_b = initial_mass - world.part_mass_kg(b, 1);
  CHECK(fuel_b > 0);
  CHECK(fuel_a == Approx(2 * fuel_b).margin(0.002));
  CHECK(
      world.part_mass_kg(b, 1) == UniversePhysicsAccess::neighborhood(reference)->part_mass_kg(s, 1)
  );
  anchor.control().set_throttle(0);
  neighbor.control().set_throttle(0);
  const auto before_a = shared.sample_live_craft(a)->state;
  const auto before_b = shared.sample_live_craft(b)->state;
  REQUIRE(UniversePhysicsAccess::return_to_rails_for_warp(shared));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(shared));
  CHECK(shared.sample_live_craft(a)->state == before_a);
  CHECK(shared.sample_live_craft(b)->state == before_b);
}

TEST_CASE("Universe advances a local physics craft and its separate rails anchor") {
  Universe universe{flop::test::orbital_system()};
  auto &anchor = add_stack(universe);
  auto &craft = add_stack(universe, {100, -80});
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto anchor_id = static_cast<CraftId>(anchor.runtime_id());
  anchor.control().set_throttle(0.25);
  const auto anchor_session = universe.open_control(anchor_id);
  REQUIRE(anchor_session);
  universe.control(*anchor_session)->submit(flop::world::SetThrottle{0.0});
  UniversePhysicsAccess::enable(
      universe, id, anchor_id, craft.part_colliders(), WELD, {1e6, 1e6}, SUBSTEPS
  );
  const auto &physics = *UniversePhysicsAccess::neighborhood(universe);
  const auto initial_frame = physics.snapshot();
  const auto initial = sample_assembly(physics, id);

  SECTION("a zero tick applies commands and the first positive tick applies differential gravity") {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
    CHECK(anchor.control().throttle() == 0.0);
    CHECK(physics.snapshot().origin == initial_frame.origin);

    Vec2d expected_impulse;
    const auto states = physics.part_states(id);
    for (std::size_t index = 0; index < states.size(); ++index) {
      expected_impulse += physics.part_mass_kg(id, index) * DT_SEC *
                          universe.differential_acceleration_m_per_s2(
                              {initial_frame.origin, {}, initial_frame.origin.origin_id},
                              states[index].pose.position_meters
                          );
    }

    const auto rails_endpoint = anchor.state_at(DT_SEC);
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    const auto solved = sample_assembly(physics, id);
    const auto impulse = solved.momentum_kg_m_per_s - initial.momentum_kg_m_per_s;
    CHECK(expected_impulse.length() > 0.001);
    CHECK(impulse.approx(expected_impulse, 0.001, 0.0001));
    CHECK(universe.sample_live_craft(anchor_id)->state == rails_endpoint);
    CHECK(physics.snapshot().origin.epoch == universe.ut_sec());
    const auto published = universe.sample_live_craft(id).value();
    const auto local = physics.snapshot().to_local(
        universe.orbital_origins(), {published.ut_sec, published.state, published.output_origin_id}
    );
    CHECK(local.position.approx(solved.center_of_mass_meters, 0, 1e-7));
    CHECK(local.velocity.approx(solved.momentum_kg_m_per_s / solved.mass_kg, 0, 1e-10));
  }

  SECTION("a blocked rails preflight leaves the local solver and fuel untouched") {
    const auto largest = std::numeric_limits<double>::max();
    const auto &invalid = add_stack(universe, {largest, largest});
    const double tank_mass = physics.part_mass_kg(id, 1);
    craft.control().set_throttle(1);
    const auto result = UniverseTickAccess::tick(universe, DT_SEC);
    REQUIRE(result.blocked);
    CHECK(result.blocked->craft_id == static_cast<CraftId>(invalid.runtime_id()));
    CHECK(universe.ut_sec() == initial_frame.origin.epoch);
    CHECK(physics.snapshot().origin == initial_frame.origin);
    CHECK(physics.assembly_motion(id).center_of_mass.velocity == Vec2d{});
    CHECK(craft.resources().part_mass_kg(craft.parts()[1]) == Approx(tank_mass));
    CHECK(craft.newtonian().pending_part_loads().empty());
  }
}

TEST_CASE("Universe recenters a self-anchored Box2D craft after solving its loads") {
  Universe tight{flop::test::orbital_system()};
  Universe loose{flop::test::orbital_system()};
  auto &tight_craft = add_stack(tight);
  auto &loose_craft = add_stack(loose);
  const auto id = static_cast<CraftId>(tight_craft.runtime_id());

  enable_self_anchored_physics(
      tight, id, tight_craft.part_colliders(), {1e6, 0.001}, LocalPhysicsPolicy::manual
  );
  enable_self_anchored_physics(
      loose, id, loose_craft.part_colliders(), {1e6, 1e6}, LocalPhysicsPolicy::manual
  );
  const auto &recentered = *UniversePhysicsAccess::neighborhood(tight);
  const auto &control = *UniversePhysicsAccess::neighborhood(loose);
  constexpr std::size_t TANK = 1;
  constexpr std::size_t ENGINE = 2;
  const auto *engine = tight_craft.parts()[ENGINE].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto &config = engine->config();
  const double initial_tank_mass = recentered.part_mass_kg(id, TANK);
  const auto check_equivalence = [&] {
    const auto transform = flop::world::CoordTransform::between(
        tight.orbital_origins(), recentered.snapshot(), control.snapshot()
    );
    const auto parts = recentered.part_states(id);
    std::vector<Vec2d> velocity_errors;
    for (std::size_t index = 0; index < parts.size(); ++index) {
      const auto rebased = transform.transform_state(parts[index]);
      const auto expected = control.part_state(id, index);
      CHECK(rebased.pose.position_meters.approx(expected.pose.position_meters, 0, 3e-6));
      CHECK(rebased.pose.angle_rad == Approx(expected.pose.angle_rad).margin(2e-6));
      CHECK(
          rebased.angular_velocity_rad_per_s ==
          Approx(expected.angular_velocity_rad_per_s).margin(2e-6)
      );
      const auto error = rebased.velocity_m_per_s - expected.velocity_m_per_s;
      CHECK(error.length() < 3e-6);
      velocity_errors.push_back(error);
    }
    const auto solved = tight.sample_live_craft(id).value();
    const auto unrecentered = loose.sample_live_craft(id).value();
    CHECK(solved.state.approx(unrecentered.state, 0, 3e-6));
    return velocity_errors;
  };

  for (auto *craft : {&tight_craft, &loose_craft}) {
    craft->control().set_throttle(1);
    craft->newtonian().apply_torque_at_part(0, 400);
  }
  REQUIRE_FALSE(UniverseTickAccess::tick(tight, DT_SEC).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(loose, DT_SEC).blocked);
  CHECK(tight.sample_live_craft(id)->state == recentered.snapshot().origin.state);
  CHECK(recentered.assembly_motion(id).center_of_mass.velocity.length() < 2e-6);
  CHECK(control.assembly_motion(id).center_of_mass.velocity.length() > 0.001);
  CHECK(tight_craft.newtonian().pending_part_loads().empty());
  const double spent_kg = config.thrust_newtons * DT_SEC / (config.isp_sec * 9.8);
  CHECK(recentered.part_mass_kg(id, TANK) == Approx(initial_tank_mass - spent_kg).margin(1e-3));
  CHECK(tight_craft.newtonian().angular_velocity_rad_per_s() != 0);
  const auto initial_errors = check_equivalence();

  tight_craft.control().set_throttle(0);
  loose_craft.control().set_throttle(0);
  REQUIRE_FALSE(UniverseTickAccess::tick(tight, DT_SEC).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(loose, DT_SEC).blocked);
  const auto next_errors = check_equivalence();
  for (std::size_t index = 0; index < next_errors.size(); ++index) {
    // The engines are off. Compare each body's momentum change through the first
    // post-rebase solve, including the weld impulse and the common gravity load.
    const double impulse_difference =
        recentered.part_mass_kg(id, index) * (next_errors[index] - initial_errors[index]).length();
    CAPTURE(index, impulse_difference);
    CHECK(impulse_difference < 0.01);
  }
}

TEST_CASE("A physics event promotes the shadow without burning fuel twice") {
  Universe universe{flop::test::orbital_system()};
  Universe reference{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  auto &control = add_stack(reference);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  REQUIRE(id == static_cast<CraftId>(control.runtime_id()));
  const auto colliders = craft.part_colliders();
  enable_self_anchored_physics(
      universe, id, colliders, {100, 10}, LocalPhysicsPolicy::event_driven
  );
  enable_self_anchored_physics(reference, id, colliders, {100, 10}, LocalPhysicsPolicy::manual);

  const auto *shadow = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(shadow);
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  const auto *engine = craft.parts()[2].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const double fuel_mass_before = craft.resources().part_mass_kg(craft.parts()[1]);
  const double expected_draw =
      DT_SEC * engine->config().thrust_newtons / (engine->config().isp_sec * 9.8);
  craft.control().set_throttle(1.0);
  control.control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(reference, DT_SEC).blocked);

  CHECK(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(UniversePhysicsAccess::neighborhood(universe) == shadow);
  CHECK(universe.sample_live_craft(id)->state == reference.sample_live_craft(id)->state);
  CHECK(craft.newtonian().pending_part_loads().empty());
  CHECK(
      fuel_mass_before - craft.resources().part_mass_kg(craft.parts()[1]) ==
      Approx(expected_draw).margin(1e-8)
  );

  craft.control().set_throttle(0.0);
  CHECK(UniversePhysicsAccess::authoritative(universe, id));
  for (int step = 0; step < STEPS && UniversePhysicsAccess::authoritative(universe, id); ++step) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(UniversePhysicsAccess::neighborhood(universe) == shadow);
  CHECK(shadow->snapshot().origin.epoch == universe.ut_sec());
  const auto seed = craft.orbit_state();
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(craft.orbit_state() == seed);
}

TEST_CASE("A drifting physics shadow is reseeded from the authoritative rails state") {
  Universe universe{flop::test::orbital_system()};
  const auto id = universe.add_craft(
      {
          .name = "Fast spinner",
          .orbit =
              flop::craft::CraftOrbitState{
                  "Hamswell",
                  {{-1775017.64, 2763005.56}, {-4632.60, -2535.24}},
                  0,
              },
          .initial_attitude = {0, 10000},
          .parts = {{.type_id = "box", .id = "box", .name = "Box", .position_meters = {}}},
      },
      {{"box", "Box", 100, false, {}, {}, BOX_COLLIDER}}
  );
  const std::vector colliders{BOX_COLLIDER};
  enable_self_anchored_physics(
      universe, id, colliders, {100, 10}, LocalPhysicsPolicy::event_driven
  );
  const auto *shadow = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(shadow);
  const auto &craft = universe.craft(id);
  const auto seed = craft.orbit_state();
  const auto expected = craft.state_at(DT_SEC);
  PhysicsNeighborhood uncorrected(universe.orbital_origins(), shadow->snapshot());
  uncorrected.add_craft(craft, seed, colliders, WELD);
  uncorrected.step(DT_SEC, SUBSTEPS);

  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(UniversePhysicsAccess::neighborhood(universe) == shadow);
  CHECK(craft.orbit_state() == seed);
  CHECK(universe.sample_live_craft(id)->state == expected);
  CHECK(shadow->snapshot().origin.epoch == universe.ut_sec());
  const auto rails_part = universe.sample_craft_parts(id, shadow->snapshot()).front();
  CHECK(rails_part.pose.angle_rad == craft.newtonian().angle_rad());
  const auto shadow_part = shadow->part_state(id, 0);
  CHECK(
      std::abs(
          flop::shortest_angle_delta(
              uncorrected.part_state(id, 0).pose.angle_rad, rails_part.pose.angle_rad
          )
      ) > 0.001
  );
  CHECK(
      flop::shortest_angle_delta(shadow_part.pose.angle_rad, rails_part.pose.angle_rad) ==
      Approx(0).margin(1e-6)
  );
  CHECK(
      shadow_part.angular_velocity_rad_per_s ==
      Approx(rails_part.angular_velocity_rad_per_s).margin(1e-4)
  );
}

TEST_CASE("Reimport preserves a burning flexed assembly at committed UT") {
  Universe universe{flop::test::orbital_system()};
  Universe reference{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  auto &reference_craft = add_stack(reference);
  const auto id = static_cast<CraftId>(craft.runtime_id());

  double velocity_threshold = 1e6;
  SECTION("coasting frame") {}
  SECTION("same-tick rebase") {
    velocity_threshold = 0.001;
  }
  for (auto *scene : {&universe, &reference}) {
    auto &stack = scene == &universe ? craft : reference_craft;
    enable_self_anchored_physics(
        *scene, id, stack.part_colliders(), {1e6, velocity_threshold}, LocalPhysicsPolicy::manual
    );
    stack.control().set_throttle(1);
    stack.newtonian().apply_torque_at_part(0, 4000);
    REQUIRE_FALSE(UniverseTickAccess::tick(*scene, DT_SEC).blocked);
  }

  const auto &physics = *UniversePhysicsAccess::neighborhood(universe);
  const auto &baseline = *UniversePhysicsAccess::neighborhood(reference);
  const auto epoch = universe.ut_sec();
  const auto original = physics.part_states(id);
  const auto before = sample_assembly(physics, id);
  const auto welds_before = peak_separation(physics, id);
  REQUIRE(welds_before.angular_rad > 1e-4);
  REQUIRE(std::abs(original.front().angular_velocity_rad_per_s) > 0.01);
  if (velocity_threshold < 1) {
    CHECK(physics.assembly_motion(id).center_of_mass.velocity.length() < 2e-6);
  }

  UniversePhysicsAccess::reimport_assembly(universe, id);

  REQUIRE(universe.ut_sec() == epoch);
  REQUIRE(universe.craft_count() == 1);
  REQUIRE(UniversePhysicsAccess::authoritative(universe, id));
  const auto rebuilt = physics.part_states(id);
  REQUIRE(rebuilt.size() == original.size());
  double position_delta{};
  double angle_delta{};
  double velocity_delta{};
  double spin_delta{};
  for (std::size_t index = 0; index < original.size(); ++index) {
    const auto &old = original[index];
    const auto &now = rebuilt[index];
    position_delta =
        std::max(position_delta, (now.pose.position_meters - old.pose.position_meters).length());
    angle_delta = std::max(
        angle_delta, std::abs(flop::shortest_angle_delta(old.pose.angle_rad, now.pose.angle_rad))
    );
    velocity_delta =
        std::max(velocity_delta, (now.velocity_m_per_s - old.velocity_m_per_s).length());
    spin_delta = std::max(
        spin_delta, std::abs(now.angular_velocity_rad_per_s - old.angular_velocity_rad_per_s)
    );
  }
  const auto after = sample_assembly(physics, id);
  const auto angular_momentum = [](const AssemblySample &sample) {
    return sample.angular_momentum_kg_m2_per_s -
           sample.center_of_mass_meters.cross(sample.momentum_kg_m_per_s);
  };
  const double momentum_delta = (after.momentum_kg_m_per_s - before.momentum_kg_m_per_s).length();
  const double angular_momentum_delta =
      std::abs(angular_momentum(after) - angular_momentum(before));
  CAPTURE(
      position_delta,
      angle_delta,
      velocity_delta,
      spin_delta,
      momentum_delta,
      angular_momentum_delta
  );
  // Same-frame floats round-trip exactly except for converting the solver rotation via radians.
  CHECK(position_delta == 0);
  CHECK(angle_delta < 5e-7);
  CHECK(velocity_delta == 0);
  CHECK(spin_delta == 0);
  CHECK(momentum_delta == 0);
  CHECK(angular_momentum_delta == 0);
  CHECK(after.mass_kg == before.mass_kg);
  const auto welds_after = peak_separation(physics, id);
  CHECK(welds_after.linear_meters == Approx(welds_before.linear_meters).margin(2e-6));
  CHECK(welds_after.angular_rad == Approx(welds_before.angular_rad).margin(2e-6));

  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(reference, DT_SEC).blocked);
  const auto imported_forces = physics.weld_constraint_forces(id);
  const auto baseline_forces = baseline.weld_constraint_forces(id);
  REQUIRE(imported_forces.size() == 2);
  REQUIRE(baseline_forces.size() == imported_forces.size());
  const auto transform = flop::world::CoordTransform::between(
      universe.orbital_origins(), physics.snapshot(), baseline.snapshot()
  );
  double first_step_pose_delta{};
  double substep_impulse_delta{};
  for (std::size_t index = 0; index < rebuilt.size(); ++index) {
    const auto part = transform.transform_state(physics.part_state(id, index));
    first_step_pose_delta = std::max(
        first_step_pose_delta,
        (part.pose.position_meters - baseline.part_state(id, index).pose.position_meters).length()
    );
  }
  for (std::size_t index = 0; index < imported_forces.size(); ++index) {
    substep_impulse_delta = std::max(
        substep_impulse_delta,
        (imported_forces[index] - baseline_forces[index]).length() * DT_SEC / SUBSTEPS
    );
  }
  // Observe the solver transient without making it an admission or acceptance condition.
  CAPTURE(first_step_pose_delta, substep_impulse_delta);
  CHECK(std::isfinite(first_step_pose_delta));
  CHECK(std::isfinite(substep_impulse_delta));
}

TEST_CASE("Whole-craft transfer keeps the attached session and its controls") {
  using namespace flop::world;
  Universe universe{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto session_id = universe.open_control(id).value();
  auto *const session = universe.control(session_id);
  REQUIRE(session);
  const auto *const pod = craft.find_auto_steer_command();
  REQUIRE(pod);
  constexpr auto maneuver = flop::craft::AutoSteerMode::maneuver;
  session->submit(ToggleAutoSteer{});
  session->submit(SelectAutoSteerHold{maneuver, 0});
  session->submit(SetManeuverGuidance{Vec2d{1, 0}});
  session->submit(SetThrottle{0.4});
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
  const auto target = pod->auto_steer_target_rad();
  REQUIRE(std::abs(target) > 1);
  session->hold({.throttle_delta = 0.05, .steering = 0.25});
  const auto check_identity = [&](double throttle) {
    CHECK(universe.craft_count() == 1);
    CHECK(&universe.craft(id) == &craft);
    CHECK(craft.find_auto_steer_command() == pod);
    CHECK(universe.session_for_craft(id) == session_id);
    REQUIRE(universe.control(session_id) == session);
    CHECK(session->craft() == id);
    CHECK(session->attached());
    CHECK(session->held().throttle_delta == 0.05);
    CHECK(session->held().steering == 0.25);
    CHECK(craft.control().throttle() == throttle);
    CHECK(pod->auto_steer_enabled());
    CHECK(pod->auto_steer_mode() == maneuver);
    CHECK(pod->auto_steer_target_rad() == target);
  };

  const auto epoch = universe.ut_sec();
  enable_self_anchored_physics(
      universe, id, craft.part_colliders(), {100, 10}, LocalPhysicsPolicy::manual
  );
  REQUIRE(UniversePhysicsAccess::authoritative(universe, id));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe)->contains(id));
  check_identity(0.4);
  UniversePhysicsAccess::reimport_assembly(universe, id);
  check_identity(0.4);

  // The regime handoff can be exercised without changing gameplay warp admission policy.
  REQUIRE(UniversePhysicsAccess::return_to_rails_for_warp(universe));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
  CHECK(universe.ut_sec() == epoch);
  check_identity(0.4);

  // The same attached session still delivers commands and applies its held input on rails.
  session->submit(SetThrottle{0.2});
  const auto step = universe.step();
  REQUIRE_FALSE(step.blocked);
  CHECK(universe.ut_sec() > epoch);
  check_identity(0.25);
  CHECK(craft.control().manual_steering() == 0.25);
}

TEST_CASE("A settled Box2D craft returns to rails at the committed tick on request") {
  Universe universe{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto colliders = craft.part_colliders();
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));
  const auto &origins = universe.orbital_origins();
  const auto admission_frame = flop::physics::coasting_frame(origins, craft.orbit_state());
  const auto initial_parts = universe.sample_craft_parts(id, admission_frame);
  enable_self_anchored_physics(universe, id, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  const auto &admitted = *UniversePhysicsAccess::neighborhood(universe);
  const auto check_continuity = [&](std::span<const flop::world::CoordState> expected,
                                    std::span<const flop::world::CoordState> actual,
                                    double position_tol,
                                    double angle_tol,
                                    double velocity_tol,
                                    double spin_tol,
                                    double momentum_tol,
                                    double angular_tol) {
    REQUIRE(actual.size() == expected.size());
    const auto mass = craft.mass_properties();
    // Sample both representations in the same frame, with the same installed part masses.
    double position_delta{}, angle_delta{}, velocity_delta{}, spin_delta{};
    Vec2d expected_center, actual_center, linear_delta;
    double expected_angular{}, actual_angular{};
    const auto inertias = craft.part_specific_inertias_m2();
    for (std::size_t index = 0; index < actual.size(); ++index) {
      const auto &old = expected[index];
      const auto &now = actual[index];
      const double part_mass = craft.resources().part_mass_kg(craft.parts()[index]);
      const auto position = now.pose.position_meters - old.pose.position_meters;
      const auto velocity = now.velocity_m_per_s - old.velocity_m_per_s;
      const auto spin = now.angular_velocity_rad_per_s - old.angular_velocity_rad_per_s;
      position_delta = std::max(position_delta, position.length());
      velocity_delta = std::max(velocity_delta, velocity.length());
      spin_delta = std::max(spin_delta, std::abs(spin));
      angle_delta = std::max(
          angle_delta, std::abs(flop::shortest_angle_delta(old.pose.angle_rad, now.pose.angle_rad))
      );
      linear_delta += part_mass * velocity;
      expected_center += part_mass * old.pose.position_meters;
      actual_center += part_mass * now.pose.position_meters;
    }
    expected_center = expected_center / mass.total_mass_kg;
    actual_center = actual_center / mass.total_mass_kg;
    for (std::size_t index = 0; index < actual.size(); ++index) {
      const auto &old = expected[index];
      const auto &now = actual[index];
      const double part_mass = craft.resources().part_mass_kg(craft.parts()[index]);
      expected_angular +=
          part_mass * ((old.pose.position_meters - expected_center).cross(old.velocity_m_per_s) +
                       inertias[index] * old.angular_velocity_rad_per_s);
      actual_angular +=
          part_mass * ((now.pose.position_meters - actual_center).cross(now.velocity_m_per_s) +
                       inertias[index] * now.angular_velocity_rad_per_s);
    }
    const double momentum_delta = linear_delta.length();
    const double angular_delta = std::abs(actual_angular - expected_angular);
    CAPTURE(position_delta, angle_delta, velocity_delta, spin_delta, momentum_delta, angular_delta);
    CHECK(position_delta < position_tol);
    CHECK(angle_delta < angle_tol);
    CHECK(velocity_delta < velocity_tol);
    CHECK(spin_delta < spin_tol);
    CHECK(momentum_delta < momentum_tol);
    CHECK(angular_delta < angular_tol);
  };
  {
    INFO("rails admission");
    check_continuity(initial_parts, admitted.part_states(id), 2e-6, 5e-7, 2e-6, 2e-6, 1e-3, 1e-3);
  }
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, CraftId::invalid));
  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));

  craft.control().set_throttle(1);
  craft.newtonian().apply_torque_at_part(0, 400);
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  craft.control().set_throttle(0);
  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));
  for (int index = 0; index < STEPS; ++index) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }

  const auto *physics = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(physics);
  const auto frame = physics->snapshot();
  const auto solved_parts = physics->part_states(id);
  const auto motion = physics->assembly_motion(id);
  const auto solved = universe.sample_live_craft(id).value();
  const auto heading = craft.newtonian().angle_rad();
  REQUIRE(solved.ut_sec == universe.ut_sec());
  REQUIRE(std::abs(motion.angular_momentum_kg_m2_per_s) > 1);
  const auto rigid_parts =
      craft.sample_parts({solved.ut_sec, solved.state, solved.output_origin_id}, frame);
  const auto check_parts = [&](const std::vector<flop::world::CoordState> &parts) {
    REQUIRE(parts.size() == solved_parts.size());
    for (std::size_t index = 0; index < parts.size(); ++index) {
      CAPTURE(index);
      const auto &part = parts[index];
      const auto &expected = solved_parts[index];
      CHECK(part.pose.position_meters.approx(expected.pose.position_meters, 0, 2e-4));
      CHECK(
          std::abs(flop::shortest_angle_delta(part.pose.angle_rad, expected.pose.angle_rad)) < 2e-4
      );
      CHECK(part.velocity_m_per_s.approx(expected.velocity_m_per_s, 0, 0.002));
      CHECK(
          part.angular_velocity_rad_per_s ==
          Approx(expected.angular_velocity_rad_per_s).margin(0.002)
      );
    }
  };
  check_parts(rigid_parts);

  REQUIRE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  REQUIRE(UniversePhysicsAccess::return_to_rails(universe, id));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe));
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));
  const auto rails = universe.sample_live_craft(id).value();
  CHECK(rails.ut_sec == solved.ut_sec);
  CHECK(rails.output_origin_id == solved.output_origin_id);
  CHECK(rails.state == solved.state);
  CHECK(craft.newtonian().angle_rad() == heading);
  CHECK(
      craft.newtonian().angular_momentum_kg_m2_per_s() ==
      Approx(motion.angular_momentum_kg_m2_per_s)
  );

  const auto released_parts = universe.sample_craft_parts(id, frame);
  {
    INFO("release projection onto rigid rails motion");
    check_continuity(solved_parts, released_parts, 2e-4, 2e-4, 0.002, 0.002, 1e-3, 1e-2);
  }

  enable_self_anchored_physics(universe, id, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  const auto &restored = *UniversePhysicsAccess::neighborhood(universe);
  const auto transform =
      flop::world::CoordTransform::between(universe.orbital_origins(), restored.snapshot(), frame);
  auto round_trip = restored.part_states(id);
  for (auto &part : round_trip)
    part = transform.transform_state(part);
  check_parts(round_trip);
  {
    INFO("same-UT re-entry from released rails motion");
    check_continuity(released_parts, round_trip, 2e-6, 5e-7, 2e-6, 2e-6, 1e-3, 1e-3);
  }

  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  for (int index = 0; index < 20; ++index) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    if (index < 15) CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  }
  REQUIRE(UniversePhysicsAccess::can_return_to_rails(universe, id));

  // Commands at committed UT can make a settled craft ineligible immediately.
  craft.control().set_throttle(1);
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));
  craft.control().set_throttle(0);
  craft.newtonian().apply_torque_at_part(0, 1);
  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
  CHECK_FALSE(UniversePhysicsAccess::can_return_to_rails(universe, id));
  for (int index = 0; index < 20; ++index) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  REQUIRE(UniversePhysicsAccess::return_to_rails(universe, id));
  const auto coast = craft.state_at(universe.ut_sec() + DT_SEC);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(universe.sample_live_craft(id)->state == coast);
}

TEST_CASE("Flight visibility follows the camera across local physics and rails") {
  using namespace flop;
  Universe universe{flop::test::orbital_system()};
  const auto &anchor = add_stack(universe);
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(add_stack(universe, {12, 0}).runtime_id());
  const auto c = static_cast<CraftId>(add_stack(universe, {1000, 0}).runtime_id());
  const auto colliders = anchor.part_colliders();
  enable_self_anchored_physics(universe, a, colliders, {100, 10}, LocalPhysicsPolicy::manual);
  UniversePhysicsAccess::install_geometry(universe, b, colliders);
  UniversePhysicsAccess::install_geometry(universe, c, colliders);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::authoritative(universe, a));
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe)->contains(b));
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe)->contains(c));

  view::camera::State camera{a};
  camera.lens_span_meters = 24;
  const view::FlightBuildInputs context{
      universe, a, {{"Sun", "white", {}, {}, {}}, {"Hamswell", "white", {}, {}, {}}}
  };
  const auto nearby = view::build_flight(camera, context);
  CHECK(std::ranges::count(nearby.sprites, a, &view::SpriteDraw::craft) == 3);
  CHECK(std::ranges::count(nearby.sprites, b, &view::SpriteDraw::craft) == 3);
  CHECK(std::ranges::count(nearby.sprites, c, &view::SpriteDraw::craft) == 0);

  camera.focus_on(c);
  const auto distant = view::build_flight(camera, context);
  REQUIRE(distant.sprites.size() == 3);
  CHECK(std::ranges::count(distant.sprites, c, &view::SpriteDraw::craft) == 3);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe)->contains(c));

  const double radius = world::interaction_radius_meters(universe.craft(c), colliders);
  const auto check_zoom = [&] {
    REQUIRE(universe.craft_interaction_radius_meters(c) == radius);
    camera.lens_span_meters = 720 * radius / 1.01;
    CHECK(view::build_flight(camera, context).sprites.size() == 9);
    camera.lens_span_meters = 720 * radius / 0.99;
    CHECK(view::build_flight(camera, context).sprites.empty());
    const auto map = view::build_map_view({universe, a, camera, context.viewport, {}});
    CHECK(map.draw.craft_symbols.size() == 3);
  };
  check_zoom();
  REQUIRE(UniversePhysicsAccess::return_to_rails_for_warp(universe));
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe));
  check_zoom();
}

TEST_CASE("Flight sprites and mounted lights follow committed Box2D part poses") {
  using namespace flop;
  Universe universe{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  enable_self_anchored_physics(
      universe, id, craft.part_colliders(), {1e6, 0.001}, LocalPhysicsPolicy::manual
  );
  const auto &physics = *UniversePhysicsAccess::neighborhood(universe);
  constexpr std::size_t POD = 0;
  auto *light = craft.mutable_parts()[POD].get_plugin<craft::plugin::LightPlugin>();
  REQUIRE(light);
  light->set_enabled(true);
  craft.newtonian().apply_torque_at_part(POD, 40000);
  craft.control().set_throttle(1);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);

  view::camera::State camera{id};
  camera.position_meters = {0.4, -0.6};
  camera.orientation_rad = 0.3;
  const view::FlightBuildInputs context{
      universe, id, {{"Sun", "white", {}, {}, {}}, {"Hamswell", "white", {}, {}, {}}}
  };
  const auto sample = universe.sample_live_craft(id).value();
  const orbit::OrbitState center{sample.ut_sec, sample.state, sample.output_origin_id};
  const world::CoordFrameSnapshot camera_frame{
      .origin = center,
      .origin_offset_meters = camera.position_meters,
  };
  const auto transform =
      world::CoordTransform::between(universe.orbital_origins(), physics.snapshot(), camera_frame);
  auto solved = physics.part_states(id);
  for (auto &state : solved)
    state = transform.transform_state(state);
  const auto rigid = craft.sample_parts(center, camera_frame);
  CHECK((solved.back().pose.position_meters - rigid.back().pose.position_meters).length() > 1e-4);

  const auto projection = camera.projection(context.viewport);
  const auto check_draw = [&](const std::vector<world::CoordState> &states) {
    const auto draw = flop::view::build_flight(camera, context);
    CHECK(draw.ut_sec == universe.ut_sec());
    REQUIRE(draw.sprites.size() == states.size());
    for (std::size_t index = 0; index < states.size(); ++index) {
      const auto &sprite = draw.sprites[index];
      const auto &pose = states[index].pose;
      CHECK(sprite.part == craft.parts()[index].part_id());
      CHECK(sprite.camera_relative_meters.approx(pose.position_meters, 0, 1e-9));
      CHECK(sprite.angle_rad == Approx(pose.angle_rad - camera.orientation_rad));
      const auto pixels = projection.project(pose.position_meters);
      CHECK(sprite.center_pixels.x == Approx(pixels.x).margin(1e-4));
      CHECK(sprite.center_pixels.y == Approx(pixels.y).margin(1e-4));
    }
    const auto mounted = std::ranges::find(draw.lights, light->id(), &view::LightDraw::plugin);
    REQUIRE(mounted != draw.lights.end());
    const auto &pod = states[POD].pose;
    const auto position =
        pod.position_meters + light->config().light_position_meters.rotate(pod.angle_rad);
    CHECK(mounted->camera_relative_meters.approx(position, 0, 1e-9));
  };
  check_draw(solved);
  CHECK_FALSE(UniversePhysicsAccess::return_to_rails(universe, id));

  craft.control().set_throttle(0);
  // Remove the spin from the rendering disturbance before settling for handoff.
  craft.newtonian().apply_torque_at_part(POD, -40000);
  for (int index = 0; index < STEPS; ++index) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  REQUIRE(UniversePhysicsAccess::return_to_rails(universe, id));
  const auto rails = universe.sample_live_craft(id).value();
  const orbit::OrbitState rails_center{rails.ut_sec, rails.state, rails.output_origin_id};
  check_draw(craft.sample_parts(
      rails_center, {.origin = rails_center, .origin_offset_meters = camera.position_meters}
  ));
}

TEST_CASE("A touching assembly cannot hand off to rails even when motion is settled") {
  using namespace flop;
  Universe universe{flop::test::orbital_system()};
  bool touching = false;
  auto policy = LocalPhysicsPolicy::manual;
  SECTION("with a contact impulse while running in shadow") {
    policy = LocalPhysicsPolicy::event_driven;
    touching = true;
  }
  SECTION("with touching colliders") {
    touching = true;
  }
  SECTION("with clearance between colliders") {
    touching = false;
  }

  // Tiny overlap stays within the pose tolerance and isolates the contact check.
  const double spacing = policy == LocalPhysicsPolicy::event_driven ? 1.9
                         : touching                                 ? 1.9999
                                                                    : 2.05;
  const auto id = universe.add_craft(
      {
          .name = "Contact fixture",
          .orbit =
              craft::CraftOrbitState{
                  "Hamswell",
                  {{-1775017.64, 2763005.56}, {-4632.60, -2535.24}},
                  0,
              },
          .initial_attitude = {},
          .parts =
              {
                  {.type_id = "box", .id = "a", .name = "A", .position_meters = {}},
                  {.type_id = "box", .id = "b", .name = "B", .position_meters = {spacing, 0}},
              },
      },
      {{"box", "Box", 100, false, {}, {}, BOX_COLLIDER}}
  );
  const std::vector colliders{BOX_COLLIDER, BOX_COLLIDER};
  enable_self_anchored_physics(universe, id, colliders, {100, 10}, policy);
  if (policy == LocalPhysicsPolicy::event_driven) {
    CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, id));
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    CHECK(UniversePhysicsAccess::neighborhood(universe)->had_contact_impulse(id));
    CHECK(UniversePhysicsAccess::authoritative(universe, id));
    return;
  }
  for (int index = 0; index < 30; ++index) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  REQUIRE(UniversePhysicsAccess::neighborhood(universe));
  CHECK(UniversePhysicsAccess::neighborhood(universe)->has_touching_contacts(id) == touching);
  CHECK(UniversePhysicsAccess::can_return_to_rails(universe, id) == !touching);
  CHECK(UniversePhysicsAccess::return_to_rails(universe, id) == !touching);
}

TEST_CASE("Craft effect frame survives independent physics and rails handoffs") {
  using namespace flop;
  Universe universe{flop::test::orbital_system()};
  auto &craft = add_stack(universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto frame = universe.effect_frame(id);
  REQUIRE(frame.lock());
  craft.control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  auto batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE_FALSE(batches[1].particles->particles().empty());
  const auto trail_particle = batches[1].particles->particles().front();
  // Physics recenters under thrust while the effect frame retains its own thresholds.
  enable_self_anchored_physics(
      universe, id, craft.part_colliders(), {1e6, 0.001}, LocalPhysicsPolicy::manual
  );
  CHECK(frame == universe.effect_frame(id));
  CHECK(
      UniversePhysicsAccess::neighborhood(universe)->snapshot().origin.epoch ==
      frame.lock()->snapshot().origin.epoch
  );
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE_FALSE(batches[1].particles->particles().empty());
  CHECK(batches[1].particles->particles().front().age_sec == Approx(trail_particle.age_sec + 0.1));
  const auto physics_velocity =
      UniversePhysicsAccess::neighborhood(universe)->snapshot().origin.state.velocity;
  const auto effect_velocity = frame.lock()->snapshot().origin.state.velocity;
  CHECK((physics_velocity - effect_velocity).length() > 0.001);
  craft.control().set_throttle(0.0);
  REQUIRE(frame.lock()->last_step());
  CHECK(frame.lock()->last_step()->end().origin.epoch == Approx(universe.ut_sec()));
  CHECK(
      UniversePhysicsAccess::neighborhood(universe)->snapshot().origin.epoch ==
      frame.lock()->snapshot().origin.epoch
  );
  REQUIRE(UniversePhysicsAccess::return_to_rails_for_warp(universe));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0.1).blocked);
  CHECK(frame == universe.effect_frame(id));
  CHECK(frame.lock()->snapshot().origin.epoch == Approx(universe.ut_sec()));
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE_FALSE(batches[1].particles->particles().empty());
  CHECK(batches[1].particles->particles().front().age_sec == Approx(trail_particle.age_sec + 0.2));
}

TEST_CASE("Installed geometry determines rails inertia before and after solver membership") {
  using namespace flop;
  auto config = flop::test::orbital_system();
  const auto stack = flop::test::powered_stack();
  auto part = stack.parts.front();
  part.attachments.clear();
  part.plugins.clear();
  const craft::plugin::ResourceConfig fuel{
      {{"Hydrazine", 20}}, {{"Hydrazine", 20}}, {{"Hydrazine", 0}}, {"Hydrazine"}
  };
  part.plugins.push_back({"ResourceContainerPlugin", true, fuel});
  auto geometry = BOX_COLLIDER;
  SECTION("a single part with installed geometry") {}
  SECTION("a part with no collider") {
    geometry.polygons.clear();
    config.physics.enabled = true;
  }
  SECTION("invalid geometry fails at installation") {
    geometry.polygons = {{{-1, 0}, {0, 0}, {1, 0}}};
  }
  const auto add = [&](world::Universe &universe) {
    return universe.add_craft(
        {.name = "Spinner",
         .orbit = stack.orbit,
         .initial_attitude = {},
         .parts = {part},
         .plugins_resolved = true},
        {{part.type_id, part.name, 100, true, {}, {}, geometry}}
    );
  };
  world::Universe universe(std::move(config));
  if (!geometry.polygons.empty() && geometry.polygons.front().size() == 3) {
    CHECK_THROWS_AS(add(universe), std::invalid_argument);
    return;
  }
  const auto id = add(universe);
  auto &craft = *static_cast<world::CraftAccess &>(universe).mutable_craft(id);
  constexpr double impulse = 1.0;
  craft.newtonian().apply_torque_at_part(0, impulse / DT_SEC);
  REQUIRE(universe.step().advanced);
  REQUIRE_FALSE(UniversePhysicsAccess::neighborhood(universe));
  if (geometry.polygons.empty()) {
    CHECK(craft.mass_properties().moment_of_inertia_kg_m2 == 0);
    CHECK(craft.newtonian().angular_velocity_rad_per_s() == 0);
    return;
  }

  const double wet_inertia = craft.mass_properties().moment_of_inertia_kg_m2;
  CHECK(wet_inertia == Approx(120 * (2.0 / 3.0)));
  CHECK(craft.newtonian().angular_velocity_rad_per_s() == Approx(impulse / wet_inertia));
  CHECK(craft.resources().drain(craft, 0, "Hydrazine", 10) == 10);
  const double inertia = craft.mass_properties().moment_of_inertia_kg_m2;
  CHECK(inertia == Approx(110 * (2.0 / 3.0)));
  REQUIRE(universe.step().advanced);
  const double spin = craft.newtonian().angular_velocity_rad_per_s();
  CHECK(spin == Approx(impulse / inertia));

  const auto center = universe.sample_live_craft(id).value();
  const auto frame = physics::coasting_frame(
      universe.orbital_origins(), {center.ut_sec, center.state, center.output_origin_id}
  );
  const auto before = universe.sample_craft_parts(id, frame).front();
  enable_self_anchored_physics(
      universe, id, craft.part_colliders(), {100, 10}, LocalPhysicsPolicy::event_driven
  );
  const auto *neighborhood = UniversePhysicsAccess::neighborhood(universe);
  REQUIRE(neighborhood);
  CHECK(neighborhood->part_inertia_kg_m2(id, 0) == Approx(inertia));
  CHECK(neighborhood->part_state(id, 0).angular_velocity_rad_per_s == Approx(spin));
  CHECK(craft.mass_properties().moment_of_inertia_kg_m2 == inertia);
  CHECK(craft.newtonian().angular_velocity_rad_per_s() == spin);
  REQUIRE(UniversePhysicsAccess::return_to_rails(universe, id));
  CHECK(craft.mass_properties().moment_of_inertia_kg_m2 == inertia);
  CHECK(craft.newtonian().angular_velocity_rad_per_s() == spin);
  const auto after = universe.sample_craft_parts(id, frame).front();
  CHECK(after.pose.angle_rad == before.pose.angle_rad);
  CHECK(after.angular_velocity_rad_per_s == before.angular_velocity_rad_per_s);
}

TEST_CASE("A compound craft preserves assembly momentum through transfer") {
  OrbitalCraftFixture fixture;
  using flop::world::CollisionRepresentation;
  PhysicsNeighborhood compound{
      fixture.universe.orbital_origins(),
      fixture.physics.snapshot(),
      CollisionRepresentation::compound
  };
  fixture.physics.apply_impulse_at_part_center(fixture.id, 0, {25.0, 100.0});
  const auto before = fixture.physics.assembly_motion(fixture.id);
  const auto detailed = fixture.physics.export_assembly(fixture.id);
  const auto identity = flop::world::CoordTransform::between(
      fixture.universe.orbital_origins(), detailed.frame, compound.snapshot()
  );
  compound.import_assembly(fixture.craft, detailed, identity);
  const auto rigid = compound.assembly_motion(fixture.id);
  CHECK((before.center_of_mass.position - rigid.center_of_mass.position).length() < 1e-5);
  CHECK((before.center_of_mass.velocity - rigid.center_of_mass.velocity).length() < 1e-5);
  CHECK(rigid.angular_momentum_kg_m2_per_s == Approx(before.angular_momentum_kg_m2_per_s));
  const auto spin = compound.part_state(fixture.id, 0).angular_velocity_rad_per_s;
  CHECK(
      spin == Approx(
                  rigid.angular_momentum_kg_m2_per_s /
                  fixture.craft.mass_properties().moment_of_inertia_kg_m2
              )
  );

  fixture.physics.import_assembly(fixture.craft, compound.export_assembly(fixture.id), identity);
  const auto after = fixture.physics.assembly_motion(fixture.id);
  CHECK((before.center_of_mass.position - after.center_of_mass.position).length() < 1e-5);
  CHECK((before.center_of_mass.velocity - after.center_of_mass.velocity).length() < 1e-5);
  CHECK(after.angular_momentum_kg_m2_per_s == Approx(before.angular_momentum_kg_m2_per_s));
}

TEST_CASE("Compound contact identifies the part struck away from its craft origin") {
  OrbitalCraftFixture fixture;
  const auto visitor = add_stack(fixture.universe).orbit_state();
  auto ids = fixture.universe.craft_ids();
  const auto other_id = *std::ranges::find_if(ids, [&](CraftId id) { return id != fixture.id; });
  const auto &other = fixture.universe.craft(other_id);
  const auto &origins = fixture.universe.orbital_origins();
  using flop::world::CollisionRepresentation;
  PhysicsNeighborhood compound{
      origins, fixture.physics.snapshot(), CollisionRepresentation::compound
  };
  compound.add_craft(fixture.craft, fixture.craft.orbit_state(), fixture.colliders, WELD);
  auto arrival = visitor;
  arrival.state.position += Vec2d{5, 0};
  arrival.state.velocity += Vec2d{-100, 0};
  compound.add_craft(other, arrival, other.part_colliders(), WELD);
  bool struck = false;
  const auto authored = fixture.craft.parts();
  for (int interval = 0; interval < 6; ++interval) {
    compound.step(DT_SEC, SUBSTEPS);
    for (const auto &sample : compound.take_contact_samples()) {
      for (const auto &impact : sample.impulses) {
        struck = true;
        CHECK(impact.first_representation == CollisionRepresentation::compound);
        CHECK(impact.second_representation == CollisionRepresentation::compound);
        CHECK(std::ranges::any_of(authored, [&](const auto &part) {
          return part.part_id() == impact.first.part;
        }));
        CHECK_FALSE(impact.second.part.empty());
      }
    }
  }
  CHECK(struck);
}

TEST_CASE("Rigid increments enforce the rounded solver speed cap in each representation") {
  using flop::physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S;
  using flop::world::CollisionRepresentation;
  OrbitalCraftFixture fixture;
  const double cap = NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S;
  const double component = std::nextafter(cap, 0.0) / std::sqrt(2.0);
  const Vec2d rounding_overflow{component, component};
  REQUIRE(rounding_overflow.length() <= cap);
  REQUIRE(Vec2d(static_cast<float>(component), static_cast<float>(component)).length() > cap);

  for (const auto representation : {CollisionRepresentation::detailed, CollisionRepresentation::compound}) {
    PhysicsNeighborhood physics(fixture.universe.orbital_origins(), fixture.physics.snapshot(),
                                representation);
    physics.add_craft(fixture.craft, fixture.craft.orbit_state(), fixture.colliders, WELD);
    const auto before = physics.assembly_motion(fixture.id).center_of_mass.velocity;
    physics.apply_rigid_increment(fixture.id, {}, 0);
    CHECK_FALSE(physics.had_contact_impulse(fixture.id));
    CHECK_FALSE(physics.rigid_increment_within_cap(fixture.id, rounding_overflow, 0));
    CHECK_THROWS_AS(physics.apply_rigid_increment(fixture.id, rounding_overflow, 0), std::domain_error);
    CHECK(physics.assembly_motion(fixture.id).center_of_mass.velocity == before);

    REQUIRE(physics.rigid_increment_within_cap(fixture.id, {cap, 0}, 0));
    physics.apply_rigid_increment(fixture.id, {cap, 0}, 0);
    CHECK(physics.had_contact_impulse(fixture.id));
    CHECK(physics.assembly_motion(fixture.id).center_of_mass.velocity.x == Approx(cap));
  }
}
