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
#include "flop/app/orbital_test_physics.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/config/decode/body.hpp"
#include "flop/config/decode/part.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/local_physics_world.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/universe.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::config::AssetPath;
using flop::config::AssetResolver;
using flop::config::load_config;
using flop::craft::Craft;
using flop::craft::PartTypeConfig;
using flop::craft::ResourceTypeConfig;
using flop::physics::LocalPhysicsWorld;
using flop::physics::PartColliders;
using flop::physics::WeldSeparation;
using flop::world::BodyConfig;
using flop::world::CommandRouter;
using flop::world::CraftId;
using flop::world::LocalPhysicsPolicy;
using flop::world::Universe;

constexpr float DT_SEC = 1.0f / 60.0f;
constexpr int SUBSTEPS = flop::app::ORBITAL_TEST_SUBSTEPS;
constexpr int STEPS = 180;
constexpr auto WELD = flop::app::ORBITAL_TEST_BASELINE_WELD;

void enable_self_anchored_physics(
    Universe &universe,
    CraftId id,
    std::span<const PartColliders> colliders,
    const flop::world::RecenterThresholds &thresholds,
    LocalPhysicsPolicy policy
) {
  universe.enable_local_physics(id, id, colliders, WELD, thresholds, SUBSTEPS, policy);
}

Universe load_universe(const AssetResolver &resolver) {
  return Universe(
      {.bodies =
           {
               load_config<BodyConfig>(resolver, AssetPath("assets/celestialbodies/Sun/Sun.yaml")),
               load_config<BodyConfig>(
                   resolver, AssetPath("assets/celestialbodies/Hamswell/Hamswell.yaml")
               ),
           },
       .resources = load_config<std::vector<ResourceTypeConfig>>(
           resolver, AssetPath("assets/resources.yaml")
       )}
  );
}

Craft &load_craft(const AssetResolver &resolver, Universe &universe, Vec2d offset_meters = {}) {
  std::vector<PartTypeConfig> types{
      flop::config::load_part_type(resolver, "TestingCommandPod"),
      flop::config::load_part_type(resolver, "TestingTank"),
      flop::config::load_part_type(resolver, "TestingEngine"),
  };
  auto saved =
      flop::config::load_save(resolver, AssetPath("assets/saves/orbital_test.yaml"), types);
  REQUIRE(saved.size() == 1);
  REQUIRE(saved.front().orbit);
  saved.front().instantiate_ids = true;
  saved.front().orbit->state.position += offset_meters;
  saved.front().initial_attitude.angular_momentum_kg_m2_per_s = 0;
  const auto id = universe.add_craft(std::move(saved.front()), std::move(types));
  auto crafts = universe.crafts();
  const auto selected =
      std::ranges::find(crafts, static_cast<std::uint64_t>(id), &Craft::runtime_id);
  REQUIRE(selected != crafts.end());
  return *selected;
}

struct OrbitalCraftFixture {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  Universe universe = load_universe(resolver);
  Craft &craft = load_craft(resolver, universe);
  const std::vector<PartColliders> colliders = craft.part_colliders();
  const CraftId id = static_cast<CraftId>(craft.runtime_id());
  LocalPhysicsWorld physics{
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

AssemblySample sample_assembly(const LocalPhysicsWorld &physics, CraftId id) {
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

WeldSeparation peak_separation(const LocalPhysicsWorld &physics, CraftId id) {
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

TEST_CASE("The saved three-part craft coasts in Box2D without startup preload") {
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

TEST_CASE("The saved three-part craft's Box2D welds settle after a transverse disturbance") {
  OrbitalCraftFixture fixture;
  auto &physics = fixture.physics;
  const auto id = fixture.id;
  constexpr double IMPULSE_NEWTON_SEC = 480;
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

void step_with_actuators(Craft &craft, LocalPhysicsWorld &physics) {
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

  auto &newtonian = craft.newtonian();
  const auto id = static_cast<CraftId>(craft.runtime_id());
  physics.step({{id, coasting_input(craft)}}, DT_SEC, SUBSTEPS);
  newtonian.clear_part_loads();
}

} // namespace

TEST_CASE(
    "Box2D consumes engine loads from a craft away from the frame anchor and command target"
) {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &anchor = load_craft(resolver, universe);
  const Vec2d displacement_meters{24, -12};
  auto &craft = load_craft(resolver, universe, displacement_meters);
  const auto anchor_id = static_cast<CraftId>(anchor.runtime_id());
  const auto anchor_session = universe.open_control(anchor_id);
  REQUIRE(anchor_session);
  universe.control(*anchor_session)->submit(flop::world::SetThrottle{0.25});
  (void)universe.controls().apply_commands();
  REQUIRE(anchor.control().throttle() == 0.25);

  const auto &origins = universe.orbital_origins();
  const auto id = static_cast<CraftId>(craft.runtime_id());
  LocalPhysicsWorld physics{origins, flop::physics::coasting_frame(origins, anchor.orbit_state())};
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
  auto &other = load_craft(fixture.resolver, fixture.universe, {24, 0});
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
  auto &other = load_craft(fixture.resolver, fixture.universe, {24, 0});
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
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &anchor = load_craft(resolver, universe);
  const auto &neighbor = load_craft(resolver, universe, {16, 0});
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(neighbor.runtime_id());
  const auto colliders = anchor.part_colliders();
  const auto policy = LocalPhysicsPolicy::event_driven;
  enable_self_anchored_physics(universe, a, colliders, {100, 10}, policy);
  const auto *world = universe.local_physics_world();
  anchor.control().set_throttle(1.0);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE(universe.local_physics_authoritative(a));
  REQUIRE_THROWS_AS(universe.add_local_physics_craft(b, {}, WELD, policy), std::invalid_argument);
  CHECK_FALSE(world->contains(b));
  for (int pass = 0; pass < 2; ++pass) {
    const auto before = world->part_state(a, 0);
    const auto center = universe.sample_live_craft(b).value();
    universe.add_local_physics_craft(b, colliders, WELD, policy);
    REQUIRE(world->contains(b));
    CHECK_FALSE(universe.local_physics_authoritative(b));
    CHECK(world->part_state(a, 0).velocity_m_per_s == before.velocity_m_per_s);
    const auto expected = world->snapshot().to_local(
        universe.orbital_origins(), {center.ut_sec, center.state, center.output_origin_id}
    );
    CHECK(world->assembly_motion(b).center_of_mass.approx(expected, 0, 3e-6));
    const double mass = world->part_mass_kg(a, 1);
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    CHECK(world->part_mass_kg(a, 1) < mass);
    CHECK_FALSE(universe.return_to_rails(a));
    REQUIRE(universe.return_to_rails(b));
    REQUIRE(universe.local_physics_world() == world);
    CHECK_FALSE(world->contains(b));
    CHECK(universe.local_physics_authoritative(a));
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
}

TEST_CASE("returning from high warp restores tracking for every saved craft in the preview") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto scene = flop::app::load_game_scene(resolver, true);
  auto &universe = *scene.universe;
  flop::app::TickScheduler scheduler;
  REQUIRE(flop::app::schedule_scene_ticks(scene, scheduler, {.warp_steps = 5}, 0).warp == 50);
  REQUIRE_FALSE(universe.local_physics_world());
  const auto near_id = static_cast<CraftId>(load_craft(resolver, universe, {5, 0}).runtime_id());
  const auto far_id = static_cast<CraftId>(load_craft(resolver, universe, {500, 0}).runtime_id());
  REQUIRE_FALSE(universe.tick(1).blocked);
  REQUIRE(flop::app::schedule_scene_ticks(scene, scheduler, {.warp_cancel = true}, 0).warp == 1);
  const auto *world = universe.local_physics_world();
  REQUIRE(world);
  CHECK_FALSE(world->contains(near_id));
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(world->contains(scene.craft.front()));
  CHECK(world->contains(near_id));
  CHECK_FALSE(world->contains(far_id));
}

TEST_CASE("Switching the physics anchor keeps overlapping assemblies and checks every eviction") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &anchor = load_craft(resolver, universe);
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto colliders = anchor.part_colliders();
  enable_self_anchored_physics(universe, a, colliders, {100, 10}, LocalPhysicsPolicy::event_driven);
  const auto track = [&](double offset) {
    auto &craft = load_craft(resolver, universe, {offset, 0});
    const auto id = static_cast<CraftId>(craft.runtime_id());
    universe.track_local_physics_craft(id, colliders, WELD);
    return id;
  };
  const auto b = track(6);
  const auto distant = track(100000);
  const auto companion = track(100006);
  const auto *original = universe.local_physics_world();
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE(original->contains(b));
  REQUIRE_FALSE(original->contains(distant));
  const auto now = universe.ut_sec();
  SECTION("nearby switch preserves a powered assembly, which blocks a later distant switch") {
    anchor.control().set_throttle(1);
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    REQUIRE(universe.local_physics_authoritative(a));
    const auto before = original->part_state(a, 1);
    REQUIRE_FALSE(universe.switch_local_physics_anchor(b));
    REQUIRE(universe.local_physics_world() == original);
    CHECK(universe.local_physics_anchor() == b);
    CHECK(universe.local_physics_authoritative(a));
    CHECK(original->part_state(a, 1).pose.position_meters == before.pose.position_meters);
    CHECK(original->part_state(a, 1).velocity_m_per_s == before.velocity_m_per_s);
    REQUIRE(universe.can_return_to_rails(b));
    CHECK(universe.switch_local_physics_anchor(distant) == a);
    CHECK(universe.local_physics_anchor() == b);
    CHECK_FALSE(original->contains(distant));
    CHECK(original->contains(a));
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    CHECK(universe.local_physics_authoritative(a));
  }
  SECTION("a disjoint switch moves the origin and restores tracking in both directions") {
    const auto seed = universe.craft(a).orbit_state();
    const auto center = universe.sample_live_craft(distant).value().state;
    REQUIRE_FALSE(universe.switch_local_physics_anchor(distant));
    const auto *local = universe.local_physics_world();
    REQUIRE(local);
    CHECK(local->snapshot().origin.state == center);
    CHECK(universe.ut_sec() == now);
    CHECK(universe.craft(a).orbit_state() == seed);
    CHECK_FALSE(local->contains(a));
    CHECK_FALSE(local->contains(b));
    CHECK(local->contains(distant));
    CHECK(local->contains(companion));
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    REQUIRE_FALSE(universe.switch_local_physics_anchor(a));
    REQUIRE(universe.local_physics_world()->contains(b));
    CHECK_FALSE(universe.local_physics_world()->contains(companion));
    CHECK_FALSE(universe.tick(DT_SEC).blocked);
  }
  SECTION("a blocked switch leaves the entire neighborhood intact") {
    anchor.control().set_throttle(1);
    CHECK(universe.switch_local_physics_anchor(distant) == a);
    CHECK(universe.local_physics_anchor() == a);
    REQUIRE(universe.local_physics_world() == original);
    CHECK(original->contains(b));
    CHECK_FALSE(original->contains(companion));
    CHECK(universe.ut_sec() == now);
  }
}

TEST_CASE("A shared contact promotes both participants and leaves a third craft on rails") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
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
        {{"box", "Box", 100, false, {}}}
    );
  };
  const auto a = add_box(0, 0);
  const auto b = add_box(2.08, -2);
  const auto c = add_box(12, 0);
  const auto coast = universe.craft(c).orbit_state();
  const std::vector<PartColliders> boxes{{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}};
  const auto policy = LocalPhysicsPolicy::event_driven;
  enable_self_anchored_physics(universe, a, boxes, {100, 10}, policy);
  universe.add_local_physics_craft(b, boxes, WELD, policy);
  universe.add_local_physics_craft(c, boxes, WELD, policy);
  const auto &world = *universe.local_physics_world();
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(universe.local_physics_authoritative(a));
  CHECK_FALSE(universe.local_physics_authoritative(b));
  for (int i = 0; i < 5 && !world.had_contact_impulse(a); ++i) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  REQUIRE(world.had_contact_impulse(a));
  CHECK(world.had_contact_impulse(b));
  CHECK_FALSE(world.had_contact_impulse(c));
  CHECK(universe.local_physics_authoritative(a));
  CHECK(universe.local_physics_authoritative(b));
  CHECK_FALSE(universe.local_physics_authoritative(c));
  CHECK(universe.craft(c).orbit_state() == coast);
  const auto va = world.assembly_motion(a).center_of_mass.velocity;
  const auto vb = world.assembly_motion(b).center_of_mass.velocity;
  CHECK(va.x < -0.5);
  CHECK(vb.x > -1.5);
  CHECK((va + vb).approx({-2, 0}, 0, 1e-4));
  CHECK_FALSE(universe.return_to_rails(a));
  REQUIRE(universe.return_to_rails(c));
  REQUIRE(universe.local_physics_world() == &world);
  CHECK_FALSE(world.contains(c));
  CHECK(world.contains(a));
  CHECK(world.contains(b));
}

TEST_CASE("Shared physics advances each engine once and rebases all assemblies together") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto shared = load_universe(resolver);
  auto reference = load_universe(resolver);
  auto &anchor = load_craft(resolver, shared);
  auto &neighbor = load_craft(resolver, shared, {10, 0});
  auto &solo = load_craft(resolver, reference, {10, 0});
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(neighbor.runtime_id());
  const auto s = static_cast<CraftId>(solo.runtime_id());
  const auto colliders = anchor.part_colliders();
  enable_self_anchored_physics(shared, a, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  shared.add_local_physics_craft(b, colliders, WELD, LocalPhysicsPolicy::event_driven);
  enable_self_anchored_physics(reference, s, colliders, {1e6, 1e6}, LocalPhysicsPolicy::manual);
  const auto &world = *shared.local_physics_world();
  const double initial_mass = world.part_mass_kg(a, 1);
  anchor.control().set_throttle(1);
  neighbor.control().set_throttle(0.5);
  solo.control().set_throttle(0.5);
  for (int i = 0; i < 3; ++i) {
    REQUIRE_FALSE(shared.tick(DT_SEC).blocked);
    REQUIRE_FALSE(reference.tick(DT_SEC).blocked);
    CHECK(shared.ut_sec() == reference.ut_sec());
    CHECK(world.snapshot().origin.epoch == shared.ut_sec());
    REQUIRE(shared.local_physics_authoritative(b));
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
  CHECK(world.part_mass_kg(b, 1) == reference.local_physics_world()->part_mass_kg(s, 1));
  anchor.control().set_throttle(0);
  neighbor.control().set_throttle(0);
  const auto before_a = shared.sample_live_craft(a)->state;
  const auto before_b = shared.sample_live_craft(b)->state;
  REQUIRE(shared.return_to_rails_for_warp());
  CHECK_FALSE(shared.local_physics_world());
  CHECK(shared.sample_live_craft(a)->state == before_a);
  CHECK(shared.sample_live_craft(b)->state == before_b);
}

TEST_CASE("Universe advances a local physics craft and its separate rails anchor") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &anchor = load_craft(resolver, universe);
  auto &craft = load_craft(resolver, universe, {100, -80});
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto anchor_id = static_cast<CraftId>(anchor.runtime_id());
  anchor.control().set_throttle(0.25);
  const auto anchor_session = universe.open_control(anchor_id);
  REQUIRE(anchor_session);
  universe.control(*anchor_session)->submit(flop::world::SetThrottle{0.0});
  universe.enable_local_physics(id, anchor_id, craft.part_colliders(), WELD, {1e6, 1e6}, SUBSTEPS);
  const auto &physics = *universe.local_physics_world();
  const auto initial_frame = physics.snapshot();
  const auto initial = sample_assembly(physics, id);

  SECTION("a zero tick applies commands and the first positive tick applies differential gravity") {
    REQUIRE_FALSE(universe.tick(0).blocked);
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
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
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
    const auto &invalid = load_craft(resolver, universe, {largest, largest});
    const double tank_mass = physics.part_mass_kg(id, 1);
    craft.control().set_throttle(1);
    const auto result = universe.tick(DT_SEC);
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
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto tight = load_universe(resolver);
  auto loose = load_universe(resolver);
  auto &tight_craft = load_craft(resolver, tight);
  auto &loose_craft = load_craft(resolver, loose);
  const auto id = static_cast<CraftId>(tight_craft.runtime_id());

  enable_self_anchored_physics(
      tight, id, tight_craft.part_colliders(), {1e6, 0.001}, LocalPhysicsPolicy::manual
  );
  enable_self_anchored_physics(
      loose, id, loose_craft.part_colliders(), {1e6, 1e6}, LocalPhysicsPolicy::manual
  );
  const auto &recentered = *tight.local_physics_world();
  const auto &control = *loose.local_physics_world();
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
  REQUIRE_FALSE(tight.tick(DT_SEC).blocked);
  REQUIRE_FALSE(loose.tick(DT_SEC).blocked);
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
  REQUIRE_FALSE(tight.tick(DT_SEC).blocked);
  REQUIRE_FALSE(loose.tick(DT_SEC).blocked);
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
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto reference = load_universe(resolver);
  auto &craft = load_craft(resolver, universe);
  auto &control = load_craft(resolver, reference);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  REQUIRE(id == static_cast<CraftId>(control.runtime_id()));
  const auto colliders = craft.part_colliders();
  enable_self_anchored_physics(
      universe, id, colliders, {100, 10}, LocalPhysicsPolicy::event_driven
  );
  enable_self_anchored_physics(reference, id, colliders, {100, 10}, LocalPhysicsPolicy::manual);

  const auto *shadow = universe.local_physics_world();
  REQUIRE(shadow);
  CHECK_FALSE(universe.local_physics_authoritative(id));
  const auto *engine = craft.parts()[2].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const double fuel_mass_before = craft.resources().part_mass_kg(craft.parts()[1]);
  const double expected_draw =
      DT_SEC * engine->config().thrust_newtons / (engine->config().isp_sec * 9.8);
  craft.control().set_throttle(1.0);
  control.control().set_throttle(1.0);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE_FALSE(reference.tick(DT_SEC).blocked);

  CHECK(universe.local_physics_authoritative(id));
  CHECK(universe.local_physics_world() == shadow);
  CHECK(universe.sample_live_craft(id)->state == reference.sample_live_craft(id)->state);
  CHECK(craft.newtonian().pending_part_loads().empty());
  CHECK(
      fuel_mass_before - craft.resources().part_mass_kg(craft.parts()[1]) ==
      Approx(expected_draw).margin(1e-8)
  );

  craft.control().set_throttle(0.0);
  CHECK(universe.local_physics_authoritative(id));
  for (int step = 0; step < STEPS && universe.local_physics_authoritative(id); ++step) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  CHECK_FALSE(universe.local_physics_authoritative(id));
  CHECK(universe.local_physics_world() == shadow);
  CHECK(shadow->snapshot().origin.epoch == universe.ut_sec());
  const auto seed = craft.orbit_state();
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(universe.local_physics_authoritative(id));
  CHECK(craft.orbit_state() == seed);
}

TEST_CASE("A drifting physics shadow is reseeded from the authoritative rails state") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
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
      {{"box", "Box", 100, false, {}}}
  );
  const std::vector<PartColliders> colliders{{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}};
  enable_self_anchored_physics(
      universe, id, colliders, {100, 10}, LocalPhysicsPolicy::event_driven
  );
  const auto *shadow = universe.local_physics_world();
  REQUIRE(shadow);
  const auto &craft = universe.craft(id);
  const auto seed = craft.orbit_state();
  const auto expected = craft.state_at(DT_SEC);
  LocalPhysicsWorld uncorrected(universe.orbital_origins(), shadow->snapshot());
  uncorrected.add_craft(craft, seed, colliders, WELD);
  uncorrected.step(DT_SEC, SUBSTEPS);

  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(universe.local_physics_authoritative(id));
  CHECK(universe.local_physics_world() == shadow);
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

TEST_CASE("A settled Box2D craft returns to rails at the committed tick on request") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &craft = load_craft(resolver, universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto colliders = craft.part_colliders();
  CHECK_FALSE(universe.return_to_rails(id));
  enable_self_anchored_physics(universe, id, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  CHECK_FALSE(universe.return_to_rails(CraftId::invalid));
  CHECK_FALSE(universe.can_return_to_rails(id));

  craft.control().set_throttle(1);
  craft.newtonian().apply_torque_at_part(0, 400);
  CHECK_FALSE(universe.return_to_rails(id));
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  craft.control().set_throttle(0);
  CHECK_FALSE(universe.can_return_to_rails(id));
  CHECK_FALSE(universe.return_to_rails(id));
  for (int index = 0; index < STEPS; ++index) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }

  const auto *physics = universe.local_physics_world();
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

  REQUIRE(universe.can_return_to_rails(id));
  REQUIRE(universe.return_to_rails(id));
  CHECK_FALSE(universe.local_physics_world());
  CHECK_FALSE(universe.return_to_rails(id));
  const auto rails = universe.sample_live_craft(id).value();
  CHECK(rails.ut_sec == solved.ut_sec);
  CHECK(rails.output_origin_id == solved.output_origin_id);
  CHECK(rails.state == solved.state);
  CHECK(craft.newtonian().angle_rad() == heading);
  CHECK(
      craft.newtonian().angular_momentum_kg_m2_per_s() ==
      Approx(motion.angular_momentum_kg_m2_per_s)
  );

  enable_self_anchored_physics(universe, id, colliders, {1e6, 0.001}, LocalPhysicsPolicy::manual);
  const auto &restored = *universe.local_physics_world();
  const auto transform =
      flop::world::CoordTransform::between(universe.orbital_origins(), restored.snapshot(), frame);
  auto round_trip = restored.part_states(id);
  for (auto &part : round_trip)
    part = transform.transform_state(part);
  check_parts(round_trip);

  CHECK_FALSE(universe.can_return_to_rails(id));
  for (int index = 0; index < 20; ++index) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    if (index < 15) CHECK_FALSE(universe.can_return_to_rails(id));
  }
  REQUIRE(universe.can_return_to_rails(id));

  // Commands at committed UT can make a settled craft ineligible immediately.
  craft.control().set_throttle(1);
  CHECK_FALSE(universe.return_to_rails(id));
  craft.control().set_throttle(0);
  craft.newtonian().apply_torque_at_part(0, 1);
  CHECK_FALSE(universe.can_return_to_rails(id));
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK_FALSE(universe.can_return_to_rails(id));
  REQUIRE_FALSE(universe.tick(0).blocked);
  CHECK_FALSE(universe.can_return_to_rails(id));
  for (int index = 0; index < 20; ++index) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  REQUIRE(universe.return_to_rails(id));
  const auto coast = craft.state_at(universe.ut_sec() + DT_SEC);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  CHECK(universe.sample_live_craft(id)->state == coast);
}

TEST_CASE("Flight visibility follows the camera across local physics and rails") {
  using namespace flop;
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  const auto &anchor = load_craft(resolver, universe);
  const auto a = static_cast<CraftId>(anchor.runtime_id());
  const auto b = static_cast<CraftId>(load_craft(resolver, universe, {12, 0}).runtime_id());
  const auto c = static_cast<CraftId>(load_craft(resolver, universe, {1000, 0}).runtime_id());
  const auto colliders = anchor.part_colliders();
  enable_self_anchored_physics(universe, a, colliders, {100, 10}, LocalPhysicsPolicy::manual);
  universe.track_local_physics_craft(b, colliders, WELD);
  universe.track_local_physics_craft(c, colliders, WELD);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  REQUIRE(universe.local_physics_authoritative(a));
  REQUIRE_FALSE(universe.local_physics_world()->contains(b));
  REQUIRE_FALSE(universe.local_physics_world()->contains(c));

  view::CameraState camera{a};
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
  REQUIRE_FALSE(universe.local_physics_world()->contains(c));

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
  REQUIRE(universe.return_to_rails_for_warp());
  REQUIRE_FALSE(universe.local_physics_world());
  check_zoom();
}

TEST_CASE("Flight sprites and mounted lights follow committed Box2D part poses") {
  using namespace flop;
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &craft = load_craft(resolver, universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  enable_self_anchored_physics(
      universe, id, craft.part_colliders(), {1e6, 0.001}, LocalPhysicsPolicy::manual
  );
  const auto &physics = *universe.local_physics_world();
  constexpr std::size_t POD = 0;
  auto *light = craft.mutable_parts()[POD].get_plugin<craft::plugin::LightPlugin>();
  REQUIRE(light);
  light->set_enabled(true);
  craft.newtonian().apply_torque_at_part(POD, 40000);
  craft.control().set_throttle(1);
  REQUIRE_FALSE(universe.tick(DT_SEC).blocked);

  view::CameraState camera{id};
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
  CHECK_FALSE(universe.return_to_rails(id));

  craft.control().set_throttle(0);
  // Remove the spin from the rendering disturbance before settling for handoff.
  craft.newtonian().apply_torque_at_part(POD, -40000);
  for (int index = 0; index < STEPS; ++index) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  REQUIRE(universe.return_to_rails(id));
  const auto rails = universe.sample_live_craft(id).value();
  const orbit::OrbitState rails_center{rails.ut_sec, rails.state, rails.output_origin_id};
  check_draw(craft.sample_parts(
      rails_center, {.origin = rails_center, .origin_offset_meters = camera.position_meters}
  ));
}

TEST_CASE("A touching assembly cannot hand off to rails even when motion is settled") {
  using namespace flop;
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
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
      {{"box", "Box", 100, false, {}}}
  );
  const PartColliders box{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  const std::vector colliders{box, box};
  enable_self_anchored_physics(universe, id, colliders, {100, 10}, policy);
  if (policy == LocalPhysicsPolicy::event_driven) {
    CHECK_FALSE(universe.local_physics_authoritative(id));
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
    CHECK(universe.local_physics_world()->had_contact_impulse(id));
    CHECK(universe.local_physics_authoritative(id));
    return;
  }
  for (int index = 0; index < 30; ++index) {
    REQUIRE_FALSE(universe.tick(DT_SEC).blocked);
  }
  REQUIRE(universe.local_physics_world());
  CHECK(universe.local_physics_world()->has_touching_contacts(id) == touching);
  CHECK(universe.can_return_to_rails(id) == !touching);
  CHECK(universe.return_to_rails(id) == !touching);
}

TEST_CASE("Craft effect frame survives independent physics and rails handoffs") {
  using namespace flop;
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &craft = load_craft(resolver, universe);
  const auto id = static_cast<CraftId>(craft.runtime_id());
  const auto frame = universe.effect_frame(id);
  REQUIRE(frame.lock());
  craft.control().set_throttle(1.0);
  REQUIRE_FALSE(universe.tick(0.1).blocked);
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
      universe.local_physics_world()->snapshot().origin.epoch ==
      frame.lock()->snapshot().origin.epoch
  );
  REQUIRE_FALSE(universe.tick(0.1).blocked);
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE_FALSE(batches[1].particles->particles().empty());
  CHECK(batches[1].particles->particles().front().age_sec == Approx(trail_particle.age_sec + 0.1));
  const auto physics_velocity = universe.local_physics_world()->snapshot().origin.state.velocity;
  const auto effect_velocity = frame.lock()->snapshot().origin.state.velocity;
  CHECK((physics_velocity - effect_velocity).length() > 0.001);
  craft.control().set_throttle(0.0);
  REQUIRE(frame.lock()->last_step());
  CHECK(frame.lock()->last_step()->end().origin.epoch == Approx(universe.ut_sec()));
  CHECK(
      universe.local_physics_world()->snapshot().origin.epoch ==
      frame.lock()->snapshot().origin.epoch
  );
  REQUIRE(universe.return_to_rails_for_warp());
  REQUIRE_FALSE(universe.tick(0.1).blocked);
  CHECK(frame == universe.effect_frame(id));
  CHECK(frame.lock()->snapshot().origin.epoch == Approx(universe.ut_sec()));
  batches = universe.particles().batches();
  REQUIRE(batches.size() == 2);
  REQUIRE_FALSE(batches[1].particles->particles().empty());
  CHECK(batches[1].particles->particles().front().age_sec == Approx(trail_particle.age_sec + 0.2));
}
