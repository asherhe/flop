#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/config/asset_path.hpp"
#include "flop/config/decode/body.hpp"
#include "flop/config/decode/part.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/physics/local_physics_world.hpp"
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
using flop::physics::WeldSettings;
using flop::world::BodyConfig;
using flop::world::ControlManager;
using flop::world::CraftId;
using flop::world::Universe;

constexpr float DT_SEC = 1.0f / 60.0f;
constexpr int SUBSTEPS = 4;
constexpr int STEPS = 180;
constexpr WeldSettings WELD{5.0f, 4.0f, 0.6f, 0.6f};

Universe load_universe(const AssetResolver &resolver) {
  return Universe(
      {
          load_config<BodyConfig>(resolver, AssetPath("assets/celestialbodies/Sun/Sun.yaml")),
          load_config<BodyConfig>(
              resolver, AssetPath("assets/celestialbodies/Hamswell/Hamswell.yaml")
          ),
      },
      load_config<std::vector<ResourceTypeConfig>>(resolver, AssetPath("assets/resources.yaml"))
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
  saved.front().orbit->state.position += offset_meters;
  saved.front().initial_attitude.angular_momentum_kg_m2_per_s = 0;
  const auto id = universe.add_craft(std::move(saved.front()), std::move(types));
  auto crafts = universe.crafts();
  const auto selected =
      std::ranges::find(crafts, static_cast<std::uint64_t>(id), &Craft::runtime_id);
  REQUIRE(selected != crafts.end());
  return *selected;
}

std::vector<PartColliders> test_colliders(const Craft &craft) {
  REQUIRE(craft.parts().size() == 3);
  REQUIRE(craft.parts()[0].type_id == "TestingCommandPod");
  REQUIRE(craft.parts()[1].type_id == "TestingTank");
  REQUIRE(craft.parts()[2].type_id == "TestingEngine");
  return {
      {.polygons = {{{-0.95, -1}, {0.95, -1}, {0.55, 1}, {-0.55, 1}}}},
      {.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}},
      {.polygons = {
           {{-0.75, 0.1}, {0.75, 0.1}, {0.75, 0.75}, {-0.75, 0.75}},
           {{-1, -0.75}, {1, -0.75}, {0.4, 0.1}, {-0.4, 0.1}},
       }},
  };
}

struct OrbitalCraftFixture {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  Universe universe = load_universe(resolver);
  Craft &craft = load_craft(resolver, universe);
  const std::vector<PartColliders> colliders = test_colliders(craft);
  LocalPhysicsWorld physics{
      craft,
      universe.reference_frames(),
      craft.orbit_state(),
      flop::physics::coasting_frame(universe.reference_frames(), craft.orbit_state()),
      colliders,
      WELD,
  };
};

struct AssemblySample {
  double mass_kg{};
  Vec2d center_of_mass_meters;
  Vec2d momentum_kg_m_per_s;
  double angular_momentum_kg_m2_per_s{};
};

AssemblySample sample_assembly(const LocalPhysicsWorld &physics) {
  AssemblySample sample;
  const auto states = physics.part_states();
  for (std::size_t index = 0; index < states.size(); ++index) {
    const auto &state = states[index];
    REQUIRE(flop::is_finite(state.pose.position_meters));
    REQUIRE(std::isfinite(state.pose.angle_rad));
    REQUIRE(flop::is_finite(state.velocity_m_per_s));
    REQUIRE(std::isfinite(state.angular_velocity_rad_per_s));

    const double mass_kg = physics.part_mass_kg(index);
    sample.mass_kg += mass_kg;
    sample.center_of_mass_meters += mass_kg * state.pose.position_meters;
    const Vec2d momentum = mass_kg * state.velocity_m_per_s;
    sample.momentum_kg_m_per_s += momentum;
    sample.angular_momentum_kg_m2_per_s +=
        state.pose.position_meters.cross(momentum) +
        physics.part_inertia_kg_m2(index) * state.angular_velocity_rad_per_s;
  }
  sample.center_of_mass_meters = sample.center_of_mass_meters / sample.mass_kg;
  return sample;
}

WeldSeparation peak_separation(const LocalPhysicsWorld &physics) {
  const auto welds = physics.weld_separations();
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
  const auto &frames = fixture.universe.reference_frames();
  const auto &seed = fixture.craft.orbit_state();
  const auto root = frames.frame_id("Sun");

  CAPTURE(DT_SEC, SUBSTEPS, STEPS);
  const auto expected = fixture.craft.sample_parts(seed, physics.snapshot());
  const auto initial_states = physics.part_states();
  REQUIRE(initial_states.size() == 3);
  for (std::size_t index = 0; index < initial_states.size(); ++index) {
    const auto &state = initial_states[index];
    CHECK(state.pose.position_meters.approx(expected[index].pose.position_meters, 0, 1e-6));
    CHECK(state.pose.angle_rad == Approx(expected[index].pose.angle_rad).margin(1e-6));
    CHECK(state.velocity_m_per_s == Vec2d{});
    CHECK(state.angular_velocity_rad_per_s == 0);
  }

  const auto initial = sample_assembly(physics);
  CHECK(physics.part_mass_kg(1) > fixture.craft.parts()[1].dry_mass_kg);
  CHECK(initial.mass_kg == Approx(fixture.craft.mass_properties().total_mass_kg));
  CHECK(initial.center_of_mass_meters.length() < 1e-6);
  CHECK(peak_separation(physics).linear_meters < 1e-6);
  CHECK(physics.snapshot().origin.frame_id == root);

  WeldSeparation peak{};
  double peak_speed_m_per_s{};
  for (int index = 0; index < STEPS; ++index) {
    physics.step(DT_SEC, SUBSTEPS);
    const auto current = peak_separation(physics);
    peak.linear_meters = std::max(peak.linear_meters, current.linear_meters);
    peak.angular_rad = std::max(peak.angular_rad, current.angular_rad);
    for (const auto &part : physics.part_states()) {
      peak_speed_m_per_s = std::max(peak_speed_m_per_s, part.velocity_m_per_s.length());
    }
  }

  const auto final = sample_assembly(physics);
  CHECK(peak.linear_meters < 1e-4);
  CHECK(peak.angular_rad < 1e-4);
  CHECK(peak_speed_m_per_s < 1e-4);
  CHECK((final.center_of_mass_meters - initial.center_of_mass_meters).length() < 1e-5);

  const double elapsed_sec = STEPS * static_cast<double>(DT_SEC);
  CHECK(physics.snapshot().origin.epoch == Approx(seed.epoch + elapsed_sec));
  const auto root_offset = frames.offset(seed.frame_id, root, seed.epoch);
  const Vec2d velocity_m_per_s = seed.state.velocity + root_offset.velocity;
  const auto absolute = physics.snapshot().from_local(
      frames, {final.center_of_mass_meters, final.momentum_kg_m_per_s / final.mass_kg}, root
  );
  CHECK(absolute.state.velocity.approx(velocity_m_per_s, 0, 1e-5));
  CHECK(absolute.state.position.approx(
      seed.state.position + root_offset.position + velocity_m_per_s * elapsed_sec, 0, 5e-3
  ));
}

TEST_CASE("The saved three-part craft's Box2D welds settle after a transverse disturbance") {
  OrbitalCraftFixture fixture;
  auto &physics = fixture.physics;
  constexpr double IMPULSE_NEWTON_SEC = 480;
  const auto states = physics.part_states();
  const auto pod_to_tank = states[0].pose.position_meters - states[1].pose.position_meters;
  const auto tank_to_engine = states[1].pose.position_meters - states[2].pose.position_meters;
  const double ratio = pod_to_tank.length() / tank_to_engine.length();

  // bend the assembly with a balanced set of impulses
  const Vec2d transverse = Vec2d{IMPULSE_NEWTON_SEC, 0}.rotate(states[0].pose.angle_rad);
  physics.apply_impulse_at_part_center(0, transverse);
  physics.apply_impulse_at_part_center(1, -transverse * (1.0 + ratio));
  physics.apply_impulse_at_part_center(2, transverse * ratio);
  const auto initial = sample_assembly(physics);

  CAPTURE(DT_SEC, SUBSTEPS, STEPS, IMPULSE_NEWTON_SEC);
  const auto peak_before = peak_separation(physics);
  WeldSeparation peak = peak_before;
  double momentum_error_kg_m_per_s{};
  for (int index = 0; index < STEPS; ++index) {
    physics.step(DT_SEC, SUBSTEPS);
    const auto current = peak_separation(physics);
    peak.linear_meters = std::max(peak.linear_meters, current.linear_meters);
    peak.angular_rad = std::max(peak.angular_rad, current.angular_rad);
    const auto sample = sample_assembly(physics);
    momentum_error_kg_m_per_s = std::max(
        momentum_error_kg_m_per_s,
        (sample.momentum_kg_m_per_s - initial.momentum_kg_m_per_s).length()
    );
  }

  const auto settled = peak_separation(physics);
  CHECK(peak.linear_meters > peak_before.linear_meters + 1e-4);
  CHECK(peak.angular_rad > peak_before.angular_rad + 1e-4);
  CHECK(peak.linear_meters < 0.1);
  CHECK(peak.angular_rad < 0.15);
  CHECK(settled.linear_meters < peak.linear_meters * 0.1);
  CHECK(settled.angular_rad < peak.angular_rad * 0.1);
  CHECK(momentum_error_kg_m_per_s < 1e-4 * IMPULSE_NEWTON_SEC);
}

namespace {

std::vector<double> loaded_part_masses(const Craft &craft) {
  std::vector<double> masses;
  masses.reserve(craft.parts().size());
  for (const auto &part : craft.parts()) {
    masses.push_back(craft.resources().part_mass_kg(part));
  }
  return masses;
}

void step_with_actuators(Craft &craft, LocalPhysicsWorld &physics) {
  const auto &seed = craft.orbit_state();
  const flop::craft::plugin::StepState actuation{
      physics.snapshot().origin.epoch,
      DT_SEC,
      seed.frame_id,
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
  physics.step(
      static_cast<CraftId>(craft.runtime_id()),
      newtonian.pending_part_loads(),
      loaded_part_masses(craft),
      DT_SEC,
      SUBSTEPS
  );
  newtonian.clear_part_loads();
}

} // namespace

TEST_CASE("Box2D consumes engine loads from a craft away from the frame anchor and pilot focus") {
  const AssetResolver resolver{FLOP_TEST_ASSET_ROOT};
  auto universe = load_universe(resolver);
  auto &anchor = load_craft(resolver, universe);
  const Vec2d displacement_meters{24, -12};
  auto &craft = load_craft(resolver, universe, displacement_meters);
  const auto anchor_id = static_cast<CraftId>(anchor.runtime_id());
  universe.controls().submit(ControlManager::SelectCraft{anchor_id});
  (void)universe.controls().apply_commands();
  REQUIRE(universe.controls().active_craft_id() == anchor_id);

  const auto &frames = universe.reference_frames();
  LocalPhysicsWorld physics{
      craft,
      frames,
      craft.orbit_state(),
      flop::physics::coasting_frame(frames, anchor.orbit_state()),
      test_colliders(craft),
      WELD,
  };
  const auto initial = sample_assembly(physics);
  CHECK(initial.center_of_mass_meters.approx(displacement_meters, 0, 3e-6));
  REQUIRE_THROWS_AS(
      physics.step(anchor_id, {}, loaded_part_masses(anchor), DT_SEC, SUBSTEPS),
      std::invalid_argument
  );

  constexpr std::size_t TANK = 1;
  constexpr std::size_t ENGINE = 2;
  const auto *engine = craft.parts()[ENGINE].get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto &config = engine->config();
  const double initial_tank_mass_kg = physics.part_mass_kg(TANK);
  const double engine_angle_rad = physics.part_states()[ENGINE].pose.angle_rad;
  const Vec2d impulse =
      config.thrust_direction.rotate(engine_angle_rad) * (config.thrust_newtons * DT_SEC);

  craft.control().set_throttle(1);
  step_with_actuators(craft, physics);

  const auto powered = sample_assembly(physics);
  CHECK((powered.momentum_kg_m_per_s - initial.momentum_kg_m_per_s).approx(impulse, 1e-5, 0.01));
  const double spent_kg = config.thrust_newtons * DT_SEC / (config.isp_sec * 9.8);
  CHECK(physics.part_mass_kg(TANK) == Approx(initial_tank_mass_kg - spent_kg).margin(1e-3));
  CHECK(
      physics.part_mass_kg(TANK) ==
      Approx(craft.resources().part_mass_kg(craft.parts()[TANK])).margin(1e-3)
  );
  CHECK(
      physics.snapshot().origin_offset_velocity_m_per_s.approx(anchor.orbit_state().state.velocity)
  );
  CHECK(craft.newtonian().pending_part_loads().empty());

  craft.control().set_throttle(0);
  step_with_actuators(craft, physics);
  const auto coasting = sample_assembly(physics);
  CHECK(coasting.momentum_kg_m_per_s.approx(powered.momentum_kg_m_per_s, 1e-5, 0.01));
  CHECK(coasting.mass_kg == powered.mass_kg);
}

TEST_CASE("Box2D applies part-local forces and torques to the addressed bodies") {
  OrbitalCraftFixture fixture;
  auto &craft = fixture.craft;
  auto &physics = fixture.physics;
  const auto initial = sample_assembly(physics);
  const auto states = physics.part_states();

  SECTION("an off-center load produces force and torque") {
    constexpr std::size_t ENGINE = 2;
    const Vec2d local_point_meters{0, 0.6};
    const Vec2d local_force_newtons{4000, 0};
    const auto &pose = states[ENGINE].pose;
    const Vec2d point_meters = pose.position_meters + local_point_meters.rotate(pose.angle_rad);
    const Vec2d impulse = local_force_newtons.rotate(pose.angle_rad) * DT_SEC;
    craft.newtonian().apply_force_at_part(ENGINE, local_point_meters, local_force_newtons);

    step_with_actuators(craft, physics);
    const auto result = sample_assembly(physics);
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
    const auto result = sample_assembly(physics);
    const auto solved = physics.part_states();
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
