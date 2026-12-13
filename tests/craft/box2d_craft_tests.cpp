#include <algorithm>
#include <cmath>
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
#include "flop/physics/physics_session.hpp"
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
using flop::physics::PartColliders;
using flop::physics::PhysicsSession;
using flop::physics::WeldSeparation;
using flop::physics::WeldSettings;
using flop::world::BodyConfig;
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

Craft load_craft(const AssetResolver &resolver, const Universe &universe) {
  std::vector<PartTypeConfig> types{
      flop::config::load_part_type(resolver, "TestingCommandPod"),
      flop::config::load_part_type(resolver, "TestingTank"),
      flop::config::load_part_type(resolver, "TestingEngine"),
  };
  auto saved =
      flop::config::load_save(resolver, AssetPath("assets/saves/orbital_test.yaml"), types);
  REQUIRE(saved.size() == 1);
  saved.front().initial_attitude.angular_momentum_kg_m2_per_s = 0;
  return Craft(std::move(saved.front()), universe, std::move(types));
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
  const Universe universe = load_universe(resolver);
  const Craft craft = load_craft(resolver, universe);
  const std::vector<PartColliders> colliders = test_colliders(craft);
  PhysicsSession physics{craft, universe.reference_frames(), craft.orbit_state(), colliders, WELD};
};

struct AssemblySample {
  double mass_kg{};
  Vec2d center_of_mass_meters;
  Vec2d momentum_kg_m_per_s;
};

AssemblySample sample_assembly(const PhysicsSession &physics) {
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
    sample.momentum_kg_m_per_s += mass_kg * state.velocity_m_per_s;
  }
  sample.center_of_mass_meters = sample.center_of_mass_meters / sample.mass_kg;
  return sample;
}

WeldSeparation peak_separation(const PhysicsSession &physics) {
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
