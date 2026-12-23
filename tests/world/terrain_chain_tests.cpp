#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <ranges>
#include <set>
#include <string>

#include <catch2/catch_test_macros.hpp>

#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/surface_frame.hpp"
#include "flop/world/universe.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;

struct TerrainWorld {
  static constexpr double radius_meters = 1000;
  Universe universe{{.bodies = {{"Planet", radius_meters, 0.1, 100, {}}}}};
  const BodyId body = universe.body("Planet").id();
  const orbit::OriginId origin = universe.origin_id("Planet");
  TerrainProfile profile{"Planet", radius_meters};
  SurfaceFrame frame{{100}, {0, {{radius_meters, 0}, {}}, origin}};
  physics::PhysicsNeighborhood world;

  explicit TerrainWorld(CollisionRepresentation representation = CollisionRepresentation::detailed) :
      world(universe.orbital_origins(), frame.snapshot(), representation, true) {}

  CraftId add_pod(
      const physics::PartColliders &geometry,
      Vec2d position_meters,
      Vec2d velocity_meters_per_sec,
      double angle_rad = 0
  ) {
    const auto inertial = world.snapshot().from_local(
        universe.orbital_origins(), {position_meters, velocity_meters_per_sec}, origin
    );
    const auto id = universe.add_craft(
        {"Pod",
         craft::CraftOrbitState{"Planet", inertial.state, inertial.epoch},
         {angle_rad + world.snapshot().orientation_rad, 0},
         {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
        {{"Pod", "Pod", 10, true, {}, {}, geometry}}
    );
    world.add_craft(universe.craft(id), inertial, std::span(&geometry, 1), {5, 4, 0.6f, 0.6f});
    return id;
  }

  void advance(const physics::AssemblySteps &inputs, Vec2d recenter_meters = {}) {
    auto step = frame.prepare_step(frame.snapshot().origin.epoch + 0.01);
    (void)world.step_in_frame(
        inputs,
        step.motion().end(),
        [&](double ut_sec) { return step.snapshot_at(ut_sec); },
        4,
        false
    );
    world.finish_frame_step(
        *frame.finish_step(std::move(step), universe.orbital_origins(), recenter_meters)
    );
  }
};

TEST_CASE("Disjoint terrain footprints install unique canonical chain segments across the wrap") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.001, 0.001}, TerrainInterval{3.13, 3.14}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto segments = scene.world.terrain_segments();
  REQUIRE_FALSE(segments.empty());
  std::set<std::int64_t> indices;
  for (const auto &segment : segments) {
    CHECK(segment.id.body == scene.body);
    CHECK(indices.insert(segment.id.index).second);
    const auto outward = (segment.first_meters + segment.second_meters) / 2 +
                         scene.world.snapshot().origin_offset_meters;
    CHECK(-(segment.second_meters - segment.first_meters).perpendicular().dot(outward) > 0);
  }
  CHECK(indices.contains(0));
  CHECK(indices.contains(scene.profile.sample_count() - 1));
  CHECK(indices.contains(scene.profile.sample_count() / 2 - 1));
  CHECK_FALSE(indices.contains(scene.profile.sample_count() / 4));
  const auto first =
      std::ranges::find_if(segments, [](const auto &segment) { return segment.id.index == 0; });
  const auto last = std::ranges::find_if(segments, [&](const auto &segment) {
    return segment.id.index == scene.profile.sample_count() - 1;
  });
  REQUIRE(first != segments.end());
  REQUIRE(last != segments.end());
  CHECK(first->first_meters.approx(last->second_meters, 1e-6, 0.0001));
}

TEST_CASE("Terrain recentering and sample eviction preserve canonical geometry") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.001, 0.001}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto before = scene.world.terrain_segments();
  REQUIRE_FALSE(before.empty());
  const Vec2d shift_meters{4001, 8};
  scene.advance({}, shift_meters);
  scene.profile.evict();
  const auto after = scene.world.terrain_segments();
  REQUIRE(after.size() == before.size());
  for (std::size_t i = 0; i < before.size(); ++i) {
    CHECK(after[i].id == before[i].id);
    CHECK((after[i].first_meters + shift_meters).approx(before[i].first_meters, 1e-6, 0.001));
    CHECK((after[i].second_meters + shift_meters).approx(before[i].second_meters, 1e-6, 0.001));
  }
  scene.world.prepare_terrain(scene.body, scene.profile, {}, {});
  REQUIRE_FALSE(scene.world.has_terrain());
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto recreated = scene.world.terrain_segments();
  REQUIRE(recreated.size() == after.size());
  for (std::size_t i = 0; i < after.size(); ++i) {
    CHECK(recreated[i].id == after[i].id);
    CHECK(recreated[i].first_meters.approx(after[i].first_meters, 1e-6, 0.001));
    CHECK(recreated[i].second_meters.approx(after[i].second_meters, 1e-6, 0.001));
  }
}

TEST_CASE("A detailed surface weld holds its anchors through a grazing impact") {
  constexpr double radius_meters = 1000;
  constexpr double surface_gravity_m_per_s2 = 9.8;
  constexpr double dt_sec = 1.0 / 60;
  constexpr double half_extent_meters = 0.25;
  constexpr double closing_speed_m_per_s = 4;
  constexpr int trial_phase = 3;
  Universe universe{{.bodies = {{"Planet", radius_meters, surface_gravity_m_per_s2, 86400, {}}}}};
  const auto origin = universe.origin_id("Planet");
  TerrainProfile profile{"Planet", radius_meters};
  const double spacing_rad = 2 * std::numbers::pi / profile.sample_count();
  constexpr int segment = 3003;
  const double longitude_rad = (segment + 0.5) * spacing_rad;
  const auto point = [&](int index) {
    return Vec2d{radius_meters + profile.sample(index), 0}.rotate(index * spacing_rad);
  };
  const auto center_meters = (point(segment) + point(segment + 1)) / 2;
  const auto tangent =
      (point(segment + 1) - point(segment)) / (point(segment + 1) - point(segment)).length();
  const auto outward = -tangent.perpendicular();
  const SurfaceFrame frame{
      {std::numeric_limits<double>::infinity()}, {0, {center_meters, {}}, origin}
  };
  physics::PhysicsNeighborhood world{
      universe.orbital_origins(), frame.snapshot(), CollisionRepresentation::detailed, true
  };
  const std::array coverage{TerrainInterval{longitude_rad - 0.04, longitude_rad + 0.04}};
  world.prepare_terrain(universe.body("Planet").id(), profile, coverage, coverage);

  constexpr auto h = half_extent_meters;
  const physics::PartColliders geometry{.polygons = {{{-h, -h}, {h, -h}, {h, h}, {-h, h}}}};
  const auto clearance_meters = closing_speed_m_per_s * dt_sec * (trial_phase + 0.5) / 9;
  const auto position_meters = center_meters + (clearance_meters + 2 * h) * outward - 0.4 * tangent;
  const auto velocity_m_per_s = -closing_speed_m_per_s * outward + 84 * tangent;
  const auto angle_rad = std::atan2(outward.y, outward.x);
  const auto id = universe.add_craft(
      {"Pod",
       craft::CraftOrbitState{"Planet", {position_meters, velocity_m_per_s}, 0},
       {angle_rad, 0},
       {{"Pod", "lower", "Lower", {-h, 0}, 0, {{"top", "upper", "bottom"}}, {}},
        {"Pod", "upper", "Upper", {h, 0}, 0, {{"bottom", "lower", "top"}}, {}}}},
      {{"Pod", "Pod", 10, true, {{"bottom", {-h, 0}}, {"top", {h, 0}}}, {}, geometry}}
  );
  const std::array colliders{geometry, geometry};
  world.add_craft(
      universe.craft(id),
      {0, {position_meters, velocity_m_per_s}, origin},
      colliders,
      {5, 4, 0.6f, 0.6f}
  );
  const auto acceleration_m_per_s2 =
      -surface_gravity_m_per_s2 * center_meters / center_meters.length();
  const physics::AssemblySteps inputs{
      {id, {{}, {10, 10}, {acceleration_m_per_s2, acceleration_m_per_s2}}}
  };

  bool contacted = false;
  double peak_anchor_gap_meters = 0;
  for (int step = 0; step < 8; ++step) {
    world.step(inputs, dt_sec, 4);
    for (const auto &sample : world.take_contact_samples()) {
      for (const auto &contact : sample.terrain)
        contacted |= contact.normal_impulse_newton_sec > 0;
    }
    const auto parts = world.part_states(id);
    REQUIRE(parts.size() == 2);
    const auto &lower = parts[0].pose;
    const auto &upper = parts[1].pose;
    const auto lower_anchor_meters = lower.position_meters + Vec2d{h, 0}.rotate(lower.angle_rad);
    const auto upper_anchor_meters = upper.position_meters + Vec2d{-h, 0}.rotate(upper.angle_rad);
    peak_anchor_gap_meters =
        std::max(peak_anchor_gap_meters, (upper_anchor_meters - lower_anchor_meters).length());
  }
  CHECK(contacted);
  CHECK(peak_anchor_gap_meters < 0.05);
}

TEST_CASE("A pod descends, slides, rests and departs under ordinary terrain physics") {
  CollisionRepresentation representation = CollisionRepresentation::detailed;
  SECTION("detailed") {}
  SECTION("compound") { representation = CollisionRepresentation::compound; }

  TerrainWorld scene{representation};
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto segments = scene.world.terrain_segments();
  const auto segment = std::ranges::find_if(segments, [](const auto &value) {
    return value.id.index == 0;
  });
  REQUIRE(segment != segments.end());
  const auto midpoint_meters = (segment->first_meters + segment->second_meters) / 2;
  const auto edge_meters = segment->second_meters - segment->first_meters;
  const auto tangent = edge_meters / edge_meters.length();
  const auto outward = -1.0 * tangent.perpendicular();
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.3}, {0.5, -0.3}, {0.5, 0.3}, {-0.5, 0.3}}}
  };
  const auto id = scene.add_pod(geometry, midpoint_meters + 1.1 * outward, -2.0 * outward);
  const physics::AssemblySteps gravity{{id, {{}, {10}, {-8.0 * outward}}}};
  bool localized = false;
  int supported_points = 0;
  int impacts = 0;
  for (int i = 0; i < 180; ++i) {
    scene.advance(gravity);
    int points = 0;
    for (const auto &sample : scene.world.take_contact_samples()) {
      for (const auto &contact : sample.terrain) {
        CHECK(contact.part.part == craft::PartId("pod"));
        if (contact.normal_impulse_newton_sec > 0) ++points;
        if (contact.first_impact) ++impacts;
      }
    }
    localized = localized || (points > 0 && scene.world.last_world_steps() > 1);
    supported_points = points;
  }
  CHECK(localized);
  CHECK(supported_points >= 2);
  CHECK(impacts == 1);
  REQUIRE(scene.world.has_touching_contacts(id));
  REQUIRE(scene.world.has_sustained_support(id));
  const auto first_rest_meters = scene.world.assembly_motion(id).center_of_mass.position;
  for (int i = 0; i < 250; ++i) {
    scene.advance(gravity);
    CHECK(scene.world.last_world_steps() == 1);
    CHECK(scene.world.has_sustained_support(id));
  }
  CHECK(scene.world.assembly_motion(id).center_of_mass.position.approx(
      first_rest_meters, 1e-6, 0.02
  ));
  scene.advance(gravity, {4001, 0});
  const auto recentered = scene.world.terrain_segments();
  REQUIRE(std::ranges::any_of(recentered, [&](const auto &value) {
    return value.id == segment->id;
  }));
  scene.advance(gravity);
  CHECK(scene.world.last_world_steps() == 1);
  CHECK(scene.world.has_sustained_support(id));
  const auto resting = scene.world.assembly_motion(id).center_of_mass;
  CHECK(resting.velocity.length() < 0.1);
  CHECK((resting.position + Vec2d{4001, 0} - midpoint_meters).dot(outward) > 0.45);

  scene.world.apply_impulse_at_part_center(id, 0, 16.0 * tangent);
  for (int i = 0; i < 25; ++i) scene.advance(gravity);
  const auto sliding = scene.world.assembly_motion(id).center_of_mass;
  CHECK((sliding.position - resting.position).dot(tangent) > 0.08);
  CHECK(std::abs(sliding.velocity.dot(tangent)) < 0.85);

  const physics::AssemblySteps acceleration{{id, {{}, {10}, {20.0 * outward}}}};
  for (int i = 0; i < 35; ++i) scene.advance(acceleration);
  CHECK_FALSE(scene.world.has_touching_contacts(id));
  const auto launched = scene.world.assembly_motion(id).center_of_mass;
  CHECK((launched.position - sliding.position).dot(outward) > 0.8);
  CHECK(launched.velocity.dot(outward) > 5);
}

TEST_CASE("Direct and oblique terrain approaches resolve through refinement", "[terrain]") {
  CollisionRepresentation representation = CollisionRepresentation::detailed;
  SECTION("detailed") {}
  SECTION("compound") { representation = CollisionRepresentation::compound; }

  struct Approach {
    double closing_speed_meters_per_sec;
    double transverse_speed_meters_per_sec;
    double spin_rad_per_s;
  };
  const std::array approaches{Approach{30, 0, 0}, Approach{40, 15, 0}, Approach{40, 15, 8}};
  for (const auto &approach : approaches) {
    CAPTURE(approach.closing_speed_meters_per_sec, approach.transverse_speed_meters_per_sec,
            approach.spin_rad_per_s);
    TerrainWorld scene{representation};
    const std::array ranges{TerrainInterval{-0.02, 0.02}};
    scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
    const auto segments = scene.world.terrain_segments();
    const auto segment = std::ranges::find_if(segments, [](const auto &value) {
      return value.id.index == 0;
    });
    REQUIRE(segment != segments.end());
    const auto edge_meters = segment->second_meters - segment->first_meters;
    const auto tangent = edge_meters / edge_meters.length();
    const auto outward = -1.0 * tangent.perpendicular();
    const auto midpoint_meters = (segment->first_meters + segment->second_meters) / 2;
    const physics::PartColliders geometry{
        .polygons = {{{-0.2, -0.24}, {0.2, -0.24}, {0.2, 0.24}, {-0.2, 0.24}}}
    };
    const auto id = scene.add_pod(
        geometry,
        midpoint_meters + 0.95 * outward - 0.45 * tangent,
        -approach.closing_speed_meters_per_sec * outward +
            approach.transverse_speed_meters_per_sec * tangent,
        std::atan2(outward.y, outward.x)
    );
    scene.world.apply_rigid_increment(id, {}, approach.spin_rad_per_s);
    const physics::AssemblySteps gravity{{id, {{}, {10}, {-8.0 * outward}}}};

    std::optional<double> first_impact_ut_sec;
    double sampled_depth_meters = 0;
    double rebound_speed_meters_per_sec = 0;
    int world_steps = 0;
    int impacts = 0;
    for (int i = 0; i < 8; ++i) {
      scene.advance(gravity);
      world_steps += scene.world.last_world_steps();
      for (const auto &sample : scene.world.take_contact_samples()) {
        for (const auto &contact : sample.terrain) {
          if (!contact.first_impact) continue;
          if (!first_impact_ut_sec) first_impact_ut_sec = contact.ut_sec;
          ++impacts;
        }
      }
      const auto part = scene.world.part_state(id, 0);
      for (const auto vertex_meters : geometry.polygons.front()) {
        const auto corner_meters = part.pose.position_meters + vertex_meters.rotate(part.pose.angle_rad);
        sampled_depth_meters = std::max(
            sampled_depth_meters, (midpoint_meters - corner_meters).dot(outward)
        );
      }
      if (first_impact_ut_sec)
        rebound_speed_meters_per_sec =
            std::max(rebound_speed_meters_per_sec, part.velocity_m_per_s.dot(outward));
    }
    REQUIRE(first_impact_ut_sec);
    CAPTURE(*first_impact_ut_sec, sampled_depth_meters, rebound_speed_meters_per_sec, world_steps);
    CHECK(impacts == 1);
    CHECK(*first_impact_ut_sec < 0.04);
    CHECK(sampled_depth_meters < 0.2);
    CHECK(rebound_speed_meters_per_sec < approach.closing_speed_meters_per_sec);
    CHECK(world_steps > 8);
  }
}

TEST_CASE("A tall pod tips onto its side and rests on uneven ground") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto segments = scene.world.terrain_segments();
  const auto segment = std::ranges::find_if(segments, [](const auto &value) {
    return value.id.index == 0;
  });
  REQUIRE(segment != segments.end());
  const auto center_meters = (segment->first_meters + segment->second_meters) / 2;
  const auto edge_meters = segment->second_meters - segment->first_meters;
  const auto outward = -1.0 * edge_meters.perpendicular() / edge_meters.length();
  const auto upright_rad = std::atan2(outward.y, outward.x);
  const physics::PartColliders geometry{
      .polygons = {{{-1.1, -0.18}, {1.1, -0.18}, {1.1, 0.18}, {-1.1, 0.18}}}
  };
  const auto id = scene.add_pod(
      geometry, center_meters + 1.15 * outward, -0.7 * outward, upright_rad + 0.48
  );
  const physics::AssemblySteps gravity{{id, {{}, {10}, {-8.0 * outward}}}};
  for (int i = 0; i < 320; ++i) scene.advance(gravity);
  const auto state = scene.world.part_state(id, 0);
  CHECK(std::abs(std::cos(state.pose.angle_rad - upright_rad)) < 0.5);
  CHECK(state.velocity_m_per_s.length() < 0.15);
  CHECK(std::abs(state.angular_velocity_rad_per_s) < 0.15);
  CHECK(scene.world.has_sustained_support(id));
}

TEST_CASE("A craft resting on another craft has sustained support") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto segments = scene.world.terrain_segments();
  const auto segment = std::ranges::find_if(segments, [](const auto &value) {
    return value.id.index == 0;
  });
  REQUIRE(segment != segments.end());
  const auto center_meters = (segment->first_meters + segment->second_meters) / 2;
  const auto edge_meters = segment->second_meters - segment->first_meters;
  const auto outward = -1.0 * edge_meters.perpendicular() / edge_meters.length();
  const auto angle_rad = std::atan2(outward.y, outward.x);
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.35}, {0.5, -0.35}, {0.5, 0.35}, {-0.5, 0.35}}}
  };
  const auto lower = scene.add_pod(geometry, center_meters + 0.5 * outward, {}, angle_rad);
  const auto upper = scene.add_pod(geometry, center_meters + 1.55 * outward, {}, angle_rad);
  const physics::AssemblySteps gravity{
      {lower, {{}, {10}, {-8.0 * outward}}}, {upper, {{}, {10}, {-8.0 * outward}}}
  };
  for (int i = 0; i < 160; ++i) scene.advance(gravity);
  CHECK(scene.world.has_touching_contacts(lower, upper));
  CHECK(scene.world.has_sustained_support(lower));
  CHECK(scene.world.has_sustained_support(upper));
  CHECK(scene.world.last_world_steps() == 1);
}

TEST_CASE("Craft supported by another craft stay in the shared surface solver") {
  TerrainWorld terrain;
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  terrain.world.prepare_terrain(terrain.body, terrain.profile, ranges, ranges);
  const auto segments = terrain.world.terrain_segments();
  const Vec2d frame_offset_meters{TerrainWorld::radius_meters, 0};
  const auto segment = std::ranges::min_element(segments, {}, [&](const auto &value) {
    const auto midpoint_meters =
        frame_offset_meters + (value.first_meters + value.second_meters) / 2;
    const auto edge_meters = value.second_meters - value.first_meters;
    return std::abs(midpoint_meters.dot(edge_meters)) /
           (midpoint_meters.length() * edge_meters.length());
  });
  REQUIRE(segment != segments.end());
  const auto midpoint_meters =
      Vec2d{TerrainWorld::radius_meters, 0} + (segment->first_meters + segment->second_meters) / 2;
  const auto tangent = segment->second_meters - segment->first_meters;
  const auto outward = -tangent.perpendicular() / tangent.length();
  const auto angle_rad = std::atan2(outward.y, outward.x);
  const std::array geometry{
      physics::PartColliders{.polygons = {{{-0.5, -0.35}, {0.5, -0.35}, {0.5, 0.35}, {-0.5, 0.35}}}}
  };
  Universe universe({
      .bodies = {{"Planet", TerrainWorld::radius_meters, 8, 1e30, {}}},
      .physics = {.enabled = true},
  });
  const auto add = [&](double clearance_meters) {
    return universe.add_craft(
        {"Pod",
         craft::CraftOrbitState{"Planet", {midpoint_meters + clearance_meters * outward, {}}, 0},
         {angle_rad, 0},
         {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
        {{"Pod", "Pod", 10, true, {}, {}, geometry.front()}}
    );
  };
  const auto lower = add(0.5);
  const auto upper = add(1.51);
  test::UniversePhysicsAccess::enable(
      universe, lower, lower, geometry, {5, 4, 0.6f, 0.6f}, {100, 10}, 4
  );
  test::UniversePhysicsAccess::add(universe, upper, geometry, {5, 4, 0.6f, 0.6f});
  REQUIRE(test::UniversePhysicsAccess::transfer_frame(universe, lower, "Planet"));
  test::UniversePhysicsAccess::resident(universe, lower).surface_admitted = true;
  for (int i = 0; i < 240 && !universe.craft_has_sustained_support(upper); ++i) {
    const auto result = test::UniverseTickAccess::tick(universe, 0.01);
    INFO((result.blocked ? result.blocked->detail : ""));
    REQUIRE_FALSE(result.blocked);
  }
  const auto *shared = test::UniversePhysicsAccess::neighborhood(universe, upper);
  CAPTURE(static_cast<bool>(shared), static_cast<bool>(universe.landed_state(lower)));
  REQUIRE(universe.craft_has_sustained_support(upper));
  CHECK_FALSE(universe.landed_state(upper));
  CHECK_FALSE(universe.landed_state(lower));
  const auto *world = test::UniversePhysicsAccess::neighborhood(universe, upper);
  REQUIRE(world);
  CHECK(world->has_touching_contacts(lower, upper));
}

TEST_CASE("Compound support crosses the longitude seam after a chain recenter") {
  TerrainWorld scene{CollisionRepresentation::compound};
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto segments = scene.world.terrain_segments();
  const auto last_index = scene.profile.sample_count() - 1;
  const auto last = std::ranges::find_if(segments, [&](const auto &value) {
    return value.id.index == last_index;
  });
  const auto first = std::ranges::find_if(segments, [](const auto &value) {
    return value.id.index == 0;
  });
  REQUIRE(last != segments.end());
  REQUIRE(first != segments.end());
  const auto edge_meters = first->second_meters - last->first_meters;
  const auto tangent = edge_meters / edge_meters.length();
  const auto outward = -1.0 * tangent.perpendicular();
  const auto angle_rad = std::atan2(outward.y, outward.x);
  const auto seam_meters = first->first_meters;
  const auto state = scene.world.snapshot().from_local(
      scene.universe.orbital_origins(),
      {seam_meters - 0.65 * tangent + 1.05 * outward, {}},
      scene.origin
  );
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.22}, {0.5, -0.22}, {0.5, 0.22}, {-0.5, 0.22}}}
  };
  const auto id = scene.universe.add_craft(
      {"Stack",
       craft::CraftOrbitState{"Planet", state.state, state.epoch},
       {angle_rad, 0},
       {{"Pod", "base", "Base", {}, 0, {}, {}}, {"Pod", "top", "Top", {1, 0}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  const std::array colliders{geometry, geometry};
  scene.world.add_craft(scene.universe.craft(id), state, colliders, {5, 4, 0.6f, 0.6f});
  const physics::AssemblySteps gravity{{id, {{}, {10, 10}, {-8.0 * outward, -8.0 * outward}}}};
  for (int i = 0; i < 130; ++i) scene.advance(gravity);
  REQUIRE(scene.world.has_sustained_support(id));

  scene.advance(gravity, {4001, 0});
  REQUIRE(scene.world.has_sustained_support(id));
  std::set<std::int64_t> contacted;
  std::set<std::string> contact_parts;
  for (int i = 0; i < 450; ++i) {
    const auto motion = scene.world.assembly_motion(id).center_of_mass;
    scene.world.apply_rigid_increment(id, (0.35 - motion.velocity.dot(tangent)) * tangent, 0);
    scene.advance(gravity);
    for (const auto &sample : scene.world.take_contact_samples()) {
      for (const auto &point : sample.terrain) {
        if (point.normal_impulse_newton_sec <= 0) continue;
        CHECK_FALSE(point.first_impact);
        contact_parts.insert(point.part.part.value());
        contacted.insert(point.terrain.index);
      }
    }
  }
  CHECK(contacted.contains(last_index));
  CHECK(contacted.contains(0));
  CHECK(contact_parts.contains("base"));
  CHECK(std::ranges::all_of(contact_parts, [](const auto &part) {
    return part == "base" || part == "top";
  }));
  CHECK(scene.world.has_sustained_support(id));
}

TEST_CASE("Terrain retirement retains occupied chunks after coverage moves") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.01, 0.01}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto radius_meters = scene.profile.radius_m() + scene.profile.elevation(0) + 0.4;
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}
  };
  const orbit::StateVectors state{
      {radius_meters, 0}, {-1, 2 * std::numbers::pi * radius_meters / 100}
  };
  const auto id = scene.universe.add_craft(
      {"Pod",
       craft::CraftOrbitState{"Planet", state, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  scene.world.add_craft(
      scene.universe.craft(id),
      {0, state, scene.origin},
      std::span(&geometry, 1),
      {5, 4, 0.6f, 0.6f}
  );
  scene.advance({{id, {{}, {10}, {{}}}}});
  REQUIRE(scene.world.has_touching_contacts(id));
  scene.world.prepare_terrain(scene.body, scene.profile, {}, {});
  CHECK(scene.world.has_terrain());
  CHECK(scene.world.has_touching_contacts(id));
  scene.world.remove_craft(id);
  scene.world.prepare_terrain(scene.body, scene.profile, {}, {});
  CHECK_FALSE(scene.world.has_terrain());
}


TEST_CASE("Terrain contact refinement preserves segment history across a solver retry") {
  TerrainWorld scene;
  const std::array ranges{TerrainInterval{-0.02, 0.02}};
  scene.world.prepare_terrain(scene.body, scene.profile, ranges, ranges);
  const auto radius_meters = scene.profile.radius_m() + scene.profile.elevation(0) + 0.6;
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}
  };
  const orbit::StateVectors state{
      {radius_meters, 0}, {-30, 2 * std::numbers::pi * radius_meters / 100}
  };
  const auto id = scene.universe.add_craft(
      {"Pod",
       craft::CraftOrbitState{"Planet", state, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  scene.world.add_craft(
      scene.universe.craft(id),
      {0, state, scene.origin},
      std::span(&geometry, 1),
      {5, 4, 0.6f, 0.6f}
  );
  const auto saved = scene.world.save_for_rollback();
  const auto run = [&] {
    const auto step = scene.frame.prepare_step(0.02);
    const physics::AssemblySteps inputs{{id, {{}, {10}, {{}}}}};
    (void)scene.world.step_in_frame(
        inputs,
        step.motion().end(),
        [&](double ut_sec) { return step.snapshot_at(ut_sec); },
        4,
        false
    );
    CHECK(scene.world.last_world_steps() > 1);
    std::vector<TerrainContact> contacts;
    for (auto &sample : scene.world.take_contact_samples()) {
      CHECK(sample.impulses.empty());
      CHECK(sample.nearby.empty());
      contacts.insert(contacts.end(), sample.terrain.begin(), sample.terrain.end());
    }
    return contacts;
  };
  const auto expected = run();
  REQUIRE_FALSE(expected.empty());
  scene.profile.evict();
  scene.world.restore(saved);
  const auto retried = run();
  REQUIRE(retried.size() == expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    CHECK(retried[i].terrain == expected[i].terrain);
    CHECK(retried[i].terrain.body == scene.body);
    CHECK(retried[i].part.part == expected[i].part.part);
    CHECK(retried[i].ut_sec == expected[i].ut_sec);
    CHECK(retried[i].continued == expected[i].continued);
    CHECK(retried[i].first_impact == expected[i].first_impact);
    CHECK(retried[i].sustained_support == expected[i].sustained_support);
    CHECK(retried[i].normal_impulse_newton_sec == expected[i].normal_impulse_newton_sec);
  }
}

TEST_CASE(
    "A passive approach steps against installed terrain before analytic coast can skip contact"
) {
  TerrainWorld scene;
  double longitude_rad = 0;
  double smallest_variation_meters = std::numeric_limits<double>::infinity();
  for (int i = -100; i <= 100; ++i) {
    const double candidate = -0.4 + 2 * std::numbers::pi * i / scene.profile.sample_count();
    const double elevation_meters = scene.profile.elevation(candidate);
    const double variation_meters = std::max(
        std::abs(scene.profile.elevation(candidate - 0.003) - elevation_meters),
        std::abs(scene.profile.elevation(candidate + 0.003) - elevation_meters)
    );
    if (variation_meters < smallest_variation_meters) {
      smallest_variation_meters = variation_meters;
      longitude_rad = candidate;
    }
  }
  const double radius_meters =
      scene.profile.radius_m() + scene.profile.elevation(longitude_rad) + 2.0;
  const Vec2d position = Vec2d{radius_meters, 0}.rotate(longitude_rad);
  const Vec2d velocity =
      Vec2d{-10, 2 * std::numbers::pi * radius_meters / 100}.rotate(longitude_rad);
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}
  };
  Universe universe{{.bodies = {{"Planet", 1000, 8, 100, {}}}, .physics = {.enabled = true}}};
  const auto id = universe.add_craft(
      {"Pod",
       craft::CraftOrbitState{"Planet", {position, velocity}, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  const auto result = test::UniverseTickAccess::tick(universe, 0.23);
  REQUIRE_FALSE(result.blocked);
  CHECK(std::ranges::any_of(result.facts, [&](const TickFact &fact) {
    const auto *contact = std::get_if<TerrainContact>(&fact);
    return contact && contact->part.craft == id && contact->terrain.body == scene.body &&
           contact->normal_impulse_newton_sec > 0;
  }));
  CHECK(std::ranges::none_of(result.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact) || std::holds_alternative<WarpChanged>(fact);
  }));

  const auto *resident = test::UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(resident);
  for (int i = 0; i < 200 && !resident->has_touching_contacts(id); ++i) {
    REQUIRE_FALSE(test::UniverseTickAccess::tick(universe, 0.005).blocked);
    resident = test::UniversePhysicsAccess::neighborhood(universe, id);
    REQUIRE(resident);
  }
  REQUIRE(resident->has_touching_contacts(id));
  SECTION("resting craft stays quiet") {
    const auto at_rest = [&] {
      if (universe.landed_state(id)) return true;
      const auto part = resident->part_state(id, 0);
      return universe.craft_has_sustained_support(id) && part.velocity_m_per_s.length() < 0.05 &&
             std::abs(part.angular_velocity_rad_per_s) < 0.05;
    };
    for (int i = 0; i < 1000 && !at_rest(); ++i) {
      REQUIRE_FALSE(test::UniverseTickAccess::tick(universe, 0.01).blocked);
      resident = test::UniversePhysicsAccess::neighborhood(universe, id);
      REQUIRE((resident || universe.landed_state(id)));
    }
    REQUIRE(at_rest());
    for (int i = 0; i < 50; ++i) {
      const auto rest = test::UniverseTickAccess::tick(universe, 0.01);
      REQUIRE_FALSE(rest.blocked);
      for (const auto &fact : rest.facts) {
        CHECK_FALSE(std::holds_alternative<TerrainContact>(fact));
        CHECK_FALSE(std::holds_alternative<EncounterReforecast>(fact));
        CHECK_FALSE(std::holds_alternative<WarpChanged>(fact));
        CHECK_FALSE(std::holds_alternative<SurfaceGrouping>(fact));
      }
    }
  }

  SECTION("departure follows surface admission hysteresis") {
    auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
    const auto &frame = resident->snapshot();
    const auto outward = frame.origin_offset_meters.rotate(-frame.orientation_rad) +
                         resident->assembly_motion(id).center_of_mass.position;
    const auto part_angle_rad = resident->part_state(id, 0).pose.angle_rad;
    craft.newtonian().apply_force_at_part(
        0, {}, (5000 / outward.length()) * outward.rotate(-part_angle_rad)
    );
    const auto departure = test::UniverseTickAccess::tick(universe, 0.42);
    REQUIRE_FALSE(departure.blocked);
    CHECK(std::ranges::any_of(departure.facts, [](const TickFact &fact) {
      const auto *admission = std::get_if<SurfaceAdmission>(&fact);
      return admission && admission->decision == SurfaceAdmission::Decision::retain;
    }));
    const auto release = test::UniverseTickAccess::tick(universe, 0.01);
    INFO((release.blocked ? release.blocked->detail : ""));
    REQUIRE_FALSE(release.blocked);
    const auto released_surface = [](const TickFact &fact) {
      const auto *admission = std::get_if<SurfaceAdmission>(&fact);
      return admission && admission->decision == SurfaceAdmission::Decision::release;
    };
    CHECK(
        (std::ranges::any_of(departure.facts, released_surface) ||
         std::ranges::any_of(release.facts, released_surface))
    );
  }
}

} // namespace
