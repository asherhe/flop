#include <algorithm>
#include <array>
#include <numbers>
#include <ranges>
#include <set>

#include <catch2/catch_test_macros.hpp>

#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/surface_frame.hpp"
#include "flop/world/universe.hpp"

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
  physics::PhysicsNeighborhood world{universe.orbital_origins(), frame.snapshot()};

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

} // namespace
