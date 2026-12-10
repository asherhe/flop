#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>

#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/ref_frame.hpp"
#include "flop/view/trajectory_path.hpp"

namespace {

using flop::Vec2d;
using namespace flop::orbit;
using flop::view::OrbitMarkerKind;
using flop::view::sample_trajectory_paths;
using flop::view::TrajectoryMarker;

constexpr double planet_mu = 1e8;
constexpr double orbit_radius = 10'000;
constexpr double orbit_speed = 100;
constexpr OrbitState circular_orbit{0, {{orbit_radius, 0}, {0, orbit_speed}}};

} // namespace

TEST_CASE("Trajectory samples stop at the verified end of an open patch") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.frame_id = frames.frame_id("planet");
  OrbitPatchSegments coverage{{{seed, 10, 140}}, 120};
  const auto resolved = sample_trajectory_paths(coverage, frames, 25);
  REQUIRE(resolved.size() == 1);
  REQUIRE_FALSE(resolved.front().closed);
  const auto &samples = resolved.front().samples;
  REQUIRE(samples.front().ut_sec == 25);
  REQUIRE(samples.back().ut_sec == 120);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto &sample = samples[i];
    if (i != 0) CHECK(samples[i - 1].ut_sec < sample.ut_sec);
    const auto position = seed.state.position.rotate(sample.ut_sec * orbit_speed / orbit_radius);
    CHECK(sample.position_meters.approx(position));
  }

  coverage.endpoint_resolved = false;
  const auto unresolved = sample_trajectory_paths(coverage, frames, 25);
  REQUIRE(unresolved.size() == 1);
  CHECK(unresolved.front().samples.back().ut_sec == std::nextafter(120.0, 25.0));
  CHECK(sample_trajectory_paths(coverage, frames, 120).empty());
}

TEST_CASE("Adaptive sampling closes a covered orbit once and resolves its curvature") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.frame_id = frames.frame_id("planet");
  const double period = 2.0 * std::numbers::pi * orbit_radius / orbit_speed;
  const double horizon = 4.0 * period;
  const OrbitPatchSegments coverage{{{seed, 0, horizon}}, horizon};
  const auto paths = sample_trajectory_paths(coverage, frames, 0);
  REQUIRE(paths.size() == 1);
  REQUIRE(paths.front().closed);
  CHECK(paths.front().markers.empty());
  const auto &samples = paths.front().samples;
  REQUIRE(samples.size() > 8);
  CHECK(samples.size() <= 1025);
  CHECK(std::abs(samples.back().ut_sec - period) < 1e-9);
  CHECK(samples.back().position_meters == samples.front().position_meters);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const auto &previous = samples[i - 1];
    const auto &next = samples[i];
    const double mid_ut = std::midpoint(previous.ut_sec, next.ut_sec);
    const Vec2d true_mid = seed.state.position.rotate(mid_ut * orbit_speed / orbit_radius);
    const Vec2d chord_mid = (previous.position_meters + next.position_meters) * 0.5;
    CHECK((true_mid - chord_mid).length() <= orbit_radius * 2e-4);
  }
}

TEST_CASE("Map trajectory paths retain their native frames across predicted SOI changes") {
  const RefFrameManager frames({
      {"planet", planet_mu, {}, {}, 0},
      {"moon", 5e4, "planet", circular_orbit, 150},
  });
  const auto planet = frames.frame_id("planet");
  const auto moon = frames.frame_id("moon");
  const OrbitState seed{0, {{orbit_radius + 75, -600}, {0, 140}}, planet};
  const auto coverage = build_patches(frames, seed, 1, 60);
  const auto paths = sample_trajectory_paths(coverage, frames, 1);
  REQUIRE(paths.size() == 3);
  CHECK(paths[0].frame == planet);
  CHECK(paths[1].frame == moon);
  CHECK(paths[2].frame == planet);
  for (std::size_t i = 1; i < paths.size(); ++i) {
    const auto &before = paths[i - 1];
    const auto &after = paths[i];
    const auto &start = after.samples.front();
    const auto &end = before.samples.back();
    REQUIRE(start.ut_sec == end.ut_sec);
    const auto offset = frames.offset(after.frame, before.frame, start.ut_sec).position;
    CHECK((start.position_meters + offset).approx(end.position_meters));
    const auto expected = i == 1 ? OrbitMarkerKind::soi_capture : OrbitMarkerKind::soi_escape;
    const auto crossing = std::ranges::find(before.markers, expected, &TrajectoryMarker::kind);
    REQUIRE(crossing != before.markers.end());
    CHECK(crossing->sample.ut_sec == end.ut_sec);
    CHECK(crossing->sample.position_meters == end.position_meters);
    CHECK(std::ranges::none_of(after.markers, [&](const auto &marker) {
      return (marker.kind == OrbitMarkerKind::soi_capture ||
              marker.kind == OrbitMarkerKind::soi_escape) &&
             marker.sample.ut_sec == start.ut_sec;
    }));
  }

  const auto last_verified = coverage.patches[1].begin_ut;
  OrbitPatchSegments unresolved{
      {coverage.patches.front(), coverage.patches[1]}, last_verified, false
  };
  const auto prefix = sample_trajectory_paths(unresolved, frames, 1);
  REQUIRE(prefix.size() == 1);
  CHECK(std::ranges::none_of(prefix.front().markers, [](const auto &marker) {
    return marker.kind == OrbitMarkerKind::soi_capture ||
           marker.kind == OrbitMarkerKind::soi_escape;
  }));
}
