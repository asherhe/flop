#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/view/trajectory_path.hpp"

TEST_CASE("A default trajectory path is open") {
  constexpr auto default_path_is_closed = [] {
    flop::view::TrajectoryPath path;
    return path.closed;
  };
  CHECK_FALSE(default_path_is_closed());
  static_assert(!default_path_is_closed());
}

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

TEST_CASE("The open conic lookback ends at the first SOI boundary") {
  const OriginHierarchy origins(
      {{"planet", planet_mu, {}, {}, 0}, {"moon", 5e4, "planet", circular_orbit, 150}}
  );
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const OrbitState captured{0, {{145, 0}, {-100, 1}}, moon};
  const auto entered = flop::view::sample_trajectory_lookback(origins, captured, 48);
  REQUIRE(entered.size() >= 2);
  CHECK(entered.front().ut_sec < captured.epoch);
  CHECK(entered.front().position_meters.length() == Catch::Approx(150));
  CHECK(entered.back().position_meters == captured.state.position);

  const OrbitState escaped{0, {{orbit_radius + 155, 0}, {300, orbit_speed}}, planet};
  const auto departed = flop::view::sample_trajectory_lookback(origins, escaped, 48);
  REQUIRE(departed.size() >= 2);
  CHECK(departed.front().ut_sec < escaped.epoch);
  const auto moon_at_edge = origins.offset(moon, planet, departed.front().ut_sec).position;
  CHECK(
      (departed.front().position_meters - moon_at_edge).length() == Catch::Approx(150).margin(1e-4)
  );
  CHECK(departed.back().position_meters == escaped.state.position);
}

TEST_CASE("Trajectory samples stop at the verified end of an open patch") {
  const OriginHierarchy origins({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.origin_id = origins.origin_id("planet");
  OrbitPatchSegments coverage{{{seed, 10, 140}}, 120};
  const auto resolved = sample_trajectory_paths(coverage, origins, 25).paths;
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
  const auto unresolved = sample_trajectory_paths(coverage, origins, 25).paths;
  REQUIRE(unresolved.size() == 1);
  CHECK(unresolved.front().samples.back().ut_sec == std::nextafter(120.0, 25.0));
  CHECK(sample_trajectory_paths(coverage, origins, 120).paths.empty());
}

TEST_CASE("A radial trajectory retains its degenerate apsis marker") {
  const OriginHierarchy origins({{"planet", 1, {}, {}, 0}});
  const auto planet = origins.origin_id("planet");
  const OrbitState seed{0, {{1, 0}, {0, 0}}, planet};
  const double end = geometry(1, seed).period;
  const OrbitPatchSegments coverage{{{seed, 0, end}}, end};
  const auto paths = sample_trajectory_paths(coverage, origins, 0).paths;
  REQUIRE(paths.size() == 1);
  const auto marker =
      std::ranges::find(paths.front().markers, OrbitMarkerKind::periapsis, &TrajectoryMarker::kind);
  REQUIRE(marker != paths.front().markers.end());
  CHECK(marker->sample.position_meters == Vec2d{});
  CHECK(marker->sample.ut_sec == Catch::Approx(end / 2));
  CHECK(paths.front().samples.back().ut_sec == end);
}

TEST_CASE("Near-radial path samples follow the propagated curve") {
  constexpr double mu = 8.82e13;
  const OriginHierarchy origins({{"planet", mu, {}, {}, 0}});
  const auto planet = origins.origin_id("planet");
  const OrbitState seed{0, {{3e6, 0}, {-1000, 1}}, planet};
  const double end = geometry(mu, seed).period;
  const OrbitPatchSegments coverage{{{seed, 0, end}}, end};
  const auto paths = sample_trajectory_paths(coverage, origins, 0).paths;
  REQUIRE(paths.size() == 1);
  const auto &samples = paths.front().samples;
  REQUIRE(samples.size() >= 2);
  CHECK(samples.front().ut_sec == 0);
  CHECK(samples.back().ut_sec == end);
  const UniversalPropagator propagator(mu, seed);
  for (int i = 1; i < 500; ++i) {
    const double ut = end * i / 500;
    const auto next =
        std::ranges::upper_bound(samples, ut, {}, &flop::view::TrajectorySample::ut_sec);
    REQUIRE(next != samples.end());
    const auto previous = std::prev(next);
    const auto chord = next->position_meters - previous->position_meters;
    const auto offset = propagator.position_at(ut) - previous->position_meters;
    const double length_squared = chord.dot(chord);
    const double fraction =
        length_squared > 0 ? std::clamp(offset.dot(chord) / length_squared, 0.0, 1.0) : 0;
    CHECK((offset - fraction * chord).length() < 20);
  }
}

TEST_CASE("A verified crossing on a later revolution retains its time and position") {
  const OriginHierarchy origins(
      {{"planet", planet_mu, {}, {}, 0}, {"moon", 5e4, "planet", circular_orbit, 150}}
  );
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const auto seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, 0.1, 0, 0}, planet);
  const double period = geometry(planet_mu, seed).period;
  const double crossing_ut = 2.375 * period;
  const UniversalPropagator propagator(planet_mu, seed);
  const auto crossing = propagator.state_at(crossing_ut);
  const auto offset = origins.offset(planet, moon, crossing_ut);
  const OrbitState destination{
      crossing_ut, {crossing.position + offset.position, crossing.velocity + offset.velocity}, moon
  };
  const OrbitPatchSegments coverage{
      {{seed, 0, crossing_ut}, {destination, crossing_ut, crossing_ut + 1}}, crossing_ut + 1
  };
  const auto paths = sample_trajectory_paths(coverage, origins, 0).paths;
  REQUIRE(paths.size() == 2);
  CHECK_FALSE(paths.front().closed);
  const auto &samples = paths.front().samples;
  CHECK(samples.back().ut_sec == crossing_ut);
  CHECK(samples.back().position_meters == crossing.position);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    CHECK(samples[i - 1].ut_sec < samples[i].ut_sec);
    CHECK((samples[i].position_meters - propagator.position_at(samples[i].ut_sec)).length() < 1e-6);
  }
  const auto marker = std::ranges::find(
      paths.front().markers, OrbitMarkerKind::soi_capture, &TrajectoryMarker::kind
  );
  REQUIRE(marker != paths.front().markers.end());
  CHECK(marker->sample.ut_sec == crossing_ut);
  CHECK(marker->sample.position_meters == crossing.position);

  const auto open_seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, 1.6, 0, 0}, planet);
  const UniversalPropagator open_propagator(planet_mu, open_seed);
  const OrbitPatchSegments open_coverage{{{open_seed, -800, 800}}, 560};
  const auto open = sample_trajectory_paths(open_coverage, origins, -620).paths;
  REQUIRE(open.size() == 1);
  REQUIRE_FALSE(open.front().closed);
  REQUIRE(open.front().samples.size() >= 3);
  const auto &interior = open.front().samples[open.front().samples.size() / 2];
  CHECK(interior.ut_sec > -620);
  CHECK(interior.ut_sec < 560);
  CHECK((interior.position_meters - open_propagator.position_at(interior.ut_sec)).length() < 1e-6);
}

TEST_CASE("Map trajectory paths retain their native frames across predicted SOI changes") {
  const OriginHierarchy origins({
      {"planet", planet_mu, {}, {}, 0},
      {"moon", 5e4, "planet", circular_orbit, 150},
  });
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const OrbitState seed{0, {{orbit_radius + 75, -600}, {0, 140}}, planet};
  const auto coverage = build_patches(origins, seed, 1, 60);
  const auto paths = sample_trajectory_paths(coverage, origins, 1).paths;
  REQUIRE(paths.size() == 3);
  CHECK(paths[0].origin_id == planet);
  CHECK(paths[1].origin_id == moon);
  CHECK(paths[2].origin_id == planet);
  for (std::size_t i = 1; i < paths.size(); ++i) {
    const auto &before = paths[i - 1];
    const auto &after = paths[i];
    const auto &start = after.samples.front();
    const auto &end = before.samples.back();
    REQUIRE(start.ut_sec == end.ut_sec);
    const auto offset = origins.offset(after.origin_id, before.origin_id, start.ut_sec).position;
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
  const auto prefix = sample_trajectory_paths(unresolved, origins, 1).paths;
  REQUIRE(prefix.size() == 1);
  CHECK(std::ranges::none_of(prefix.front().markers, [](const auto &marker) {
    return marker.kind == OrbitMarkerKind::soi_capture ||
           marker.kind == OrbitMarkerKind::soi_escape;
  }));
}

TEST_CASE("A same-time SOI chain exposes all verified crossing relationships") {
  const OriginHierarchy origins({
      {"planet", planet_mu, {}, {}, 0},
      {"moon", 5e4, "planet", circular_orbit, 150},
      {"submoon", 5, "moon", OrbitState{0, {{75, 0}, {0, 25}}}, 5},
  });
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const auto submoon = origins.origin_id("submoon");
  const OrbitState initial{0, {{orbit_radius + 75, -600}, {0, 140}}, planet};
  const OrbitState transient{5, {{75, -40}, {0, 40}}, moon};
  const OrbitState destination{5, {{8, 0}, {0, 1}}, submoon};
  const OrbitPatchSegments coverage{{{initial, 0, 5}, {transient, 5, 5}, {destination, 5, 10}}, 10};
  for (const double begin : {0.0, 5.0}) {
    const auto sampled = sample_trajectory_paths(coverage, origins, begin);
    REQUIRE(sampled.paths.size() == (begin == 0 ? 2 : 1));
    const auto &markers = sampled.paths.front().markers;
    std::vector<flop::view::SoiCrossing> crossings;
    for (const auto &marker : markers) {
      if (!marker.crossing) continue;
      CHECK(marker.sample.ut_sec == 5);
      crossings.push_back(*marker.crossing);
    }
    REQUIRE(crossings.size() == 2);
    CHECK(crossings[0] == flop::view::SoiCrossing{planet, moon});
    CHECK(crossings[1] == flop::view::SoiCrossing{moon, submoon});
  }
}
