#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>

#include <catch2/catch_approx.hpp>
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

TEST_CASE("Viewport clipping separates reentries and excludes the stroke margin from visible UT") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  const auto planet = frames.frame_id("planet");
  const flop::view::OrthographicProjection projection{{200, 100}, 1};
  const flop::view::TrajectoryPath path{
      planet, {{0, {-200, 0}}, {4, {200, 0}}, {5, {200, 20}}, {9, {-200, 20}}}, false
  };
  std::vector<std::vector<Vec2d>> strips;
  const auto visible =
      flop::view::draw_trajectory_path(path, frames, planet, {}, projection, 2, strips);
  REQUIRE(visible.size() == 2);
  CHECK(visible[0].begin_ut == 1);
  CHECK(visible[0].end_ut == 3);
  CHECK(visible[1].begin_ut == 6);
  CHECK(visible[1].end_ut == 8);
  REQUIRE(strips.size() == 2);
  for (const auto &strip : strips) {
    REQUIRE(strip.size() == 4);
    for (const auto point : strip) {
      CHECK(point.x >= -4);
      CHECK(point.x <= 204);
    }
  }
  strips.clear();
  const auto edge =
      flop::view::draw_trajectory_path(path, frames, planet, {0, 50.5}, projection, 2, strips);
  CHECK(edge.empty());
  CHECK(strips.size() == 1);
  strips.clear();
  CHECK(
      flop::view::draw_trajectory_path(path, frames, planet, {0, 100}, projection, 2, strips)
          .empty()
  );
  CHECK(strips.empty());

  const flop::view::TrajectoryPath tangent{planet, {{0, {-150, 0}}, {1, {-50, 100}}}, false};
  CHECK(
      flop::view::draw_trajectory_path(tangent, frames, planet, {}, projection, 2, strips).empty()
  );
  CHECK(strips.size() == 1);
}

TEST_CASE("A moving primary can bring a displaced arc into view between offscreen endpoints") {
  const RefFrameManager frames({
      {"planet", planet_mu, {}, {}, 0},
      {"moon", 5e4, "planet", circular_orbit, 150},
  });
  const auto planet = frames.frame_id("planet");
  const auto moon = frames.frame_id("moon");
  const double half_period = std::numbers::pi * orbit_radius / orbit_speed;
  const flop::view::TrajectoryPath path{moon, {{0, {100, 0}}, {half_period, {100, 0}}}, false};
  const flop::view::OrthographicProjection projection{{200, 100}, 1};
  const Vec2d origin{-100, -orbit_radius};
  std::vector<std::vector<Vec2d>> strips;
  const auto visible =
      flop::view::draw_trajectory_path(path, frames, planet, origin, projection, 2, strips);
  REQUIRE(visible.size() == 1);
  CHECK(visible.front().begin_ut < half_period * 0.5);
  CHECK(visible.front().end_ut > half_period * 0.5);
  REQUIRE(strips.size() == 1);
  REQUIRE(strips.front().size() >= 6);
  strips.clear();
  const auto local = origin + frames.offset(moon, planet, 0).position;
  CHECK(flop::view::draw_trajectory_path(path, frames, moon, local, projection, 2, strips).empty());
  CHECK(strips.empty());
}

TEST_CASE("The open conic lookback ends at the first SOI boundary") {
  const RefFrameManager frames(
      {{"planet", planet_mu, {}, {}, 0}, {"moon", 5e4, "planet", circular_orbit, 150}}
  );
  const auto planet = frames.frame_id("planet");
  const auto moon = frames.frame_id("moon");
  const OrbitState captured{0, {{145, 0}, {-100, 1}}, moon};
  const auto entered = flop::view::sample_trajectory_lookback(frames, captured, 48);
  REQUIRE(entered.size() >= 2);
  CHECK(entered.front().ut_sec < captured.epoch);
  CHECK(entered.front().position_meters.length() == Catch::Approx(150));
  CHECK(entered.back().position_meters == captured.state.position);

  const OrbitState escaped{0, {{orbit_radius + 155, 0}, {300, orbit_speed}}, planet};
  const auto departed = flop::view::sample_trajectory_lookback(frames, escaped, 48);
  REQUIRE(departed.size() >= 2);
  CHECK(departed.front().ut_sec < escaped.epoch);
  const auto moon_at_edge = frames.offset(moon, planet, departed.front().ut_sec).position;
  CHECK(
      (departed.front().position_meters - moon_at_edge).length() == Catch::Approx(150).margin(1e-4)
  );
  CHECK(departed.back().position_meters == escaped.state.position);
}

TEST_CASE("A close rotated view refines a visible arc even when its coarse chord misses the view") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.frame_id = frames.frame_id("planet");
  const double period = geometry(planet_mu, seed).period;
  const OrbitPatchSegments coverage{{{seed, 0, period}}, period};
  const auto paths = sample_trajectory_paths(coverage, frames, 0).paths;
  REQUIRE(paths.size() == 1);
  const auto &path = paths.front();
  const double middle = path.samples[1].ut_sec * 0.5;
  const double angle = middle * orbit_speed / orbit_radius;
  const auto center = seed.state.position.rotate(angle);
  const flop::view::OrthographicProjection projection{{100, 1600}, 200, angle};
  REQUIRE(projection.project(path.samples[0].position_meters - center).x < 0);
  REQUIRE(projection.project(path.samples[1].position_meters - center).x < 0);
  std::vector<std::vector<Vec2d>> strips;
  const auto visible =
      flop::view::draw_trajectory_path(path, frames, seed.frame_id, -center, projection, 2, strips);
  REQUIRE(visible.size() == 1);
  CHECK(visible.front().begin_ut < middle);
  CHECK(visible.front().end_ut > middle);
  REQUIRE(strips.size() == 1);
  const auto &strip = strips.front();
  REQUIRE(strip.size() >= 6);
  for (std::size_t i = 2; i < strip.size(); i += 2) {
    const auto midpoint = (strip[i - 2] + strip[i - 1] + strip[i] + strip[i + 1]) * 0.25;
    const auto radius = (projection.unproject(midpoint) + center).length();
    CHECK(std::abs(radius - orbit_radius) * projection.pixels_per_meter <= 0.25);
  }
}

TEST_CASE("Trajectory samples stop at the verified end of an open patch") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.frame_id = frames.frame_id("planet");
  OrbitPatchSegments coverage{{{seed, 10, 140}}, 120};
  const auto resolved = sample_trajectory_paths(coverage, frames, 25).paths;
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
  const auto unresolved = sample_trajectory_paths(coverage, frames, 25).paths;
  REQUIRE(unresolved.size() == 1);
  CHECK(unresolved.front().samples.back().ut_sec == std::nextafter(120.0, 25.0));
  CHECK(sample_trajectory_paths(coverage, frames, 120).paths.empty());
}

TEST_CASE("Adaptive sampling closes a covered orbit once and resolves its curvature") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  auto seed = circular_orbit;
  seed.frame_id = frames.frame_id("planet");
  const double period = 2.0 * std::numbers::pi * orbit_radius / orbit_speed;
  const double horizon = 4.0 * period;
  const OrbitPatchSegments coverage{{{seed, 0, horizon}}, horizon};
  const auto paths = sample_trajectory_paths(coverage, frames, 0).paths;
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

TEST_CASE("Clipped retrograde samples stay ordered through apoapsis") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  const auto planet = frames.frame_id("planet");
  const auto seed = state_at_epoch_from_elements(planet_mu, 0, {-1e6, 0.6, 0, 0}, planet);
  const double period = geometry(planet_mu, seed).period;
  const double begin = 0.43 * period;
  const double end = 0.55 * period;
  const UniversalPropagator propagator(planet_mu, seed);
  const OrbitPatchSegments coverage{{{seed, begin, end}}, end};
  const auto paths = sample_trajectory_paths(coverage, frames, begin).paths;
  REQUIRE(paths.size() == 1);
  const auto &samples = paths.front().samples;
  REQUIRE(samples.size() > 3);
  CHECK(samples.front().ut_sec == begin);
  CHECK(samples.back().ut_sec == end);
  CHECK(samples.front().position_meters.y < 0);
  CHECK(samples.back().position_meters.y > 0);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    CHECK(samples[i - 1].ut_sec < samples[i].ut_sec);
    CHECK(samples[i - 1].position_meters.cross(samples[i].position_meters) < 0);
    CHECK((samples[i].position_meters - propagator.position_at(samples[i].ut_sec)).length() < 1e-6);
  }
  REQUIRE(paths.front().markers.size() == 1);
  CHECK(paths.front().markers.front().kind == OrbitMarkerKind::apoapsis);
}

TEST_CASE("Adaptive subdivision uses the midpoint in true anomaly") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  const auto planet = frames.frame_id("planet");
  constexpr double eccentricity = 0.6;
  const auto seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, eccentricity, 0, 0}, planet);
  const double period = geometry(planet_mu, seed).period;
  const auto time_at = [&](double angle) {
    const double eccentric =
        2 * std::atan(std::sqrt((1 - eccentricity) / (1 + eccentricity)) * std::tan(angle / 2));
    return period * (eccentric - eccentricity * std::sin(eccentric)) / (2 * std::numbers::pi);
  };
  const double begin = time_at(0.3);
  const double end = time_at(1.0);
  const OrbitPatchSegments coverage{{{seed, begin, end}}, end};
  const auto paths = sample_trajectory_paths(coverage, frames, begin).paths;
  REQUIRE(paths.size() == 1);
  const auto &samples = paths.front().samples;
  REQUIRE(std::ranges::any_of(samples, [&](const auto &sample) {
    return std::abs(sample.ut_sec - time_at(0.65)) < 1e-9 &&
           std::abs(std::atan2(sample.position_meters.y, sample.position_meters.x) - 0.65) < 1e-10;
  }));
}

TEST_CASE("Open conic samples match the timed path through periapsis") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  const auto planet = frames.frame_id("planet");
  for (const double eccentricity : {1.0, 1.00000001, 1.6}) {
    CAPTURE(eccentricity);
    const auto seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, eccentricity, 0, 0}, planet);
    const UniversalPropagator propagator(planet_mu, seed);
    const OrbitPatchSegments coverage{{{seed, -800, 800}}, 560};
    const auto paths = sample_trajectory_paths(coverage, frames, -620).paths;
    REQUIRE(paths.size() == 1);
    const auto &samples = paths.front().samples;
    REQUIRE(samples.size() > 3);
    CHECK(samples.front().ut_sec == -620);
    CHECK(samples.back().ut_sec == 560);
    CHECK_FALSE(paths.front().closed);
    for (std::size_t i = 1; i < samples.size(); ++i) {
      CHECK(samples[i - 1].ut_sec < samples[i].ut_sec);
      CHECK(
          (samples[i].position_meters - propagator.position_at(samples[i].ut_sec)).length() < 1e-6
      );
    }
    REQUIRE(paths.front().markers.size() == 1);
    CHECK(paths.front().markers.front().kind == OrbitMarkerKind::periapsis);
  }
}

TEST_CASE("A verified crossing on a later revolution retains its time and position") {
  const RefFrameManager frames(
      {{"planet", planet_mu, {}, {}, 0}, {"moon", 5e4, "planet", circular_orbit, 150}}
  );
  const auto planet = frames.frame_id("planet");
  const auto moon = frames.frame_id("moon");
  const auto seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, 0.1, 0, 0}, planet);
  const double period = geometry(planet_mu, seed).period;
  const double crossing_ut = 2.375 * period;
  const UniversalPropagator propagator(planet_mu, seed);
  const auto crossing = propagator.state_at(crossing_ut);
  const auto offset = frames.offset(planet, moon, crossing_ut);
  const OrbitState destination{
      crossing_ut, {crossing.position + offset.position, crossing.velocity + offset.velocity}, moon
  };
  const OrbitPatchSegments coverage{
      {{seed, 0, crossing_ut}, {destination, crossing_ut, crossing_ut + 1}}, crossing_ut + 1
  };
  const auto paths = sample_trajectory_paths(coverage, frames, 0).paths;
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
}

TEST_CASE("A verified full lap after an SOI transition fades over its last thirty degrees") {
  const RefFrameManager frames(
      {{"sun", planet_mu, {}, {}, 0}, {"planet", 5e4, "sun", circular_orbit, 150}}
  );
  const auto sun = frames.frame_id("sun");
  const auto planet = frames.frame_id("planet");
  constexpr double crossing = 10;
  for (const auto destination : {sun, planet}) {
    const bool escaping = destination == sun;
    const auto source = escaping ? planet : sun;
    const double mu = frames.frame(destination).gravitational_parameter;
    const double semilatus_rectum = escaping ? orbit_radius : 80;
    for (const double direction : {1.0, -1.0}) {
      CAPTURE(escaping, direction);
      const auto seed = state_at_epoch_from_elements(
          mu, crossing, {direction * std::sqrt(mu * semilatus_rectum), 0.35, 0.2, 1.0}, destination
      );
      const auto offset = frames.offset(destination, source, crossing);
      const OrbitState source_seed{
          crossing,
          {seed.state.position + offset.position, seed.state.velocity + offset.velocity},
          source
      };
      const double end = crossing + geometry(mu, seed).period;
      const OrbitPatchSegments coverage{{{source_seed, 0, crossing}, {seed, crossing, end}}, end};
      const auto paths = sample_trajectory_paths(coverage, frames, 0).paths;
      REQUIRE(paths.size() == 2);
      CHECK_FALSE(paths.front().fade_out_begin_ut);
      const auto marker_kind =
          escaping ? OrbitMarkerKind::soi_escape : OrbitMarkerKind::soi_capture;
      CHECK(std::ranges::any_of(paths.front().markers, [&](const auto &marker) {
        return marker.kind == marker_kind && marker.sample.ut_sec == crossing;
      }));
      const auto &path = paths.back();
      CHECK(path.frame == destination);
      REQUIRE(path.closed);
      REQUIRE(path.fade_out_begin_ut);
      const auto fade_start = std::ranges::find(
          path.samples, *path.fade_out_begin_ut, &flop::view::TrajectorySample::ut_sec
      );
      REQUIRE(fade_start != path.samples.end());
      const auto start = path.samples.front().position_meters;
      const auto fade = fade_start->position_meters;
      CHECK(
          std::atan2(fade.cross(start), fade.dot(start)) ==
          Catch::Approx(direction * std::numbers::pi / 6)
      );

      auto incomplete = coverage;
      incomplete.endpoint_resolved = false;
      CHECK_FALSE(sample_trajectory_paths(incomplete, frames, 0).paths.back().fade_out_begin_ut);
      const OrbitPatchSegments current{{{seed, crossing, end}}, end};
      CHECK_FALSE(
          sample_trajectory_paths(current, frames, crossing).paths.back().fade_out_begin_ut
      );
      auto departing = coverage;
      departing.patches.push_back({source_seed, end, end + 1});
      departing.searched_through = end + 1;
      const auto departing_paths = sample_trajectory_paths(departing, frames, 0).paths;
      REQUIRE(departing_paths.size() == 3);
      CHECK_FALSE(departing_paths[1].fade_out_begin_ut);
    }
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
  const auto paths = sample_trajectory_paths(coverage, frames, 1).paths;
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
  const auto prefix = sample_trajectory_paths(unresolved, frames, 1).paths;
  REQUIRE(prefix.size() == 1);
  CHECK(std::ranges::none_of(prefix.front().markers, [](const auto &marker) {
    return marker.kind == OrbitMarkerKind::soi_capture ||
           marker.kind == OrbitMarkerKind::soi_escape;
  }));
}

TEST_CASE("Map routes draw the current patch and up to six future patches") {
  const RefFrameManager frames({{"planet", planet_mu, {}, {}, 0}});
  const auto planet = frames.frame_id("planet");
  OrbitState seed = circular_orbit;
  seed.frame_id = planet;
  OrbitPatchSegments coverage{{}, 100};
  for (int i = 0; i < 10; ++i)
    coverage.patches.push_back({seed, i * 10.0, (i + 1) * 10.0});

  const auto initial = sample_trajectory_paths(coverage, frames, 0).paths;
  REQUIRE(initial.size() == 7);
  CHECK(initial.back().verified_end_ut == 70);
  REQUIRE(coverage.patch_at(95));

  const auto later = sample_trajectory_paths(coverage, frames, 25).paths;
  REQUIRE(later.size() == 7);
  CHECK(later.front().samples.front().ut_sec == 25);
  CHECK(later.back().verified_end_ut == 90);
}

TEST_CASE("A same-time SOI chain exposes all verified crossing relationships") {
  const RefFrameManager frames({
      {"planet", planet_mu, {}, {}, 0},
      {"moon", 5e4, "planet", circular_orbit, 150},
      {"submoon", 5, "moon", OrbitState{0, {{75, 0}, {0, 25}}}, 5},
  });
  const auto planet = frames.frame_id("planet");
  const auto moon = frames.frame_id("moon");
  const auto submoon = frames.frame_id("submoon");
  const OrbitState initial{0, {{orbit_radius + 75, -600}, {0, 140}}, planet};
  const OrbitState transient{5, {{75, -40}, {0, 40}}, moon};
  const OrbitState destination{5, {{8, 0}, {0, 1}}, submoon};
  const OrbitPatchSegments coverage{{{initial, 0, 5}, {transient, 5, 5}, {destination, 5, 10}}, 10};
  for (const double begin : {0.0, 5.0}) {
    const auto sampled = sample_trajectory_paths(coverage, frames, begin);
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

TEST_CASE("An open solar pass is clipped to twice the largest planetary apoapsis") {
  const auto eccentric_planet =
      state_at_epoch_from_elements(planet_mu, 0, {std::sqrt(planet_mu * 7500), 0.5, 0, 0});
  const RefFrameManager frames(
      {{"sun", planet_mu, {}, {}, 0},
       {"eccentric", 5e4, "sun", eccentric_planet, 150},
       {"circular",
        5e4,
        "sun",
        OrbitState{0, {{12500, 0}, {0, std::sqrt(planet_mu / 12500)}}},
        150},
       {"moon", 10, "eccentric", OrbitState{0, {{50000, 0}, {0, 1}}}, 5}}
  );
  const auto sun = frames.frame_id("sun");
  const auto seed = state_at_epoch_from_elements(planet_mu, 0, {1e6, 1.6, 0, 0}, sun);
  const OrbitPatchSegments coverage{{{seed, -800, 800}}, 800};
  const auto sampled = sample_trajectory_paths(coverage, frames, -800);
  REQUIRE(sampled.reached_solar_limit);
  REQUIRE(sampled.paths.size() == 1);
  const auto &path = sampled.paths.front();
  REQUIRE(path.samples.size() > 2);
  CHECK(path.samples.front().ut_sec > -800);
  CHECK(path.samples.back().ut_sec < 800);
  CHECK(path.samples.front().position_meters.length() == Catch::Approx(30000));
  CHECK(path.samples.back().position_meters.length() == Catch::Approx(30000));
  REQUIRE(path.open_end_distances.size() == path.samples.size());
  CHECK(path.open_end_distances.back() == 0);
  for (std::size_t i = 1; i < path.samples.size(); ++i) {
    const double chord =
        (path.samples[i].position_meters - path.samples[i - 1].position_meters).length();
    CHECK(path.open_end_distances[i - 1] - path.open_end_distances[i] == Catch::Approx(chord));
  }
  const auto without_fade = sample_trajectory_paths(coverage, frames, -800, 800, false);
  REQUIRE(without_fade.paths.size() == 1);
  CHECK(without_fade.paths.front().open_end_distances.empty());
  REQUIRE(path.markers.size() == 1);
  CHECK(path.markers.front().kind == OrbitMarkerKind::periapsis);

  const auto outbound = sample_trajectory_paths(coverage, frames, 600);
  CHECK(outbound.reached_solar_limit);
  CHECK(outbound.paths.empty());

  const auto distant_seed = state_at_epoch_from_elements(planet_mu, 0, {4e6, 1.6, 0, 0}, sun);
  const OrbitPatchSegments outside{{{distant_seed, -800, 800}}, 800};
  const auto distant_pass = sample_trajectory_paths(outside, frames, -800);
  CHECK(distant_pass.reached_solar_limit);
  CHECK(distant_pass.paths.empty());

  const double capture_ut = 20;
  const auto planet = frames.frame_id("eccentric");
  const auto capture = UniversalPropagator(planet_mu, seed).state_at(capture_ut);
  const auto offset = frames.offset(sun, planet, capture_ut);
  const OrbitState captured{
      capture_ut, {capture.position + offset.position, capture.velocity + offset.velocity}, planet
  };
  const OrbitPatchSegments captures{
      {{seed, -800, capture_ut}, {captured, capture_ut, capture_ut + 1}}, capture_ut + 1
  };
  const auto with_capture = sample_trajectory_paths(captures, frames, -800);
  CHECK_FALSE(with_capture.reached_solar_limit);
  REQUIRE(with_capture.paths.size() == 2);
  CHECK(with_capture.paths.front().samples.back().ut_sec == capture_ut);
  CHECK(with_capture.paths.back().samples.front().ut_sec == capture_ut);
  CHECK(with_capture.paths.front().markers.back().kind == OrbitMarkerKind::soi_capture);
}
