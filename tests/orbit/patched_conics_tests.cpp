#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"

using Catch::Approx;
using namespace flop;
using namespace flop::orbit;

namespace {

constexpr double PLANET_MU = 1e8;
constexpr double MOON_MU = 5e4;
constexpr double MOON_ORBIT_RADIUS = 10000;
constexpr double MOON_SPEED = 100;
constexpr double SOI_RADIUS = 150;
constexpr OrbitState MOON{0, {{MOON_ORBIT_RADIUS, 0}, {0, MOON_SPEED}}};
constexpr StateVectors APPROACH{{MOON_ORBIT_RADIUS + 75, -600}, {0, 140}};

StateVectors analytic_moon(double ut) {
  const double angle = ut * MOON_SPEED / MOON_ORBIT_RADIUS;
  return {MOON.state.position.rotate(angle), MOON.state.velocity.rotate(angle)};
}

StateVectors add(StateVectors state, StateVectors delta, double scale = 1) {
  return {state.position + scale * delta.position, state.velocity + scale * delta.velocity};
}

StateVectors rk4(StateVectors state, double step, double mu) {
  const auto rate = [=](StateVectors value) {
    const double radius = value.position.length();
    return StateVectors{value.velocity, (-mu / (radius * radius * radius)) * value.position};
  };
  const auto k1 = rate(state);
  const auto k2 = rate(add(state, k1, step / 2));
  const auto k3 = rate(add(state, k2, step / 2));
  const auto k4 = rate(add(state, k3, step));
  return add(state, add(add(k1, k2, 2), add(k4, k3, 2)), step / 6);
}

// independent, small-step reference with analytic moon motion. locate each
// sign change by interpolating the crossing in the bracketing rk4 step.
std::array<double, 2> reference_flyby() {
  constexpr double STEP = 0.0005;
  std::array<double, 2> times{};
  StateVectors state = APPROACH;
  std::size_t hits = 0;
  double ut = 0;
  for (int sample = 0; sample < 120000 && hits < times.size(); ++sample) {
    const bool entering = hits == 0;
    const double mu = entering ? PLANET_MU : MOON_MU;
    const auto signed_distance = [=](StateVectors point, double time) {
      return entering ? (point.position - analytic_moon(time).position).length() - SOI_RADIUS
                      : SOI_RADIUS - point.position.length();
    };
    const auto next = rk4(state, STEP, mu);
    const double end = signed_distance(next, ut + STEP);
    if (end <= 0) {
      const double start = signed_distance(state, ut);
      const double clip = STEP * start / (start - end);
      state = rk4(state, clip, mu);
      ut += clip;
      times.at(hits++) = ut;
      state = add(state, analytic_moon(ut), entering ? -1 : 1);
    } else {
      state = next;
      ut += STEP;
    }
  }
  REQUIRE(hits == times.size());
  return times;
}

} // namespace

TEST_CASE("Patched conics predict entry and escape with continuous state") {
  const OriginHierarchy origins({
      {"planet", PLANET_MU, {}, {}, 0},
      {"moon", MOON_MU, "planet", MOON, SOI_RADIUS},
  });
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const OrbitState initial{0, APPROACH, planet};
  const auto times = reference_flyby();
  constexpr double END_UT = 60;
  const auto result = build_patches(origins, initial, 1, END_UT);

  REQUIRE(result.patches.size() == 3);
  CHECK(result.patches.at(0).orbit.origin_id == planet);
  CHECK(result.patches.at(1).orbit.origin_id == moon);
  CHECK(result.patches.at(2).orbit.origin_id == planet);
  CHECK(result.patches.front().orbit.epoch == 0);
  CHECK(result.patches.front().begin_ut == 1);
  CHECK(result.searched_through == END_UT);
  CHECK(result.patches.back().end_ut == END_UT);
  CHECK(result.patch_at(0) == nullptr);
  CHECK(result.patch_at(END_UT) == &result.patches.back());
  CHECK(result.patch_at(std::nextafter(END_UT, 61.0)) == nullptr);

  for (std::size_t index = 0; index < times.size(); ++index) {
    const auto &before = result.patches.at(index);
    const auto &after = result.patches.at(index + 1);
    const double ut = after.begin_ut;
    CHECK(ut == Approx(times.at(index)).margin(1e-3));
    CHECK(before.end_ut == ut);
    CHECK(after.orbit.epoch == ut);
    CHECK(result.patch_at(std::nextafter(ut, before.begin_ut)) == &before);
    CHECK(result.patch_at(ut) == &after);

    const auto &frame = origins.origin(before.orbit.origin_id);
    const auto before_state =
        UniversalPropagator(frame.gravitational_parameter, before.orbit).state_at(ut);
    const auto before_offset = origins.offset(before.orbit.origin_id, planet, ut);
    const auto after_offset = origins.offset(after.orbit.origin_id, planet, ut);
    const auto inertial_before = add(before_state, before_offset);
    const auto inertial_after = add(after.orbit.state, after_offset);
    CHECK((inertial_before.position - inertial_after.position).length() < 1e-8);
    CHECK((inertial_before.velocity - inertial_after.velocity).length() < 1e-10);

    const auto sample = result.sample_at(ut, origins);
    REQUIRE(sample);
    CHECK(sample->native_origin_id == after.orbit.origin_id);
    CHECK(sample->state == after.orbit.state);
  }

  auto extended = build_patches(origins, initial, 1, result.patches.at(1).begin_ut + 0.5);
  REQUIRE(extended.patches.size() == 2);
  const auto entry_patch = extended.patches.front();
  const auto moon_seed = extended.patches.back().orbit;
  CHECK(extend_patches(origins, extended, END_UT));
  REQUIRE(extended.patches.size() == 3);
  CHECK(extended.patches.front() == entry_patch);
  CHECK(extended.patches.at(1).orbit == moon_seed);
  CHECK(extended.patches.back().orbit.origin_id == planet);
  CHECK(extended.patches.back().begin_ut == Approx(times.at(1)).margin(1e-3));
  CHECK(extended.searched_through == END_UT);
  CHECK(extended.patch_at(END_UT) == &extended.patches.back());
}

TEST_CASE("A candidate transition waits for other searches to reach its time") {
  const OriginHierarchy origins({
      {"star", 1, {}, {}, 0},
      {"planet", 3, "star", OrbitState{0, {{1, 0}, {0, 1}}}, 4},
      {"moon", 1e-4, "planet", OrbitState{0, {{-3, 0}, {0, -1}}}, 0.1},
  });
  const auto star = origins.origin_id("star");
  const auto planet = origins.origin_id("planet");
  const OrbitState initial{0, {{2, 0}, {0, 1.5}}, planet};
  const auto escape = first_soi_escape(origins, initial, 0, 10, 0);
  REQUIRE(escape.crossing_ut.has_value());

  const auto stopped = next_soi_transition(origins, initial, 0, 10, 0);
  CHECK_FALSE(stopped.transition);
  CHECK(stopped.searched_through == 0);
  const auto partial = build_patches(origins, initial, 0, 10, 1);
  REQUIRE(partial.patches.size() == 1);
  CHECK(partial.searched_through > 0);
  CHECK(partial.searched_through < *escape.crossing_ut);
  CHECK(partial.patches.front().end_ut == partial.searched_through);
  CHECK(partial.patch_at(*escape.crossing_ut) == nullptr);
  const auto sample = partial.sample_at(partial.searched_through, origins);
  REQUIRE(sample);
  const auto expected = UniversalPropagator(3, initial).state_at(partial.searched_through);
  CHECK(sample->state.approx(expected));
  CHECK_FALSE(partial.sample_at(*escape.crossing_ut, origins));

  const auto resumed = next_soi_transition(origins, initial, partial.searched_through, 10);
  REQUIRE(resumed.transition.has_value());
  CHECK(resumed.transition->from == planet);
  CHECK(resumed.transition->next_orbit.origin_id == star);
  CHECK(resumed.transition->next_orbit.epoch == Approx(*escape.crossing_ut).margin(1e-9));
}

TEST_CASE("Simultaneous SOI entries prefer the lowest destination origin ID") {
  const OriginHierarchy origins({
      {"moon_a", MOON_MU, "planet", MOON, SOI_RADIUS},
      {"planet", PLANET_MU, {}, {}, 0},
      {"moon_b", MOON_MU, "planet", MOON, SOI_RADIUS},
  });
  const auto planet = origins.origin_id("planet");
  const auto first_moon = origins.origin_id("moon_a");
  const OrbitState initial{0, APPROACH, planet};
  const auto result = next_soi_transition(origins, initial, 0, 60);
  REQUIRE(result.transition.has_value());
  CHECK(result.transition->next_orbit.origin_id == first_moon);

  const double ut = result.transition->next_orbit.epoch;
  const auto at_horizon = build_patches(origins, initial, 0, ut);
  REQUIRE(at_horizon.patches.size() == 2);
  CHECK(at_horizon.patches.back().begin_ut == ut);
  CHECK(at_horizon.patches.back().end_ut == ut);
  CHECK(at_horizon.patch_at(ut) == &at_horizon.patches.back());

  const double inside_ut = ut + 0.1;
  const auto immediate = next_soi_transition(origins, initial, inside_ut, 60, 0);
  REQUIRE(immediate.transition.has_value());
  CHECK(immediate.transition->next_orbit.origin_id == first_moon);
  CHECK(immediate.transition->next_orbit.epoch == inside_ut);
}

TEST_CASE("Patch prediction follows a chain of SOI transitions at the same UT") {
  const OriginHierarchy origins({
      {"star", 1, {}, {}, 0},
      {"planet", 3, "star", OrbitState{0, {{1, 0}, {0, 1}}}, 10},
      {"moon", 1e-4, "planet", OrbitState{0, {{3, 0}, {0, 1}}}, 2},
  });
  const auto star = origins.origin_id("star");
  const auto planet = origins.origin_id("planet");
  const auto moon = origins.origin_id("moon");
  const OrbitState initial{0, {{5, 0}, {-0.5, 2}}, star};

  for (double end_ut : {0.0, 1.0}) {
    CAPTURE(end_ut);
    const auto result = build_patches(origins, initial, 0, end_ut);
    REQUIRE(result.patches.size() == 3);
    CHECK(result.endpoint_resolved);
    CHECK(result.searched_through == end_ut);
    CHECK(result.patches.at(0).orbit.origin_id == star);
    CHECK(result.patches.at(1).orbit.origin_id == planet);
    CHECK(result.patches.at(1).begin_ut == 0);
    CHECK(result.patches.at(1).end_ut == 0);
    CHECK(result.patches.at(2).orbit.origin_id == moon);
    CHECK(result.patches.at(2).begin_ut == 0);
    CHECK(result.patch_at(0) == &result.patches.back());
    CHECK(result.patches.back().orbit.state.position.x == 1);
    CHECK(result.patches.back().orbit.state.velocity.x == -0.5);
    CHECK(result.patches.back().orbit.state.velocity.y == 0);

    const auto sample = result.sample_at(0, origins);
    REQUIRE(sample);
    CHECK(sample->native_origin_id == moon);
    CHECK(sample->state == result.patches.back().orbit.state);
  }

  auto extended = build_patches(origins, initial, 0, 0);
  CHECK(extend_patches(origins, extended, 1));
  CHECK(extended == build_patches(origins, initial, 0, 1));
}

TEST_CASE("Live patch search retries once with bounded additional effort") {
  const OriginHierarchy origins({
      {"planet", PLANET_MU, {}, {}, 0},
      {"moon", MOON_MU, "planet", MOON, SOI_RADIUS},
  });
  const OrbitState initial{0, APPROACH, origins.origin_id("planet")};
  constexpr double end = 20;
  const auto initial_coverage = build_patches(origins, initial, 0, end, 0);
  REQUIRE_FALSE(initial_coverage.patch_at(end));
  const auto complete = build_step_patches(origins, initial, 0, end, 0, 1024);
  const auto expected = build_patches(origins, initial, 0, end, 1024);
  REQUIRE(expected.patch_at(end));
  REQUIRE(complete.patch_at(end));
  CHECK(complete == expected);
  const auto exhausted = build_step_patches(origins, initial, 0, end, 0, 1);
  CHECK_FALSE(exhausted.patch_at(end));
  CHECK(exhausted == build_step_patches(origins, initial, 0, end, 0, 1));
}

TEST_CASE("Numerical coast validates continuity and rejects ambiguous boundaries") {
  const OriginHierarchy origins({
      {"planet", PLANET_MU, {}, {}, 0},
      {"moon", MOON_MU, "planet", MOON, SOI_RADIUS},
  });
  const auto planet = origins.origin_id("planet");
  const OrbitState start{0, {{2000, 0}, {0, 220}}, planet};
  const auto numerical = numerical_coast(origins, start, 1);
  REQUIRE(numerical);
  const auto analytic = UniversalPropagator(PLANET_MU, start).state_at(1);
  CHECK((numerical->state.position - analytic.position).length() < 0.001);
  CHECK((numerical->state.velocity - analytic.velocity).length() < 0.00001);

  const OrbitState near_crossing{0, APPROACH, planet};
  CHECK_FALSE(numerical_coast(origins, near_crossing, 20));
  auto invalid = start;
  invalid.state.velocity.x = std::numeric_limits<double>::infinity();
  CHECK_FALSE(numerical_coast(origins, invalid, 1));
}

TEST_CASE("Forecast sampling respects gaps and unresolved endpoints") {
  const OriginHierarchy origins({{"planet", PLANET_MU, {}, {}, 0}});
  const auto planet = origins.origin_id("planet");
  const OrbitState initial{0, APPROACH, planet};
  const OrbitPatchSegments forecast{{{initial, 1, 2}, {initial, 3, 4}}, 4, false};
  CHECK_FALSE(forecast.sample_at(0, origins));
  CHECK(forecast.sample_at(2, origins).has_value());
  CHECK_FALSE(forecast.sample_at(2.5, origins));
  CHECK(forecast.sample_at(3, origins).has_value());
  CHECK_FALSE(forecast.sample_at(4, origins));
  CHECK_FALSE(forecast.sample_at(5, origins));
  CHECK_THROWS_AS(
      forecast.sample_at(std::numeric_limits<double>::infinity(), origins), std::invalid_argument
  );
  auto unchanged = forecast;
  CHECK_FALSE(extend_patches(origins, unchanged, 5));
  CHECK(unchanged == forecast);
}

TEST_CASE("Patch prediction validates inputs and retains the seed over a singleton interval") {
  const OriginHierarchy origins({{"planet", PLANET_MU, {}, {}, 0}});
  const OrbitState initial{0, APPROACH, origins.origin_id("planet")};
  const auto result = build_patches(origins, initial, 10, 10);
  REQUIRE(result.patches.size() == 1);
  CHECK(result.searched_through == 10);
  CHECK(result.patches.front().orbit.epoch == initial.epoch);
  CHECK(result.patch_at(10) == &result.patches.front());
  CHECK_THROWS_AS(build_patches(origins, initial, 10, 1), std::invalid_argument);
  CHECK_THROWS_AS(build_patches(origins, OrbitState{0, APPROACH}, 0, 0), std::invalid_argument);
  CHECK_THROWS_AS(
      build_patches(origins, OrbitState{0, {}, initial.origin_id}, 0, 10), std::invalid_argument
  );
}

TEST_CASE("Sibling ordering cannot change the first non-simultaneous entry") {
  const OrbitState subject{0, {{1, 0}, {0, 1.49999}}, OriginId{1}};
  const OrbitState grazing{0, {{-1, 0}, {0, -0.5}}, OriginId{1}};
  const OrbitState competing{0, {{1, 0.05}, {0, 1}}, OriginId{1}};
  std::vector<OriginDefinition> definitions{
      {"root", 1, {}, {}, 0},
      {"grazing", 0.001, "root", grazing, 2 - 1e-10},
      {"competing", 0.001, "root", competing, 0.0465},
  };
  const OriginHierarchy original(definitions);
  std::swap(definitions[1], definitions[2]);
  const OriginHierarchy reordered(definitions);
  const auto a = next_soi_transition(original, subject, -0.002, 0.02);
  const auto b = next_soi_transition(reordered, subject, -0.002, 0.02);
  REQUIRE(a.transition);
  REQUIRE(b.transition);
  CHECK(a.transition->next_orbit.origin_id == original.origin_id("grazing"));
  CHECK(b.transition->next_orbit.origin_id == reordered.origin_id("grazing"));
  CHECK(a.transition->next_orbit.epoch == b.transition->next_orbit.epoch);
}

TEST_CASE("An early SOI candidate prunes only children beyond its conservative reach") {
  const OrbitState subject{0, {{2, 0}, {1, 1}}, OriginId{2}};
  const auto system = [&](StateVectors child) {
    return OriginHierarchy({
        {"star", 1, {}, {}, 0},
        {"planet", 3, "star", OrbitState{0, {{1, 0}, {0, 1}}}, 2.0001},
        {"moon", 0.001, "planet", OrbitState{0, child}, 0.1},
    });
  };
  const auto distant = system({{-2, 0}, {0, -1}});
  const auto escape = first_soi_escape(distant, subject, 0, 10, 0);
  REQUIRE(escape.crossing_ut);
  const auto early = next_soi_transition(distant, subject, 0, 10, 0);
  REQUIRE(early.transition);
  CHECK(early.transition->next_orbit.origin_id == distant.origin_id("star"));
  CHECK(early.transition->next_orbit.epoch == *escape.crossing_ut);

  const auto nearby = system({{2.1, 0}, {0, 1}});
  const auto budget_limited = next_soi_transition(nearby, subject, 0, 10, 0);
  CHECK_FALSE(budget_limited.transition);
  CHECK(budget_limited.searched_through == 0);
  const auto verified = next_soi_transition(nearby, subject, 0, 10);
  REQUIRE(verified.transition);
  CHECK(verified.transition->next_orbit.origin_id == nearby.origin_id("moon"));
  CHECK(verified.transition->next_orbit.epoch < *escape.crossing_ut);
}

TEST_CASE("An early candidate provides the same reach bound with either sibling order") {
  const OrbitState subject{0, {{1, 0}, {0, 1}}, OriginId{1}};
  constexpr double phase = 0.09;
  const OrbitState early{0, {Vec2d{1, 0}.rotate(phase), Vec2d{0, -1}.rotate(phase)}, OriginId{1}};
  const OrbitState distant{0, {{-0.25, 0}, {0, -2}}, OriginId{1}};
  std::vector<OriginDefinition> definitions{
      {"root", 1, {}, {}, 0},
      {"early", 0.001, "root", early, 0.02},
      {"distant", 0.001, "root", distant, 0.76},
  };
  const OriginHierarchy original(definitions);
  std::swap(definitions[1], definitions[2]);
  const OriginHierarchy reordered(definitions);
  const auto a = next_soi_transition(original, subject, 0, 1, 1);
  const auto b = next_soi_transition(reordered, subject, 0, 1, 1);
  REQUIRE(a.transition);
  REQUIRE(b.transition);
  CHECK(a.transition->next_orbit.origin_id == original.origin_id("early"));
  CHECK(b.transition->next_orbit.origin_id == reordered.origin_id("early"));
  CHECK(a.transition->next_orbit.epoch == b.transition->next_orbit.epoch);
}

TEST_CASE("Extending a forecast over a tangent touch preserves the original patch") {
  const OrbitState initial{0, {{1, 0}, {0, 1}}, OriginId{1}};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", 0.001, "planet", OrbitState{0, {{4, 0}, {0, 0.5}}}, 3},
  });
  const auto whole = build_patches(origins, initial, -0.01, 0.01);
  auto split = build_patches(origins, initial, -0.01, -1e-8);
  REQUIRE(whole.patches.size() == 1);
  REQUIRE(extend_patches(origins, split, 0.01));
  CHECK(split == whole);
}
