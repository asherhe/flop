#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/propagators/universal.hpp"

using Catch::Approx;
using namespace flop;
using namespace flop::orbit;

namespace {

constexpr OriginId PLANET{1};
constexpr double PLANET_MU = 1e8;
constexpr double MOON_ORBIT_RADIUS = 10000;
constexpr double MOON_SPEED = 100;
constexpr double MOON_MU = 5e4;
constexpr OrbitState MOON{0, {{MOON_ORBIT_RADIUS, 0}, {0, MOON_SPEED}}, PLANET};
constexpr OrbitState FLYBY{0, {{MOON_ORBIT_RADIUS + 75, -600}, {0, 140}}, PLANET};

OriginHierarchy planet_and_moon(double radius) {
  return OriginHierarchy({
      {"planet", PLANET_MU, {}, {}, 0},
      {"moon", MOON_MU, "planet", MOON, radius},
  });
}

OriginHierarchy escape_frames(double mu, double radius) {
  return OriginHierarchy({
      {"star", PLANET_MU, {}, {}, 0},
      {"planet", mu, "star", MOON, radius},
  });
}

double moon_distance(double ut) {
  const Vec2d moon_position =
      Vec2d{MOON_ORBIT_RADIUS, 0}.rotate(ut * MOON_SPEED / MOON_ORBIT_RADIUS);
  return (UniversalPropagator(PLANET_MU, FLYBY).position_at(ut) - moon_position).length();
}

void check_escape(double mu, OrbitState orbit, double radius, double begin_ut, double expected_ut) {
  const auto origins = escape_frames(mu, radius);
  orbit.origin_id = origins.origin_id("planet");
  const double margin = std::abs(expected_ut - begin_ut) * 1e-7;
  // with no sampling budget these cases must be resolved analytically
  const auto before = first_soi_escape(origins, orbit, begin_ut, expected_ut - margin, 0);
  CHECK_FALSE(before.crossing_ut);
  CHECK(before.searched_through == expected_ut - margin);

  const auto escape = first_soi_escape(origins, orbit, begin_ut, expected_ut + margin, 0);
  REQUIRE(escape.crossing_ut.has_value());
  CHECK(*escape.crossing_ut == Approx(expected_ut).margin(margin));
  CHECK(escape.searched_through == *escape.crossing_ut);
  const auto state = UniversalPropagator(mu, orbit).state_at(*escape.crossing_ut);
  CHECK(state.position.length() == Approx(radius).epsilon(1e-12));
  CHECK(state.position.dot(state.velocity) > 0);
}

} // namespace

TEST_CASE("Closest approach finds the conjunction of two circular body orbits") {
  const auto origins = planet_and_moon(500);
  constexpr double RADIUS = 9000;
  constexpr double PHASE = -0.2;
  const double speed = std::sqrt(PLANET_MU / RADIUS);
  const OrbitState subject{
      0, {Vec2d{RADIUS, 0}.rotate(PHASE), Vec2d{0, speed}.rotate(PHASE)}, PLANET
  };
  const double expected_ut = -PHASE / (speed / RADIUS - MOON_SPEED / MOON_ORBIT_RADIUS);
  const auto result = closest_approaches(origins, subject, MOON, 0, 2 * expected_ut);
  REQUIRE(result.encounters.size() == 1);
  const auto &encounter = result.encounters.front();
  CHECK(encounter.ut == Approx(expected_ut).margin(1e-9));
  CHECK(
      (encounter.first.position - encounter.second.position).length() ==
      Approx(MOON_ORBIT_RADIUS - RADIUS).margin(1e-8)
  );
  CHECK(result.searched_through == 2 * expected_ut);

  const auto disjoint =
      first_soi_entry(origins, subject, origins.origin_id("moon"), 0, 2 * expected_ut, 0);
  CHECK_FALSE(disjoint.crossing_ut);
  CHECK(disjoint.searched_through == 2 * expected_ut);

  const auto grazing_frames = planet_and_moon(MOON_ORBIT_RADIUS - RADIUS);
  const auto grazing = first_soi_entry(
      grazing_frames, subject, grazing_frames.origin_id("moon"), expected_ut - 1, expected_ut + 1, 1
  );
  CHECK_FALSE(grazing.crossing_ut);
  CHECK(grazing.searched_through == expected_ut + 1);
}

TEST_CASE("Closest approach transforms an independently orbiting target at the encounter UT") {
  const auto origins = planet_and_moon(150);
  const auto moon = origins.origin_id("moon");
  constexpr double ut = 10;
  constexpr double radius = 50;
  const OrbitState target{ut, {{radius, 0}, {0, std::sqrt(MOON_MU / radius)}}, moon};
  const auto offset = origins.offset(moon, PLANET, ut);
  const OrbitState subject{
      ut, {target.state.position + offset.position, offset.velocity + Vec2d{25, 0}}, PLANET
  };
  const auto result =
      closest_approaches_in_first_origin(origins, subject, target, ut - 0.25, ut + 0.25);
  REQUIRE(result.encounters.size() == 1);
  const auto &encounter = result.encounters.front();
  CHECK(encounter.ut == Approx(ut));
  CHECK(encounter.first.position.approx(encounter.second.position));
  CHECK(encounter.second.position.approx(target.state.position + offset.position));
  CHECK(encounter.second.velocity.approx(target.state.velocity + offset.velocity));
}

TEST_CASE("SOI entry finds a short flyby with both interval endpoints outside") {
  const auto result = closest_approaches(planet_and_moon(150), FLYBY, MOON, 0, 25);
  REQUIRE(result.encounters.size() == 1);
  const double minimum_ut = result.encounters.front().ut;
  const double radius = moon_distance(minimum_ut) + 0.01;
  const double begin_ut = minimum_ut - 0.5;
  const double end_ut = minimum_ut + 0.5;
  REQUIRE(moon_distance(begin_ut) > radius);
  REQUIRE(moon_distance(end_ut) > radius);

  const auto origins = planet_and_moon(radius);
  const auto entry =
      first_soi_entry(origins, FLYBY, origins.origin_id("moon"), begin_ut, end_ut, 1);
  REQUIRE(entry.crossing_ut.has_value());
  CHECK(*entry.crossing_ut > begin_ut);
  CHECK(*entry.crossing_ut < minimum_ut);
  CHECK(moon_distance(*entry.crossing_ut) == Approx(radius).margin(1e-9));
  CHECK(entry.searched_through == *entry.crossing_ut);
}

TEST_CASE("Constant separation produces neither closest approaches nor SOI entry") {
  const double radius = std::sqrt(2.0);
  const OrbitState center{0, {{0, 1}, {-1, 0}}, PLANET};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", MOON_MU, "planet", center, radius},
  });
  const OrbitState subject{0, {{1, 0}, {0, 1}}, PLANET};
  constexpr double END_UT = 2 * std::numbers::pi;
  const auto approaches = closest_approaches(origins, subject, center, 0, END_UT);
  CHECK(approaches.encounters.empty());
  CHECK(approaches.searched_through == END_UT);

  const auto entry = first_soi_entry(origins, subject, origins.origin_id("moon"), 0, END_UT);
  CHECK_FALSE(entry.crossing_ut);
  CHECK(entry.searched_through == END_UT);
}

TEST_CASE("SOI searches report their completed coverage and reject invalid comparisons") {
  const auto origins = planet_and_moon(150);
  const auto moon = origins.origin_id("moon");
  const auto limited = first_soi_entry(origins, FLYBY, moon, 0, 25, 1);
  CHECK_FALSE(limited.crossing_ut);
  CHECK(limited.searched_through > 0);
  CHECK(limited.searched_through < 25);
  const auto continuation = first_soi_entry(origins, FLYBY, moon, limited.searched_through, 25);
  REQUIRE(continuation.crossing_ut.has_value());
  CHECK(moon_distance(*continuation.crossing_ut) == Approx(150).margin(1e-9));
  const auto short_search = closest_approaches(origins, FLYBY, MOON, 0, 25, 0);
  CHECK(short_search.encounters.empty());
  CHECK(short_search.searched_through == 0);
  const auto empty = first_soi_entry(origins, FLYBY, moon, 25, 25);
  CHECK_FALSE(empty.crossing_ut);
  CHECK(empty.searched_through == 25);

  auto other_frame = MOON;
  other_frame.origin_id = moon;
  CHECK_THROWS_AS(closest_approaches(origins, FLYBY, other_frame, 0, 25), std::invalid_argument);
  CHECK_THROWS_AS(first_soi_entry(origins, FLYBY, PLANET, 0, 25), std::invalid_argument);
  CHECK_THROWS_AS(first_soi_entry(origins, FLYBY, OriginId{}, 0, 25), std::invalid_argument);
  CHECK_THROWS_AS(first_soi_escape(origins, FLYBY, 25, 0), std::invalid_argument);
  CHECK_THROWS_AS(
      first_soi_escape(origins, FLYBY, 0, std::numeric_limits<double>::infinity()),
      std::invalid_argument
  );
  other_frame.origin_id = OriginId{3};
  CHECK_THROWS_AS(
      closest_approaches(origins, other_frame, other_frame, 0, 25), std::invalid_argument
  );
  CHECK_THROWS_AS(first_soi_escape(origins, other_frame, 0, 25), std::invalid_argument);

  const auto root_escape = first_soi_escape(origins, FLYBY, 0, 25, 0);
  CHECK_FALSE(root_escape.crossing_ut);
  CHECK(root_escape.searched_through == 25);
  CHECK_THROWS_AS(origins.propagator_about_parent(PLANET), std::invalid_argument);
}

TEST_CASE("Analytic SOI escape selects the next outbound crossing of a bound orbit") {
  constexpr double MU = 3;
  const auto origins = escape_frames(MU, 4);
  const OrbitState orbit{0, {{2, 0}, {0, -1.5}}, origins.origin_id("planet")};
  constexpr double SEMIMAJOR = 4;
  constexpr double E = 0.5;
  const double anomaly = std::numbers::pi / 2;
  const double time_scale = std::sqrt(SEMIMAJOR * SEMIMAJOR * SEMIMAJOR / MU);
  const double crossing_ut = (anomaly - E * std::sin(anomaly)) * time_scale;
  const double period = 2 * std::numbers::pi * time_scale;
  check_escape(MU, orbit, 4, 0, crossing_ut);
  check_escape(MU, orbit, 4, period - crossing_ut / 2, period + crossing_ut);
  check_escape(MU, orbit, 4, 1000 * period - crossing_ut / 2, 1000 * period + crossing_ut);
  check_escape(
      MU,
      orbit,
      6 - 1e-5,
      0,
      (std::acos(-1 + 1e-5 / 2) - E * std::sin(std::acos(-1 + 1e-5 / 2))) * time_scale
  );

  const auto tangent = first_soi_escape(escape_frames(MU, 6), orbit, 0, period, 0);
  CHECK_FALSE(tangent.crossing_ut);
  CHECK(tangent.searched_through == period);
  const auto beyond_apoapsis = first_soi_escape(escape_frames(MU, 7), orbit, 0, period, 0);
  CHECK_FALSE(beyond_apoapsis.crossing_ut);
  CHECK(beyond_apoapsis.searched_through == period);
  const auto already_outgoing = first_soi_escape(origins, orbit, 2 * crossing_ut, period, 0);
  REQUIRE(already_outgoing.crossing_ut.has_value());
  CHECK(*already_outgoing.crossing_ut == 2 * crossing_ut);
}

TEST_CASE("SOI escape detects a bound orbit starting just inside the boundary") {
  constexpr double MU = 3;
  constexpr double END_UT = 0.001;
  const double radius = std::nextafter(2.0, 3.0);
  const auto origins = escape_frames(MU, radius);
  const OrbitState orbit{0, {{2, 0}, {0.375, 0.625}}, origins.origin_id("planet")};
  const UniversalPropagator propagator(MU, orbit);
  REQUIRE(propagator.position_at(0).length() < radius);
  REQUIRE(propagator.position_at(END_UT).length() > radius);
  const auto escape = first_soi_escape(origins, orbit, 0, END_UT);
  REQUIRE(escape.crossing_ut.has_value());
  CHECK(*escape.crossing_ut > 0);
  CHECK(*escape.crossing_ut < 1e-12);
  CHECK(escape.searched_through == *escape.crossing_ut);
}

TEST_CASE("Analytic SOI escape handles parabolic, near-parabolic and hyperbolic motion") {
  constexpr double MU = 2;
  constexpr double P = 8;
  for (double e : {0.999999, 1.0, 1.000001, 1.5}) {
    CAPTURE(e);
    const double periapsis = P / (1 + e);
    const OrbitState seed{0, {{periapsis, 0}, {0, std::sqrt(MU * P) / periapsis}}};
    constexpr double HALF_ANGLE_VARIABLE = 0.5;
    const double nu = 2 * std::atan(HALF_ANGLE_VARIABLE);
    const double radius = P / (1 + e * std::cos(nu));
    double expected_ut;
    if (e == 1) {
      expected_ut =
          P * std::sqrt(P / MU) * (HALF_ANGLE_VARIABLE / 2 + std::pow(HALF_ANGLE_VARIABLE, 3) / 6);
    } else {
      const double a = P / std::abs(1 - e * e);
      const double n = std::sqrt(MU / a) / a;
      const double x = HALF_ANGLE_VARIABLE * std::sqrt(std::abs(1 - e) / (1 + e));
      if (e < 1) {
        const double anomaly = 2 * std::atan(x);
        expected_ut = (anomaly - e * std::sin(anomaly)) / n;
      } else {
        const double anomaly = 2 * std::atanh(x);
        expected_ut = (e * std::sinh(anomaly) - anomaly) / n;
      }
    }
    check_escape(MU, seed, radius, 0, expected_ut);
    check_escape(MU, seed, radius, -expected_ut / 2, expected_ut);
  }
}

TEST_CASE("A short close pass survives clipping and all of its extrema are found") {
  const OrbitState subject{0, {{1, 0}, {0, 1.49999}}, PLANET};
  const OrbitState target{0, {{-1, 0}, {0, -0.5}}, PLANET};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", 0.001, "planet", target, 2 - 1e-10},
  });
  const auto moon = origins.origin_id("moon");
  const auto full = first_soi_entry(origins, subject, moon, -0.002, 0.02);
  const auto clipped = first_soi_entry(origins, subject, moon, -0.002, 0.008);
  const auto resumed = first_soi_entry(origins, subject, moon, 0.002, 0.02);
  REQUIRE(full.crossing_ut);
  CHECK(full.crossing_ut == clipped.crossing_ut);
  CHECK(full.crossing_ut == resumed.crossing_ut);
  CHECK(*full.crossing_ut == Approx(0.00327383).margin(1e-6));

  const auto approaches = closest_approaches(origins, subject, target, -0.02, 0.02);
  REQUIRE(approaches.encounters.size() == 2);
  CHECK(approaches.encounters[0].ut == Approx(-0.00894488).margin(1e-7));
  CHECK(approaches.encounters[1].ut == Approx(0.00894488).margin(1e-7));
}

TEST_CASE("Clipping a tangency keeps coverage and assigns the minimum to one interval") {
  const OrbitState subject{0, {{1, 0}, {0, 1}}, PLANET};
  const OrbitState target{0, {{4, 0}, {0, 0.5}}, PLANET};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", 0.001, "planet", target, 3},
  });
  const auto moon = origins.origin_id("moon");
  for (double end : {-2e-8, -1e-8, 0., 0.01}) {
    const auto entry = first_soi_entry(origins, subject, moon, -0.01, end);
    CHECK_FALSE(entry.crossing_ut);
    CHECK(entry.searched_through == end);
  }
  const auto full = closest_approaches(origins, subject, target, -0.01, 0.01);
  const auto left = closest_approaches(origins, subject, target, -0.01, 0);
  const auto right = closest_approaches(origins, subject, target, 0, 0.01);
  REQUIRE(full.encounters.size() == 1);
  REQUIRE(left.encounters.size() == 1);
  CHECK(left.encounters.front().ut == full.encounters.front().ut);
  CHECK(right.encounters.empty());
}

TEST_CASE("Search coverage stops when timestamps cannot resolve a relative orbit") {
  constexpr double epoch = 0x1p53;
  const OrbitState subject{epoch, {{1, 0}, {0, 1}}, PLANET};
  const OrbitState target{epoch, {{-1, 0}, {0, 1}}, PLANET};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", 0.001, "planet", target, 0.3},
  });
  const auto entry = first_soi_entry(origins, subject, origins.origin_id("moon"), epoch, epoch + 2);
  const auto approach = closest_approaches(origins, subject, target, epoch, epoch + 2);
  CHECK_FALSE(entry.crossing_ut);
  CHECK(entry.searched_through == epoch);
  CHECK(approach.encounters.empty());
  CHECK(approach.searched_through == epoch);
}

TEST_CASE("Radius exit rejects invalid boundaries") {
  const OrbitState subject{0, {{1, 0}, {0.5, 1}}, PLANET};
  for (double radius :
       {-1.,
        0.,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    CHECK_THROWS_AS(first_radius_exit(1, subject, radius, 0, 1), std::invalid_argument);
  }
}

TEST_CASE("An ordinary radial exit keeps the same timestamp after a continuation") {
  const OrbitState subject{0, {{2, 0}, {0, 1.5}}, PLANET};
  const auto whole = first_radius_exit(3, subject, 4, 0, 12);
  REQUIRE(whole.crossing_ut);
  for (double start : {0.5, 0.7, 2., 3.}) {
    const auto continued = first_radius_exit(3, subject, 4, start, 12);
    CHECK(continued.crossing_ut == whole.crossing_ut);
  }
  const auto clipped = first_radius_exit(3, subject, 4, 0, *whole.crossing_ut);
  CHECK(clipped.crossing_ut == whole.crossing_ut);
}

TEST_CASE("A one-ULP escape below apoapsis has a stable outbound time") {
  const OrbitState subject{10, {{1, 0}, {0, 1.25}}, PLANET};
  constexpr long double axis = 16.L / 7;
  constexpr long double eccentricity = 9.L / 16;
  constexpr long double apoapsis = 25.L / 7;
  const double radius = std::nextafter(static_cast<double>(apoapsis), 0);
  const long double anomaly =
      2 * std::atan2(std::sqrt(static_cast<long double>(radius) - 1), std::sqrt(apoapsis - radius));
  const long double scale = axis * std::sqrt(axis);
  const double expected =
      static_cast<double>(subject.epoch + scale * (anomaly - eccentricity * std::sin(anomaly)));
  const double apoapsis_ut =
      subject.epoch + static_cast<double>(std::numbers::pi_v<long double> * scale);

  const auto whole = first_radius_exit(1, subject, radius, subject.epoch, 100, 0);
  REQUIRE(whole.crossing_ut);
  const double crossing = *whole.crossing_ut;
  CHECK(crossing == Approx(expected).margin(1e-9));
  CHECK(crossing < apoapsis_ut);
  CHECK(whole.searched_through == crossing);
  CHECK(first_radius_exit(1, subject, radius, 11, 100, 0).crossing_ut == whole.crossing_ut);
  CHECK(
      first_radius_exit(1, subject, radius, subject.epoch, crossing, 0).crossing_ut ==
      whole.crossing_ut
  );
  CHECK(
      first_radius_exit(1, subject, radius, crossing, crossing, 0).crossing_ut == whole.crossing_ut
  );

  const double before = std::nextafter(crossing, subject.epoch);
  const auto clipped = first_radius_exit(1, subject, radius, subject.epoch, before, 0);
  CHECK_FALSE(clipped.crossing_ut);
  CHECK(clipped.searched_through == before);
  const auto next = first_radius_exit(1, subject, radius, apoapsis_ut + 0.01, 100, 0);
  REQUIRE(next.crossing_ut);
  CHECK(
      *next.crossing_ut ==
      Approx(crossing + static_cast<double>(2 * std::numbers::pi_v<long double> * scale))
          .margin(1e-9)
  );
}

TEST_CASE("An SOI just above apoapsis stays clear when propagation rounds the radius up") {
  const OrbitState subject{0, {{1, 0}, {0, 1.3672509213489579}}, PLANET};
  constexpr double radius = 14.311014387941736;
  for (double begin : {0., 60., 66.544292831909928}) {
    CAPTURE(begin);
    const auto result = first_radius_exit(1, subject, radius, begin, 100);
    CHECK_FALSE(result.crossing_ut);
    CHECK(result.searched_through == 100);
  }
}

TEST_CASE("A shallow apoapsis escape with no outbound timestamp leaves coverage unresolved") {
  constexpr double epoch = 0x1p53;
  const OrbitState subject{epoch, {{1, 0}, {0, 1.25}}, PLANET};
  const double radius = std::nextafter(25. / 7, 0.);
  const auto result = first_radius_exit(1, subject, radius, epoch, epoch + 16);
  CHECK_FALSE(result.crossing_ut);
  CHECK(result.searched_through == epoch);
}

TEST_CASE("Analytic escape verifies hyperbolic crossings with no sampling budget") {
  struct Crossing {
    double tangential_speed;
    double radius;
    double time;
  };
  constexpr Crossing cases[]{
      {1.8923652224270193, 3.8463939523683801, 2.4782573739041616},
      {1.4850293022593437, 3.1344575449017542, 3.101477344798425},
      {1.5267519636100955, 2.7147718934149738, 2.4177812399248193},
      {1.7316085271886497, 2.7577772037348667, 1.9381563022162114},
  };
  for (const auto &[speed, radius, time] : cases) {
    CAPTURE(speed, radius);
    const OrbitState subject{0, {{1, 0}, {0, speed}}, PLANET};
    const auto whole = first_radius_exit(1, subject, radius, 0, time * 1.1, 0);
    REQUIRE(whole.crossing_ut);
    const double crossing = *whole.crossing_ut;
    CHECK(crossing == Approx(time).margin(1e-12));
    CHECK(whole.searched_through == crossing);
    const auto continued = first_radius_exit(1, subject, radius, time / 2, time * 1.1, 0);
    CHECK(continued.crossing_ut == whole.crossing_ut);

    const auto clipped = first_radius_exit(1, subject, radius, 0, crossing, 0);
    CHECK(clipped.crossing_ut == whole.crossing_ut);
    const double before = std::nextafter(crossing, 0.);
    const auto early = first_radius_exit(1, subject, radius, 0, before, 0);
    CHECK_FALSE(early.crossing_ut);
    CHECK(early.searched_through == before);
    const auto state = UniversalPropagator(1, subject).state_at(crossing);
    CHECK(state.position.length() >= radius);
    CHECK(state.position.dot(state.velocity) > 0);
  }
}

TEST_CASE("An old seed epoch does not shift a short conjunction at representable times") {
  const OrbitState subject{-0x1p53, {{1, 0}, {0, 1}}, PLANET};
  const auto start = UniversalPropagator(1, subject).state_at(0);
  constexpr double phase = 0.08;
  const OrbitState target{0, {start.position.rotate(phase), -start.velocity.rotate(phase)}, PLANET};
  const OriginHierarchy origins({{"planet", 1, {}, {}, 0}});
  const auto result = closest_approaches(origins, subject, target, 0, 0.125);
  REQUIRE(result.encounters.size() == 1);
  CHECK(result.encounters.front().ut == Approx(phase / 2).margin(1e-12));
  CHECK(result.searched_through == 0.125);
}

TEST_CASE("A clear radial gap within the double pruning margin needs no long scan") {
  const auto origins = planet_and_moon(150);
  const auto moon = origins.origin_id("moon");
  constexpr double end = 2e6;
  for (const double offset : {-1e-11, 1e-11}) {
    CAPTURE(offset);
    const double radius = MOON_ORBIT_RADIUS + 150 + offset;
    const double speed = std::sqrt(PLANET_MU / radius);
    const OrbitState subject{0, {{0, radius}, {-speed, 0}}, PLANET};
    const auto result = first_soi_entry(origins, subject, moon, 0, end, 0);
    CHECK_FALSE(result.crossing_ut);
    CHECK(result.searched_through == (offset > 0 ? end : 0));
  }
}

TEST_CASE("Closest approach translates a moving parent into the first orbit frame") {
  const OrbitState moon{0, {{4, 0}, {0, 0.5}}, PLANET};
  const OriginHierarchy origins({
      {"planet", 1, {}, {}, 0},
      {"moon", 1, "planet", moon, 2},
  });
  const OrbitState subject{0, {{1, 0}, {0, 1}}, origins.origin_id("moon")};
  const double target_speed = std::sqrt(1. / 5);
  const OrbitState target{0, {{5, 0}, {0, target_speed}}, PLANET};

  const auto result = closest_approaches_in_first_origin(origins, subject, target, -0.125, 0.125);
  REQUIRE(result.encounters.size() == 1);
  CHECK(result.searched_through == 0.125);
  const auto &event = result.encounters.front();
  CHECK(event.ut == Approx(0).margin(1e-12));
  CHECK(event.first.position.approx({1, 0}));
  CHECK(event.second.position.approx({1, 0}));
  CHECK(event.second.velocity.approx({0, target_speed - 0.5}));
  const auto stopped =
      closest_approaches_in_first_origin(origins, subject, target, -0.125, 0.125, 0);
  CHECK(stopped.encounters.empty());
  CHECK(stopped.searched_through == -0.125);
}

TEST_CASE("Closest approach cancels shared ancestors when comparing sibling frames") {
  const OriginHierarchy origins({
      {"star", 1, {}, {}, 0},
      {"planet", 1, "star", OrbitState{0, {{1e20, 0}, {0, 1e-10}}}, 1e10},
      {"inner", 1, "planet", OrbitState{0, {{4, 0}, {0, 0.5}}}, 2},
      {"outer", 1, "planet", OrbitState{0, {{6, 0}, {0, std::sqrt(1. / 6)}}}, 2},
  });
  const OrbitState first{0, {{1, 0}, {0, 1}}, origins.origin_id("inner")};
  const OrbitState second{0, {{-1, 0}, {0, -1}}, origins.origin_id("outer")};
  const auto result = closest_approaches_in_first_origin(origins, first, second, -0.125, 0.125);
  REQUIRE(result.encounters.size() == 1);
  CHECK(result.searched_through == 0.125);
  const auto &event = result.encounters.front();
  CHECK(event.ut == Approx(0).margin(1e-12));
  CHECK(event.first.position.approx({1, 0}));
  CHECK(event.second.position.approx({1, 0}));
  CHECK(event.second.velocity.approx({0, std::sqrt(1. / 6) - 1.5}));
}
