#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <random>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter.hpp"

using namespace flop;
using namespace flop::orbit;

TEST_CASE("Seeded encounter searches agree with analytic conics") {
  constexpr OriginId ROOT{1};
  std::mt19937_64 engine(0x7017A0D17ULL);
  const auto pick = [&](double lower, double upper) {
    return std::lerp(lower, upper, std::generate_canonical<double, 53>(engine));
  };
  constexpr int circular_count = 600;
  for (int i = 0; i < circular_count; ++i) {
    const double first_r = pick(0.5, 2);
    const double second_r = pick(2.5, 6);
    const double first_v = (i % 2 == 0 ? -1 : 1) / std::sqrt(first_r);
    const double second_v = (i % 3 == 0 ? -1 : 1) / std::sqrt(second_r);
    const double rate = first_v / first_r - second_v / second_r;
    const double phase = pick(0.2, 2.7);
    const double entry_phase = phase * pick(0.1, 0.8);
    const double angle = -std::copysign(phase, rate);
    const double radius = std::sqrt(
        first_r * first_r + second_r * second_r - 2 * first_r * second_r * std::cos(entry_phase)
    );
    const double epoch = pick(-100, 100);
    const double approach = epoch + phase / std::abs(rate);
    const double entry = epoch + (phase - entry_phase) / std::abs(rate);
    const double end = approach + 0.5 * phase / std::abs(rate);
    const OrbitState subject{
        epoch, {Vec2d{first_r, 0}.rotate(angle), Vec2d{0, first_v}.rotate(angle)}, ROOT
    };
    const OrbitState target{epoch, {{second_r, 0}, {0, second_v}}, ROOT};
    const auto origins =
        OriginHierarchy({{"root", 1, {}, {}, 0}, {"target", 0.001, "root", target, radius}});
    const auto target_id = origins.origin_id("target");
    const auto hit = first_soi_entry(origins, subject, target_id, epoch, end);
    const auto before =
        first_soi_entry(origins, subject, target_id, epoch, std::midpoint(epoch, entry));
    const auto nearest = closest_approaches(origins, subject, target, epoch, end);
    CAPTURE(i, epoch, radius, entry, approach);
    CHECK_FALSE(before.crossing_ut);
    REQUIRE(hit.crossing_ut);
    CHECK(*hit.crossing_ut == Catch::Approx(entry).margin(1e-8));
    REQUIRE(nearest.encounters.size() == 1);
    CHECK(nearest.encounters.front().ut == Catch::Approx(approach).margin(1e-8));
    CHECK(nearest.searched_through == end);
  }

  constexpr int escape_count = 600;
  for (int i = 0; i < escape_count; ++i) {
    const long double v = i % 2 ? pick(1.43, 2.2) : pick(1.02, 1.4);
    const long double axis = 1 / std::abs(2 - v * v);
    const long double e = v * v - 1;
    const long double anomaly = pick(0.12, 1.9);
    const long double scale = axis * std::sqrt(axis);
    const bool bound = v * v < 2;
    const double radius = static_cast<double>(
        bound ? axis * (1 - e * std::cos(anomaly)) : axis * (e * std::cosh(anomaly) - 1)
    );
    const double expected = static_cast<double>(
        scale * (bound ? anomaly - e * std::sin(anomaly) : e * std::sinh(anomaly) - anomaly)
    );
    const OrbitState subject{0, {{1, 0}, {0, static_cast<double>(v)}}, ROOT};
    const auto hit = first_radius_exit(1, subject, radius, 0, expected * 1.1, 0);
    const auto before = first_radius_exit(1, subject, radius, 0, expected * 0.9, 0);
    CAPTURE(i, v, radius, expected);
    CHECK_FALSE(before.crossing_ut);
    REQUIRE(hit.crossing_ut);
    CHECK(*hit.crossing_ut == Catch::Approx(expected).margin(1e-8 * std::max(1., expected)));
  }

  constexpr int grazing_count = 400;
  for (int i = 0; i < grazing_count; ++i) {
    const double velocity = pick(1.005, 1.4);
    const long double v = velocity;
    const long double axis = 1 / (2 - v * v);
    const long double apo = 2 * axis - 1;
    const double below = std::nextafter(static_cast<double>(apo), 0);
    const double above =
        std::nextafter(static_cast<double>(apo), std::numeric_limits<double>::max());
    const double end =
        static_cast<double>(std::numbers::pi_v<long double> * axis * std::sqrt(axis) * 1.25L);
    const OrbitState subject{0, {{1, 0}, {0, velocity}}, ROOT};
    const auto inside = first_radius_exit(1, subject, below, 0, end);
    const auto outside = first_radius_exit(1, subject, above, 0, end);
    CAPTURE(i, velocity);
    REQUIRE(inside.crossing_ut);
    const auto resumed = first_radius_exit(1, subject, below, end / 2, end, 0);
    CHECK(resumed.crossing_ut == inside.crossing_ut);
    CHECK_FALSE(outside.crossing_ut);
    CHECK(outside.searched_through == end);
  }
}
