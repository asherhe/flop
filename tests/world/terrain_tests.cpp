#include <bit>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/utils/noise.hpp"
#include "flop/world/terrain_profile.hpp"

using namespace flop;
using namespace flop::world;

TEST_CASE("Terrain chunks reproduce samples across seams, wrap and eviction", "[terrain]") {
  TerrainProfile first("Planet", 100000);
  TerrainProfile second("Planet", 100000);
  CHECK(first.spacing_m() == Catch::Approx(2).margin(0.00001));
  const auto right = first.chunk(1);
  const auto left = first.chunk(0);
  const auto last = first.chunk(first.chunk_count() - 1);
  CHECK(left->elevations[256] == right->elevations[0]);
  CHECK(left->elevations[257] == right->elevations[1]);
  CHECK(left->elevations[258] == right->elevations[2]);
  CHECK(last->elevations[last->elevations.size() - 2] == left->elevations[1]);
  CHECK(last->elevations.back() == left->elevations[2]);
  CHECK(first.sample(-1) == first.sample(first.sample_count() - 1));
  CHECK(first.sample(0) == first.sample(first.sample_count()));
  const auto saved = right->elevations;
  CHECK(second.chunk(0)->elevations == left->elevations);
  const auto reordered = second.chunk(1)->elevations;
  REQUIRE(reordered.size() == saved.size());
  for (std::size_t i = 0; i < saved.size(); ++i) {
    CHECK(std::bit_cast<std::uint64_t>(reordered[i]) == std::bit_cast<std::uint64_t>(saved[i]));
  }
  first.evict(1);
  {
    const auto regenerated = first.chunk(1)->elevations;
    REQUIRE(regenerated.size() == saved.size());
    for (std::size_t i = 0; i < saved.size(); ++i) {
      CHECK(std::bit_cast<std::uint64_t>(regenerated[i]) == std::bit_cast<std::uint64_t>(saved[i]));
    }
  }
  first.evict();
  {
    const auto regenerated = first.chunk(1)->elevations;
    REQUIRE(regenerated.size() == saved.size());
    for (std::size_t i = 0; i < saved.size(); ++i) {
      CHECK(std::bit_cast<std::uint64_t>(regenerated[i]) == std::bit_cast<std::uint64_t>(saved[i]));
    }
  }
  CHECK(right->elevations == saved);
  TerrainProfile other("Other", 100000);
  CHECK(other.chunk(1)->elevations != saved);
}

TEST_CASE("Terrain elevation and conservative bounds include valleys and the wrap", "[terrain]") {
  TerrainProfile terrain("Planet", 100000);
  const double tau = 2 * std::numbers::pi;
  CHECK(terrain.elevation(0) == terrain.elevation(tau));
  CHECK(terrain.elevation(-tau) == terrain.elevation(0));
  bool below_datum = false;
  for (const TerrainInterval interval :
       {TerrainInterval{0.1, 0.12}, {tau - 0.01, tau + 0.01}, {0, tau}}) {
    const auto limits = terrain.bounds(interval);
    for (int i = 0; i <= 3000; ++i) {
      const auto h = terrain.elevation(
          interval.begin_rad + (interval.end_rad - interval.begin_rad) * i / 3000
      );
      CHECK(h >= limits.minimum_m);
      CHECK(h <= limits.maximum_m);
      below_datum |= h < 0;
    }
  }
  CHECK(below_datum);
  CHECK_THROWS_AS(terrain.bounds({1, 0}), std::invalid_argument);
}

TEST_CASE(
    "Swept terrain coverage includes a moving footprint and handles the origin", "[terrain]"
) {
  const Vec2d from{100, -10}, to{100, 30};
  const double footprint = 5;
  const auto coverage = TerrainProfile::swept_coverage(from, to, footprint);
  for (int i = 0; i <= 100; ++i) {
    const auto center = from + (to - from) * (i / 100.0);
    for (int j = 0; j < 64; ++j) {
      const double theta = 2 * std::numbers::pi * j / 64;
      const auto point = center + footprint * Vec2d{std::cos(theta), std::sin(theta)};
      const auto angle = std::atan2(point.y, point.x);
      CHECK(angle >= coverage.begin_rad);
      CHECK(angle <= coverage.end_rad);
    }
  }
  const auto all = TerrainProfile::swept_coverage({-10, 0}, {10, 0}, 1);
  CHECK(all.begin_rad == 0);
  CHECK(all.end_rad == 2 * std::numbers::pi);
}

TEST_CASE(
    "Terrain uses the requested fractal scale and uncached elevation matches the physical profile",
    "[terrain]"
) {
  constexpr double radius_meters = 100000;
  TerrainProfile cached("Planet", radius_meters);
  const TerrainProfile uncached("Planet", radius_meters);
  CHECK(terrain_profile_definition::version == 2);
  CHECK(terrain_profile_definition::base_amplitude_m == 16);
  CHECK(terrain_profile_definition::fundamental_period_m == 48);
  CHECK(TerrainProfile::maximum_elevation_m == 28);
  for (const std::int64_t index : {0, 1, 100, 12345}) {
    const double angle_rad = 2 * std::numbers::pi * index / cached.sample_count();
    const double x = radius_meters / 48 * std::cos(angle_rad);
    const double y = radius_meters / 48 * std::sin(angle_rad);
    const auto seed = noise_seed(14695981039346656037ULL, "Planet");
    const double expected = 16 * (2 * perlin_noise(x, y, seed) - 1) +
                            8 * (2 * perlin_noise(2 * x, 2 * y, seed) - 1) +
                            4 * (2 * perlin_noise(4 * x, 4 * y, seed) - 1);
    CHECK(cached.sample(index) == Catch::Approx(expected).margin(1e-10));
  }
  for (const double longitude_rad : {0.0, 0.123, -1.7, 2 * std::numbers::pi - 1e-6})
    CHECK(uncached.elevation(longitude_rad) == cached.elevation(longitude_rad));
}
