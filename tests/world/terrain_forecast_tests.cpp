#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/world/terrain_forecast.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using Catch::Approx;
using State = TerrainForecast::State;
using Clearance = TerrainForecast::Clearance;

TerrainForecast forecast(
    TerrainProfile &terrain,
    Vec2d position,
    Vec2d velocity,
    double duration,
    Vec2d acceleration = {},
    double day = 1e30,
    double supported_until = std::numeric_limits<double>::infinity(),
    std::vector<physics::InstantPartGeometry> geometry = {}
) {
  TerrainForecast::Motion motion;
  motion.body = static_cast<BodyId>(1);
  motion.rotation = {day};
  motion.trajectory = {0, {position, velocity}};
  motion.parts = std::move(geometry);
  if (acceleration != Vec2d{}) motion.prepared_loads.push_back({0, {}, acceleration, 0});
  return forecast_terrain(
      terrain,
      std::move(motion),
      0,
      duration,
      [&](double t) -> std::optional<CoordState> {
        if (t > supported_until) return {};
        return CoordState{
            {position + velocity * t + (0.5 * t * t) * acceleration, 0},
            velocity + t * acceleration,
            0
        };
      },
      [&](double, double) { return std::optional{acceleration.length()}; }
  );
}

TEST_CASE("Terrain radial clearance covers the entire path", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  const auto crossing = forecast(terrain, {1200, 0}, {-2400, 0}, 1);
  CHECK(crossing.state == State::attention);
  CHECK(crossing.ut_sec < 0.1);
  CHECK(crossing.certified_through_ut_sec <= crossing.ut_sec);
  REQUIRE(crossing.contact);
  CHECK(crossing.contact->outward_normal_body_fixed.length() == Approx(1));
  CHECK(
      crossing.contact->outward_normal_body_fixed.dot(
          crossing.contact->incoming_body_fixed_m_per_s
      ) < 0
  );

  const auto passing = forecast(terrain, {1200, 1200}, {-2400, 0}, 1);
  CHECK(passing.state == State::clear);
  CHECK(passing.clearance == Clearance::global_radial_separation);
}

TEST_CASE("Terrain forecast covers a winding body-fixed interval", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  std::int64_t low = 0;
  for (std::int64_t i = 1; i < terrain.sample_count(); ++i)
    if (terrain.sample(i) < terrain.sample(low)) low = i;
  const auto angle = 2 * std::numbers::pi * low / terrain.sample_count();
  const auto position =
      (terrain.radius_m() + terrain.sample(low) + 0.25) * Vec2d{std::cos(angle), std::sin(angle)};
  const auto held = forecast(terrain, position, {}, 1);
  REQUIRE(held.state == State::clear);
  const auto rotated = forecast(terrain, position, {}, 1, {}, 1);
  CHECK(rotated.state == State::attention);
  CHECK(rotated.ut_sec > 0);
  CHECK(rotated.ut_sec < 1);
}

TEST_CASE("Local relief clears motion within the global terrain envelope", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  const double radius = terrain.radius_m() + terrain.bounds({-0.001, 0.001}).maximum_m + 0.1;
  REQUIRE(radius < terrain.radius_m() + TerrainProfile::maximum_elevation_m);
  const auto clear = forecast(terrain, {radius, 0}, {}, 1);
  CHECK(clear.state == State::clear);
  CHECK(clear.clearance == Clearance::local_bounds);
}

TEST_CASE("A physical segment meets a leading craft part before its center", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  const double ground = terrain.radius_m() + terrain.elevation(0);
  const craft::PartId part("leading");
  const std::vector<physics::InstantPartGeometry> geometry{
      {part, {-1, 0}, 0, {{{-1, 0}, {1, -0.01}, {1, 0.01}}}}
  };
  const auto hit = forecast(
      terrain,
      {ground + 10, 0},
      {-10, 0},
      1,
      {},
      1e30,
      std::numeric_limits<double>::infinity(),
      geometry
  );
  REQUIRE(hit.state == State::attention);
  REQUIRE(hit.contact);
  CHECK(hit.contact->part == part);
  CHECK(hit.contact->segment >= 0);
  CHECK(hit.contact->segment < terrain.sample_count());
  CHECK(hit.ut_sec == Approx(0.8).margin(0.002));
  CHECK(hit.contact->point_body_fixed_m.x == Approx(ground).margin(0.01));
  CHECK(hit.contact->incoming_body_fixed_m_per_s.x == Approx(-10));

  const auto clear = forecast(
      terrain, {ground + 2.1, 0}, {}, 1, {}, 1e30, std::numeric_limits<double>::infinity(), geometry
  );
  CHECK(clear.state == State::clear);
}

TEST_CASE("A rotating terrain sweep gathers simultaneous part contacts", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  std::optional<double> longitude_rad;
  for (std::int64_t i = 0; i < terrain.sample_count(); ++i) {
    const double candidate = 2 * std::numbers::pi * i / terrain.sample_count();
    const double elevation_meters = terrain.elevation(candidate);
    if (std::abs(terrain.elevation(candidate - 0.004) - elevation_meters) < 0.1 &&
        std::abs(terrain.elevation(candidate + 0.004) - elevation_meters) < 0.1) {
      longitude_rad = candidate;
      break;
    }
  }
  REQUIRE(longitude_rad);
  const double surface_meters = terrain.radius_m() + terrain.elevation(*longitude_rad);
  const Vec2d center = Vec2d{surface_meters + 1, 0}.rotate(*longitude_rad);
  TerrainForecast::Motion motion;
  motion.rotation = {1e30};
  motion.parts = {
      {craft::PartId("left"), {}, 0, {{{0, -2}, {0.1, -1}, {0, -1}}}},
      {craft::PartId("right"), {}, 0, {{{0, -2}, {0, -1}, {-0.1, -1}}}}
  };
  const auto result = forecast_terrain(
      terrain,
      std::move(motion),
      0,
      1,
      [&](double ut_sec) -> std::optional<CoordState> {
        return CoordState{{center, *longitude_rad - 2 * ut_sec}, {}, -2};
      },
      [](double, double) { return std::optional{0.0}; }
  );
  REQUIRE(result.contact);
  CHECK(result.ut_sec > 0.1);
  CHECK(result.ut_sec < 0.8);
  CHECK(std::ranges::any_of(result.contact->simultaneous, [&](const auto &point) {
    return point.part != result.contact->part;
  }));
}

TEST_CASE("An uncertain terrain sweep retains its last safe contact candidate", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  const double surface_meters = terrain.radius_m() + terrain.elevation(0);
  TerrainForecast::Motion motion;
  motion.rotation = {std::numeric_limits<double>::infinity()};
  motion.position_uncertainty_m = 0.5;
  const auto result = forecast_terrain(
      terrain,
      std::move(motion),
      0,
      1,
      [&](double ut_sec) -> std::optional<CoordState> {
        return CoordState{{{surface_meters + 1 - ut_sec, 0}, 0}, {-1, 0}, 0};
      },
      [](double, double) { return std::optional{0.0}; }
  );
  CHECK_FALSE(result.contact);
  REQUIRE(result.possible_contact);
  CHECK(result.possible_contact->fallback == TerrainForecast::Fallback::solver_motion);
  // nearby slopes can shorten the certified prefix of the uncertainty footprint
  CHECK(result.certified_through_ut_sec >= 0.35);
  CHECK(result.certified_through_ut_sec <= 0.5);
}

TEST_CASE("Unresolved terrain motion leaves only a certified prefix", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  const auto result = forecast(terrain, {1200, 0}, {}, 1, {}, 1e30, 0.25);
  CHECK(result.state == State::certified_prefix);
  CHECK(result.certified_through_ut_sec == Approx(0.25));
  CHECK_FALSE(result.contact);
  const auto unknown = forecast(terrain, {1200, 0}, {}, 1, {}, 1e30, 0);
  CHECK(unknown.state == State::current_attention);
  CHECK(unknown.certified_through_ut_sec == 0);
}

TEST_CASE("Prepared downward thrust invalidates a clear coast", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  CHECK(forecast(terrain, {1010, 0}, {}, 1).state == State::clear);
  const auto powered = forecast(terrain, {1010, 0}, {}, 1, {-50, 0});
  CHECK(powered.state == State::attention);
  REQUIRE(powered.motion.prepared_loads.size() == 1);
  CHECK(powered.motion.prepared_loads.front().force_in_part_newtons.x == -50);
}

TEST_CASE("Prepared braking clears a predicted terrain strike", "[terrain]") {
  TerrainProfile terrain("Forecast", 1000);
  CHECK(forecast(terrain, {1010, 0}, {-30, 0}, 1).state == State::attention);
  const auto braking = forecast(terrain, {1010, 0}, {-30, 0}, 1, {120, 0});
  CHECK(braking.state == State::clear);
  CHECK(braking.certified_through_ut_sec == 1);
}

} // namespace
