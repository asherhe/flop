#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
#include <vector>

#include "flop/world/surface_frame.hpp"
#include "flop/world/universe.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {
using namespace flop;
using namespace flop::world;
using Clock = std::chrono::steady_clock;
constexpr double RADIUS_METERS = 10000;
constexpr double STEP_SEC = 1.0 / 60;

struct Summary {
  double mean_us;
  double p95_us;
};
Summary summarize(std::vector<double> samples) {
  std::ranges::sort(samples);
  return {std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size(),
          samples[(samples.size() * 95 + 99) / 100 - 1]};
}
template <typename F> double time_us(F &&operation) {
  const auto before = Clock::now();
  operation();
  return std::chrono::duration<double, std::micro>(Clock::now() - before).count();
}

CraftId add_parked(Universe &universe, TerrainProfile &terrain, double longitude_rad) {
  const auto distance_meters = RADIUS_METERS + terrain.elevation(longitude_rad) + 0.5;
  const auto position_meters = Vec2d{distance_meters, 0}.rotate(longitude_rad);
  const physics::PartColliders shape{.polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}};
  const auto id = universe.add_craft(
      {"Pod", craft::CraftOrbitState{"Planet", {position_meters, {}}, 0},
       {longitude_rad, 0}, {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
  test::UniversePhysicsAccess::set_landed(
      universe, id, {universe.body("Planet").id(), position_meters, longitude_rad}
  );
  return id;
}

void population(int count, double spacing_meters) {
  Universe universe({.bodies = {{"Planet", RADIUS_METERS, 8, 86400, {}}},
                     .physics = {.enabled = true}});
  TerrainProfile terrain{"Planet", RADIUS_METERS};
  std::vector<CraftId> ids;
  for (int i = 0; i < count; ++i)
    ids.push_back(add_parked(universe, terrain, i * spacing_meters / RADIUS_METERS));
  std::vector<double> steps;
  for (int i = 0; i < 120; ++i) {
    const auto elapsed = time_us([&] {
      const auto tick = test::UniverseTickAccess::tick(universe, STEP_SEC);
      if (tick.blocked) throw std::runtime_error("parked step blocked");
    });
    if (i >= 20) steps.push_back(elapsed);
  }
  for (const auto id : ids)
    if (!universe.landed_state(id)) throw std::runtime_error("parked craft unexpectedly woke");
  const auto timing = summarize(steps);
  std::vector<double> wakes;
  std::vector<double> wake_steps;
  for (int trial = 0; trial < 16; ++trial) {
    Universe fresh({.bodies = {{"Planet", RADIUS_METERS, 8, 86400, {}}},
                    .physics = {.enabled = true}});
    TerrainProfile fresh_terrain{"Planet", RADIUS_METERS};
    std::vector<CraftId> fresh_ids;
    for (int i = 0; i < count; ++i)
      fresh_ids.push_back(add_parked(fresh, fresh_terrain, i * spacing_meters / RADIUS_METERS));
    wakes.push_back(time_us([&] {
      if (!test::UniversePhysicsAccess::wake_landed(fresh, fresh_ids.front()))
        throw std::runtime_error("landed wake failed");
    }));
    if (fresh.landed_state(fresh_ids.front()) ||
        !test::UniversePhysicsAccess::neighborhood(fresh, fresh_ids.front()))
      throw std::runtime_error("landed wake did not create a neighborhood");
    wake_steps.push_back(time_us([&] {
      const auto tick = test::UniverseTickAccess::tick(fresh, STEP_SEC);
      if (tick.blocked) throw std::runtime_error("wake step blocked");
    }));
  }
  const auto wake = summarize(wakes);
  const auto wake_step = summarize(wake_steps);
  std::cout << "parked," << count << ',' << spacing_meters << ',' << timing.mean_us << ','
            << timing.p95_us << ',' << wake.mean_us << ',' << wake.p95_us << ','
            << wake_step.mean_us << ',' << wake_step.p95_us << "\n";
}

void chain_churn(double travel_meters) {
  Universe universe({.bodies = {{"Planet", RADIUS_METERS, 8, 86400, {}}}});
  TerrainProfile terrain{"Planet", RADIUS_METERS};
  SurfaceFrame frame({std::numeric_limits<double>::infinity()},
                     {0, {{RADIUS_METERS, 0}, {}}, universe.origin_id("Planet")});
  physics::PhysicsNeighborhood world(universe.orbital_origins(), frame.snapshot(),
                                     CollisionRepresentation::compound, true);
  std::vector<double> samples;
  std::size_t max_segments = 0;
  std::size_t added = 0;
  std::size_t removed = 0;
  std::set<TerrainSegmentId> previous;
  for (int i = 0; i < 140; ++i) {
    const double center_rad = i * travel_meters / RADIUS_METERS;
    const std::array install{TerrainInterval{center_rad - 8 / RADIUS_METERS, center_rad + 8 / RADIUS_METERS}};
    const std::array retain{TerrainInterval{center_rad - 64 / RADIUS_METERS, center_rad + 64 / RADIUS_METERS}};
    const auto elapsed = time_us([&] {
      world.prepare_terrain(universe.body("Planet").id(), terrain, install, retain);
    });
    const auto segments = world.terrain_segments();
    max_segments = std::max(max_segments, segments.size());
    std::set<TerrainSegmentId> current;
    for (const auto &segment : segments) current.insert(segment.id);
    if (i >= 20) {
      for (const auto &id : current) added += !previous.contains(id);
      for (const auto &id : previous) removed += !current.contains(id);
      samples.push_back(elapsed);
    }
    previous = std::move(current);
  }
  const auto timing = summarize(samples);
  std::cout << "chain," << travel_meters << ',' << timing.mean_us << ',' << timing.p95_us
            << ',' << max_segments << ',' << added << ',' << removed << "\n";
}
} // namespace

int main() try {
  std::cout << std::setprecision(8);
  std::cout << "kind,count,spacing_m,step_mean_us,step_p95_us,wake_mean_us,wake_p95_us,wake_step_mean_us,wake_step_p95_us\n";
  for (const int count : {1, 16, 64})
    for (const double spacing_meters : {20.0, 600.0}) population(count, spacing_meters);
  std::cout << "kind,travel_m,prepare_mean_us,prepare_p95_us,max_segments,segments_added,segments_removed\n";
  for (const double travel_meters : {0.0, 2.0, 64.0}) chain_churn(travel_meters);
  return EXIT_SUCCESS;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return EXIT_FAILURE;
}
