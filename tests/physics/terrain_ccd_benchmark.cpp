#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <numeric>
#include <string_view>
#include <vector>

#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/surface_frame.hpp"
#include "flop/world/universe.hpp"

namespace flop::physics {

struct TerrainCcdBenchmarkAccess {
  static void set_bullet(PhysicsNeighborhood &world, world::CraftId id, bool bullet) {
    world.set_bullet_for_terrain_benchmark(id, bullet);
  }
};

} // namespace flop::physics

namespace {

using namespace flop;
using namespace flop::world;

constexpr double RADIUS_METERS = 1000;
constexpr double GRAVITY_M_PER_S2 = 9.8;
constexpr double STEP_SEC = 1.0 / 60;
constexpr int SUBSTEPS = 4;
constexpr int APPROACH_TRIALS = 9;
constexpr int APPROACH_STEPS = 8;
constexpr int POPULATION = 8;
constexpr int WARMUP_STEPS = 60;
constexpr int COST_STEPS = 120;
constexpr int COST_PAIRS = 8;

struct Site {
  std::int64_t segment;
  double longitude_rad;
  Vec2d center_meters;
  Vec2d outward;
};

std::array<Site, 2> sites(TerrainProfile &profile) {
  static_assert(terrain_profile_definition::version == 2);
  // find the mildest and steepest segments before timing the benchmark
  std::array<std::int64_t, 2> segments{};
  double mildest = std::numeric_limits<double>::infinity();
  double steepest = -1;
  double previous = profile.sample(0);
  for (std::int64_t i = 0; i < profile.sample_count(); ++i) {
    const double next = profile.sample(i + 1);
    const double difference = std::abs(next - previous);
    if (difference < mildest) {
      mildest = difference;
      segments[0] = i;
    }
    if (difference > steepest) {
      steepest = difference;
      segments[1] = i;
    }
    previous = next;
  }
  const double spacing_rad = 2 * std::numbers::pi / profile.sample_count();
  const auto sample = [&](std::int64_t index) {
    return Vec2d{RADIUS_METERS + profile.sample(index), 0}.rotate(index * spacing_rad);
  };
  std::array<Site, 2> result{};
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto segment = segments[i];
    const auto a = sample(segment);
    const auto b = sample(segment + 1);
    const auto edge = b - a;
    result[i] = {
        segment, (segment + 0.5) * spacing_rad, (a + b) / 2, -edge.perpendicular() / edge.length()
    };
  }
  return result;
}

struct Fixture {
  Universe universe{{.bodies = {{"Planet", RADIUS_METERS, GRAVITY_M_PER_S2, 86400, {}}}}};
  orbit::OriginId origin = universe.origin_id("Planet");
  SurfaceFrame frame;
  physics::PhysicsNeighborhood world;
  physics::PartColliders geometry;
  physics::AssemblySteps inputs;
  CraftId id;

  Fixture(
      TerrainProfile &profile,
      const Site &site,
      CollisionRepresentation representation,
      bool bullet,
      double half_extent_meters,
      double clearance_meters,
      double along_meters,
      Vec2d velocity_meters_per_sec,
      Vec2d acceleration_m_per_s2,
      double spin_rad_per_s
  ) :
      frame({std::numeric_limits<double>::infinity()}, {0, {site.center_meters, {}}, origin}),
      world(universe.orbital_origins(), frame.snapshot(), representation, true) {
    const std::array coverage{
        TerrainInterval{site.longitude_rad - 0.04, site.longitude_rad + 0.04}
    };
    world.prepare_terrain(universe.body("Planet").id(), profile, coverage, coverage);
    const double h = half_extent_meters;
    geometry.polygons = {{{-h, -h}, {h, -h}, {h, h}, {-h, h}}};
    const auto tangent = site.outward.perpendicular();
    const auto position_meters =
        site.center_meters + (clearance_meters + 2 * h) * site.outward + along_meters * tangent;
    const double angle_rad = std::atan2(site.outward.y, site.outward.x);
    const craft::PartTypeConfig type{
        "Pod", "Pod", 10, true, {{"bottom", {-h, 0}}, {"top", {h, 0}}}, {}, geometry
    };
    id = universe.add_craft(
        {"Pod",
         craft::CraftOrbitState{"Planet", {position_meters, velocity_meters_per_sec}, 0},
         {angle_rad, 0},
         {{"Pod", "lower", "Lower", {-h, 0}, 0, {{"top", "upper", "bottom"}}, {}},
          {"Pod", "upper", "Upper", {h, 0}, 0, {{"bottom", "lower", "top"}}, {}}}},
        {type}
    );
    const std::array colliders{geometry, geometry};
    world.add_craft(
        universe.craft(id),
        {0, {position_meters, velocity_meters_per_sec}, origin},
        colliders,
        {5, 4, 0.6f, 0.6f}
    );
    physics::TerrainCcdBenchmarkAccess::set_bullet(world, id, bullet);
    world.apply_rigid_increment(id, {}, spin_rad_per_s);
    inputs.emplace(
        id, physics::AssemblyStep{{}, {10, 10}, {acceleration_m_per_s2, acceleration_m_per_s2}}
    );
  }

  void advance() { world.step(inputs, STEP_SEC, SUBSTEPS); }
};

struct Approach {
  std::string_view name;
  double closing_meters_per_sec;
  double tangent_meters_per_sec;
  double spin_rad_per_s;
};

constexpr std::array approaches{
    Approach{"entry-direct", 54.5, 0, 0},
    Approach{"entry-oblique", 38, 39, 8},
    Approach{"entry-grazing", 4, 54, 0},
    Approach{"resident-direct", 84.5, 0, 0},
    Approach{"resident-grazing", 4, 84, 0},
};

struct ApproachResult {
  int misses{};
  int world_steps{};
  double deepest_meters{};
  double weld_meters{};
  double weld_rad{};
  double impact_ut_total_sec{};
};

void measure_weld(const Fixture &fixture, double &linear_meters, double &angular_rad) {
  for (const auto &weld : fixture.world.weld_separations(fixture.id)) {
    linear_meters = std::max(linear_meters, weld.linear_meters);
    angular_rad = std::max(angular_rad, weld.angular_rad);
  }
}

ApproachResult approach_result(
    TerrainProfile &profile,
    const Site &site,
    CollisionRepresentation representation,
    double half_extent_meters,
    const Approach &approach,
    bool bullet
) {
  ApproachResult result;
  for (int phase = 0; phase < APPROACH_TRIALS; ++phase) {
    const double initial_clearance_meters =
        approach.closing_meters_per_sec * STEP_SEC * (phase + 0.5) / APPROACH_TRIALS;
    const auto tangent = site.outward.perpendicular();
    Fixture fixture{
        profile,
        site,
        representation,
        bullet,
        half_extent_meters,
        initial_clearance_meters,
        -0.4,
        -approach.closing_meters_per_sec * site.outward + approach.tangent_meters_per_sec * tangent,
        -GRAVITY_M_PER_S2 * site.center_meters / site.center_meters.length(),
        approach.spin_rad_per_s
    };
    bool contacted = false;
    for (int step = 0; step < APPROACH_STEPS; ++step) {
      fixture.advance();
      result.world_steps += fixture.world.last_world_steps();
      for (const auto &sample : fixture.world.take_contact_samples()) {
        for (const auto &contact : sample.terrain) {
          if (!contacted && contact.normal_impulse_newton_sec > 0) {
            result.impact_ut_total_sec += contact.ut_sec;
            contacted = true;
          }
        }
      }
      for (const auto &part : fixture.world.part_states(fixture.id)) {
        for (const auto vertex_meters : fixture.geometry.polygons.front()) {
          const auto point_meters = fixture.world.snapshot().origin_offset_meters +
                                    part.pose.position_meters +
                                    vertex_meters.rotate(part.pose.angle_rad);
          const double longitude_rad = std::atan2(point_meters.y, point_meters.x);
          result.deepest_meters = std::max(
              result.deepest_meters,
              RADIUS_METERS + profile.elevation(longitude_rad) - point_meters.length()
          );
        }
      }
      measure_weld(fixture, result.weld_meters, result.weld_rad);
    }
    if (!contacted) ++result.misses;
  }
  return result;
}

struct CostResult {
  double mean_us;
  double p95_us;
  int supported_craft_steps;
  double disturbance_meters;
  double weld_meters;
  double weld_rad;
  int world_steps;
};

CostResult cost_result(
    TerrainProfile &profile,
    const Site &site,
    CollisionRepresentation representation,
    bool sliding,
    bool bullet
) {
  const auto tangent = site.outward.perpendicular();
  std::vector<std::unique_ptr<Fixture>> population;
  for (int i = 0; i < POPULATION; ++i) {
    population.push_back(
        std::make_unique<Fixture>(
            profile,
            site,
            representation,
            bullet,
            0.2,
            0.001,
            -0.65 + 0.02 * i,
            Vec2d{},
            -GRAVITY_M_PER_S2 * site.outward,
            0
        )
    );
  }
  const auto prepare_slide = [&](Fixture &fixture) {
    const auto velocity = fixture.world.assembly_motion(fixture.id).center_of_mass.velocity;
    fixture.world.apply_rigid_increment(fixture.id, (0.8 - velocity.dot(tangent)) * tangent, 0);
  };
  for (int step = 0; step < WARMUP_STEPS; ++step) {
    for (auto &fixture : population) {
      if (sliding) prepare_slide(*fixture);
      fixture->advance();
    }
  }

  std::vector<Vec2d> supported_positions_meters;
  for (auto &fixture : population) {
    supported_positions_meters.push_back(
        fixture->world.assembly_motion(fixture->id).center_of_mass.position
    );
    if (!sliding) fixture->world.apply_rigid_increment(fixture->id, 0.12 * site.outward, 0);
  }
  std::vector<double> times_us;
  times_us.reserve(COST_STEPS);
  CostResult result{};
  for (int step = 0; step < COST_STEPS; ++step) {
    if (sliding)
      for (auto &fixture : population)
        prepare_slide(*fixture);
    const auto before = std::chrono::steady_clock::now();
    for (auto &fixture : population)
      fixture->advance();
    const auto after = std::chrono::steady_clock::now();
    times_us.push_back(std::chrono::duration<double, std::micro>(after - before).count());
    for (std::size_t i = 0; i < population.size(); ++i) {
      const auto &fixture = *population[i];
      const auto position_meters =
          fixture.world.assembly_motion(fixture.id).center_of_mass.position;
      result.disturbance_meters = std::max(
          result.disturbance_meters,
          std::abs((position_meters - supported_positions_meters[i]).dot(site.outward))
      );
      result.supported_craft_steps += fixture.world.has_sustained_support(fixture.id);
      result.world_steps += fixture.world.last_world_steps();
      measure_weld(fixture, result.weld_meters, result.weld_rad);
    }
  }
  std::ranges::sort(times_us);
  result.mean_us = std::accumulate(times_us.begin(), times_us.end(), 0.0) / COST_STEPS;
  result.p95_us = times_us[(COST_STEPS * 95 + 99) / 100 - 1];
  return result;
}

void measure_surface_contact_rebuild(
    TerrainProfile &profile, const Site &site, CollisionRepresentation representation
) {
  Fixture warm{
      profile, site, representation, true, 0.2, 0.001, -0.4, {}, -GRAVITY_M_PER_S2 * site.outward, 0
  };
  for (int i = 0; i < 120; ++i)
    warm.advance();
  const bool warm_contact = warm.world.has_touching_contacts(warm.id);
  const auto &origins = warm.universe.orbital_origins();
  physics::PhysicsNeighborhood cold(origins, warm.world.snapshot(), representation, true);
  const std::array coverage{TerrainInterval{site.longitude_rad - 0.04, site.longitude_rad + 0.04}};
  cold.prepare_terrain(warm.universe.body("Planet").id(), profile, coverage, coverage);
  const auto identity =
      CoordTransform::between(origins, warm.world.snapshot(), warm.world.snapshot());
  const std::array shapes{warm.geometry, warm.geometry};
  cold.import_assembly(
      warm.universe.craft(warm.id), warm.world.export_assembly(warm.id), identity, shapes
  );
  const bool cold_contact = cold.has_touching_contacts(warm.id);
  double max_position_meters = 0, max_velocity_m_per_s = 0, warm_us = 0, cold_us = 0;
  int mismatch = 0;
  for (int i = 0; i < 60; ++i) {
    auto before = std::chrono::steady_clock::now();
    warm.advance();
    warm_us += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - before)
                   .count();
    before = std::chrono::steady_clock::now();
    cold.step(warm.inputs, STEP_SEC, SUBSTEPS);
    cold_us += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - before)
                   .count();
    const auto a = warm.world.assembly_motion(warm.id).center_of_mass;
    const auto b = cold.assembly_motion(warm.id).center_of_mass;
    max_position_meters = std::max(max_position_meters, (a.position - b.position).length());
    max_velocity_m_per_s = std::max(max_velocity_m_per_s, (a.velocity - b.velocity).length());
    mismatch += warm.world.has_touching_contacts(warm.id) != cold.has_touching_contacts(warm.id);
  }
  std::cout << (representation == CollisionRepresentation::detailed ? "detailed" : "compound")
            << ',' << site.segment << ',' << warm_contact << ',' << cold_contact << ',' << mismatch
            << ',' << max_position_meters << ',' << max_velocity_m_per_s << ',' << warm_us / 60
            << ',' << cold_us / 60 << '\n';
}

} // namespace

int main(int argc, char **argv) {
  const std::string_view mode = argc == 2 ? argv[1] : "all";
  if (argc > 2 ||
      (mode != "all" && mode != "approach" && mode != "cost" && mode != "contact-rebuild")) {
    std::cerr << "usage: flop_terrain_ccd_benchmark [all|approach|cost|contact-rebuild]\n";
    return EXIT_FAILURE;
  }
  TerrainProfile profile("Planet", RADIUS_METERS);
  const auto terrain_sites = sites(profile);
  std::cout << std::setprecision(9);
  if (mode == "contact-rebuild") {
    std::cout
        << "representation,segment,warm_contact_before,cold_contact_before,contact_mismatches,"
           "max_position_m,max_velocity_m_s,warm_mean_us,cold_mean_us\n";
    for (const auto &site : terrain_sites)
      for (const auto representation :
           {CollisionRepresentation::detailed, CollisionRepresentation::compound})
        measure_surface_contact_rebuild(profile, site, representation);
    return EXIT_SUCCESS;
  }
  if (mode != "cost") {
    std::cout << "representation,site,segment,half_extent_m,approach,bullet,trials,misses,"
                 "sampled_max_depth_m,max_weld_m,max_weld_rad,mean_impact_ut_sec,world_steps\n";
    for (const auto representation :
         {CollisionRepresentation::detailed, CollisionRepresentation::compound}) {
      const auto name =
          representation == CollisionRepresentation::detailed ? "detailed" : "compound";
      for (std::size_t site = 0; site < terrain_sites.size(); ++site) {
        for (const double size : {0.01, 0.025, 0.25}) {
          for (const auto &approach : approaches) {
            for (const bool bullet : {false, true}) {
              const auto r = approach_result(
                  profile, terrain_sites[site], representation, size, approach, bullet
              );
              const double mean_ut_sec = r.misses == APPROACH_TRIALS
                                             ? -1
                                             : r.impact_ut_total_sec / (APPROACH_TRIALS - r.misses);
              std::cout << name << ',' << (site == 0 ? "mild" : "steep") << ','
                        << terrain_sites[site].segment << ',' << size << ',' << approach.name << ','
                        << bullet << ',' << APPROACH_TRIALS << ',' << r.misses << ','
                        << r.deepest_meters << ',' << r.weld_meters << ',' << r.weld_rad << ','
                        << mean_ut_sec << ',' << r.world_steps << '\n';
            }
          }
        }
      }
    }
  }
  if (mode != "approach") {
    std::cout
        << "representation,motion,pair,bullet,population,steps,mean_us,p95_us,"
           "supported_craft_steps,max_normal_displacement_m,max_weld_m,max_weld_rad,world_steps\n";
    for (const auto representation :
         {CollisionRepresentation::detailed, CollisionRepresentation::compound}) {
      const auto name =
          representation == CollisionRepresentation::detailed ? "detailed" : "compound";
      for (const bool sliding : {false, true}) {
        for (int pair = 0; pair < COST_PAIRS; ++pair) {
          for (const bool bullet : {pair % 2 != 0, pair % 2 == 0}) {
            const auto r =
                cost_result(profile, terrain_sites.front(), representation, sliding, bullet);
            std::cout << name << ',' << (sliding ? "sliding" : "resting") << ',' << pair << ','
                      << bullet << ',' << POPULATION << ',' << COST_STEPS << ',' << r.mean_us << ','
                      << r.p95_us << ',' << r.supported_craft_steps << ',' << r.disturbance_meters
                      << ',' << r.weld_meters << ',' << r.weld_rad << ',' << r.world_steps << '\n';
          }
        }
      }
    }
  }
}
