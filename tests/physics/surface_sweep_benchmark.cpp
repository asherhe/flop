#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "flop/craft/plugins/config.hpp"
#include "flop/physics/contact_index.hpp"
#include "flop/utils/noise.hpp"
#include "flop/world/surface_frame.hpp"
#include "flop/world/terrain_forecast.hpp"
#include "flop/world/universe.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {
using namespace flop;
using namespace flop::world;
using test::UniversePhysicsAccess;
using test::UniverseTickAccess;
using Clock = std::chrono::steady_clock;
constexpr double RADIUS_METERS = 10000;
constexpr double DAY_SEC = 86400;
constexpr double STEP_SEC = 1.0 / 60;

struct Flight {
  TerrainProfile terrain{"Planet", RADIUS_METERS};
  Universe universe;
  explicit Flight(double gravity_m_per_s2 = 8) :
      universe(
          {.bodies = {{"Planet", RADIUS_METERS, gravity_m_per_s2, DAY_SEC, {}}},
           .physics = {.enabled = true}}
      ) {}
  const physics::PartColliders geometry{
      .polygons = {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}
  };

  CraftId add(
      double clearance_meters,
      Vec2d velocity_m_per_s,
      double longitude_rad = 0,
      bool resident = true,
      double spin_rad_per_s = 0
  ) {
    const double distance_meters =
        RADIUS_METERS + terrain.elevation(longitude_rad) + clearance_meters;
    const auto position = Vec2d{distance_meters, 0}.rotate(longitude_rad);
    const auto rotation_m_per_s = 2 * std::numbers::pi * distance_meters / DAY_SEC;
    const auto velocity = (velocity_m_per_s + Vec2d{0, rotation_m_per_s}).rotate(longitude_rad);
    const auto id = universe.add_craft(
        {"Pod",
         craft::CraftOrbitState{"Planet", {position, velocity}, 0},
         {longitude_rad, spin_rad_per_s * 10 / 6},
         {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
        {{"Pod", "Pod", 10, true, {}, {}, geometry}}
    );
    if (resident) {
      const std::array shapes{geometry};
      UniversePhysicsAccess::enable(universe, id, id, shapes, {5, 4, 0.6f, 0.6f}, {100, 10}, 4);
    }
    return id;
  }
  bool surface(CraftId id) {
    const auto *world = UniversePhysicsAccess::neighborhood(universe, id);
    return world && std::holds_alternative<SurfaceFrame>(
                        UniversePhysicsAccess::resident(universe, id).frame
                    );
  }
};

void admission(
    double clearance_meters,
    double radial_m_per_s,
    double tangent_m_per_s,
    double spin_rad_per_s = 0,
    int tick_count = 30,
    bool stop_on_contact = false
) {
  Flight flight;
  const auto id =
      flight.add(clearance_meters, {radial_m_per_s, tangent_m_per_s}, 0, true, spin_rad_per_s);
  int entries = 0, releases = 0, blocked = 0, contacts = 0, fallbacks = 0, unknown = 0;
  int steps = 0;
  std::size_t added = 0, removed = 0;
  std::set<TerrainSegmentId> previous;
  double max_depth_meters = 0;
  std::size_t missing_near_ground = 0, near_ground_checks = 0;
  double total_us = 0;
  double entry_ut_sec = -1, contact_ut_sec = -1, entry_part_speed = -1;
  double minimum_clearance = std::numeric_limits<double>::infinity();
  for (int i = 0; i < tick_count; ++i) {
    const auto before = Clock::now();
    ++steps;
    const auto tick = UniverseTickAccess::tick(flight.universe, STEP_SEC);
    total_us += std::chrono::duration<double, std::micro>(Clock::now() - before).count();
    if (tick.blocked) {
      ++blocked;
      break;
    }
    for (const auto &fact : tick.facts) {
      if (const auto *entry = std::get_if<SurfaceAdmission>(&fact)) {
        entries += entry->decision == SurfaceAdmission::Decision::enter;
        if (entry->decision == SurfaceAdmission::Decision::enter && entry_ut_sec < 0) {
          entry_ut_sec = entry->ut_sec;
          entry_part_speed = entry->part_speed_m_per_s;
        }
        releases += entry->decision == SurfaceAdmission::Decision::release;
      }
      if (const auto *contact = std::get_if<TerrainContact>(&fact)) {
        ++contacts;
        if (contact_ut_sec < 0) contact_ut_sec = contact->ut_sec;
      }
      if (std::holds_alternative<TerrainCollisionDiagnostic>(fact)) ++fallbacks;
      if (const auto *diagnostic = std::get_if<ContactRefinementDiagnostic>(&fact))
        unknown += diagnostic->stats.inconclusive_casts + diagnostic->stats.invalid_motion_queries;
    }
    std::set<TerrainSegmentId> current;
    if (const auto *world = UniversePhysicsAccess::neighborhood(flight.universe, id)) {
      for (const auto &segment : world->terrain_segments())
        current.insert(segment.id);
    }
    for (const auto &segment : current)
      added += !previous.contains(segment);
    for (const auto &segment : previous)
      removed += !current.contains(segment);
    previous = std::move(current);
    const auto state = flight.universe.sample_live_craft(id, flight.universe.origin_id("Planet"));
    if (state) {
      const auto fixed = state->state.position.rotate(
          -flight.universe.body("Planet").rotation().angle_rad(flight.universe.ut_sec())
      );
      const auto longitude = std::atan2(fixed.y, fixed.x);
      const double center_clearance =
          fixed.length() - RADIUS_METERS - flight.terrain.elevation(longitude);
      minimum_clearance = std::min(minimum_clearance, center_clearance);
      const auto &body = flight.universe.body("Planet");
      const CoordFrameSnapshot frame{
          {flight.universe.ut_sec(), {}, flight.universe.origin_id("Planet")},
          body.rotation().angle_rad(flight.universe.ut_sec()),
          body.rotation().rate_rad_per_s()
      };
      for (const auto &part : flight.universe.sample_craft_parts(id, frame)) {
        for (const auto corner : flight.geometry.polygons.front()) {
          const auto point = part.pose.position_meters + corner.rotate(part.pose.angle_rad);
          const double angle = std::atan2(point.y, point.x);
          max_depth_meters = std::max(
              max_depth_meters, RADIUS_METERS + flight.terrain.elevation(angle) - point.length()
          );
          if (flight.surface(id) && center_clearance < 2) {
            const auto count = flight.terrain.sample_count();
            auto index =
                static_cast<std::int64_t>(std::floor(angle * count / (2 * std::numbers::pi))) %
                count;
            if (index < 0) index += count;
            ++near_ground_checks;
            missing_near_ground += !previous.contains({body.id(), index});
          }
        }
      }
    }
    if (stop_on_contact && contacts) break;
  }
  std::cout << "admission," << clearance_meters << ',' << radial_m_per_s << ',' << tangent_m_per_s
            << ',' << spin_rad_per_s << ',' << entries << ',' << releases << ',' << contacts << ','
            << fallbacks << ',' << blocked << ',' << unknown << ',' << added << ',' << removed
            << ',' << minimum_clearance << ',' << total_us / steps << ',' << entry_ut_sec << ','
            << contact_ut_sec << ',' << entry_part_speed << ',' << max_depth_meters << ','
            << near_ground_checks << ',' << missing_near_ground << '\n';
}

void grouping(double separation_meters, int count) {
  Flight flight;
  std::vector<CraftId> ids;
  for (int i = 0; i < count; ++i)
    ids.push_back(flight.add(33, {}, i * separation_meters / RADIUS_METERS));
  const auto before = Clock::now();
  const auto tick = UniverseTickAccess::tick(flight.universe, 0.004);
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  int links = 0, declines = 0;
  std::size_t pairs = 0, searched = 0;
  for (const auto &fact : tick.facts) {
    if (const auto *link = std::get_if<SurfaceGrouping>(&fact)) {
      if (link->decline) ++declines;
      else ++links;
    }
    if (const auto *forecast = std::get_if<EncounterReforecast>(&fact)) {
      pairs += forecast->candidate_pairs;
      searched += forecast->searched_pairs;
    }
  }
  std::set<const physics::PhysicsNeighborhood *> worlds;
  for (const auto id : ids)
    worlds.insert(UniversePhysicsAccess::neighborhood(flight.universe, id));
  worlds.erase(nullptr);
  std::cout << "group," << count << ',' << separation_meters << ',' << worlds.size() << ',' << links
            << ',' << declines << ',' << pairs << ',' << searched << ','
            << static_cast<bool>(tick.blocked) << ',' << elapsed_us << '\n';
}

void rapid(std::int64_t segment, double normal_m_per_s, double tangent_m_per_s) {
  TerrainProfile terrain{"Planet", 1000};
  const double spacing_rad = 2 * std::numbers::pi / terrain.sample_count();
  const auto sample = [&](std::int64_t index) {
    return Vec2d{1000 + terrain.sample(index), 0}.rotate(index * spacing_rad);
  };
  const auto a = sample(segment), b = sample(segment + 1);
  const auto midpoint = (a + b) / 2;
  const auto edge = b - a;
  const auto outward = -edge.perpendicular() / edge.length();
  const auto position = midpoint + 4 * outward;
  const auto velocity = -normal_m_per_s * outward + tangent_m_per_s * outward.perpendicular();
  const std::vector<physics::InstantPartGeometry> parts{
      {craft::PartId("pod"), {}, 0, {{{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}}}}
  };
  int sampled = 0, bounds = 0;
  TerrainForecast::Motion motion;
  motion.rotation = {std::numeric_limits<double>::infinity()};
  motion.trajectory = {0, {position, velocity}};
  motion.parts = parts;
  const auto before = Clock::now();
  const auto result = forecast_terrain(
      terrain,
      std::move(motion),
      0,
      0.5,
      [&](double t) -> std::optional<CoordState> {
        ++sampled;
        return CoordState{{position + velocity * t, 0}, velocity, 0};
      },
      [&](double, double) -> std::optional<double> {
        ++bounds;
        return 0.0;
      }
  );
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  const bool fallback = result.contact && result.contact->fallback.has_value();
  const bool possible_fallback =
      result.possible_contact && result.possible_contact->fallback.has_value();
  std::cout << "rapid," << segment << ',' << normal_m_per_s << ',' << tangent_m_per_s << ','
            << static_cast<int>(result.state) << ',' << static_cast<bool>(result.contact) << ','
            << static_cast<bool>(result.possible_contact) << ',' << fallback << ','
            << possible_fallback << ',' << sampled << ',' << bounds << ',' << elapsed_us << '\n';
}
void support(
    double longitude_rad,
    double gravity_m_per_s2,
    double half_width_meters,
    double half_height_meters,
    bool controlled,
    bool warp_during_support
) {
  constexpr double radius_meters = 1000;
  constexpr double day_sec = 100;
  TerrainProfile terrain{"Planet", radius_meters};
  Universe universe(
      {.bodies = {{"Planet", radius_meters, gravity_m_per_s2, day_sec, {}}},
       .physics = {.enabled = true}}
  );
  const auto distance_meters =
      radius_meters + terrain.elevation(longitude_rad) + half_height_meters + 1.5;
  const auto position = Vec2d{distance_meters, 0}.rotate(longitude_rad);
  const auto velocity =
      Vec2d{-2, distance_meters * 2 * std::numbers::pi / day_sec}.rotate(longitude_rad);
  const physics::PartColliders geometry{
      .polygons = {
          {{-half_height_meters, -half_width_meters},
           {half_height_meters, -half_width_meters},
           {half_height_meters, half_width_meters},
           {-half_height_meters, half_width_meters}}
      }
  };
  const auto id = universe.add_craft(
      {"Lander",
       craft::CraftOrbitState{"Planet", {position, velocity}, 0},
       {longitude_rad, 0},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
       true},
      {{"Pod", "Pod", 10, true, {}, {}, geometry}}
  );
  if (controlled && !universe.open_control(id)) throw std::runtime_error("control setup failed");
  int supports = 0, settlements = 0, blocked = 0, first_support = -1, early_rails = -1;
  double previous_speed = 0, previous_spin = 0, speed_before_settlement = -1,
         spin_before_settlement = -1;
  double first_contact_ut_sec = -1, first_support_ut_sec = -1;
  int block_reason = -1;
  std::string block_detail;
  double max_depth_meters = 0, max_outward_m_per_s = 0, max_spin_rad_per_s = 0;
  int steps = 0;
  for (; steps < 1200 && !universe.landed_state(id); ++steps) {
    TickResult tick;
    if (early_rails >= 0) {
      auto step = universe.step();
      tick.facts = std::move(step.facts);
      tick.blocked = std::move(step.blocked);
      tick.candidates = std::move(step.candidates);
      if (!step.advanced && !tick.blocked) throw std::runtime_error("warp step did not advance");
    } else {
      tick = UniverseTickAccess::tick(universe, STEP_SEC);
    }
    for (const auto &fact : tick.facts) {
      if (const auto *contact = std::get_if<TerrainContact>(&fact);
          contact && first_contact_ut_sec < 0)
        first_contact_ut_sec = contact->ut_sec;
      if (std::holds_alternative<LandedSettlement>(fact)) {
        ++settlements;
        speed_before_settlement = previous_speed;
        spin_before_settlement = previous_spin;
      }
    }
    if (tick.blocked) {
      ++blocked;
      block_reason = static_cast<int>(tick.blocked->reason);
      block_detail = tick.blocked->detail;
      break;
    }
    if (const auto *local = UniversePhysicsAccess::neighborhood(universe, id)) {
      if (local->has_sustained_support(id)) {
        ++supports;
        if (first_support < 0) {
          first_support = steps;
          first_support_ut_sec = universe.ut_sec();
          if (warp_during_support) {
            universe.submit(StepWarp{20});
            const auto result = universe.step(StepRequest::service);
            if (result.blocked) {
              ++blocked;
              block_reason = static_cast<int>(result.blocked->reason);
              block_detail = result.blocked->detail;
            }
            early_rails = universe.warp().rails_only;
          }
        }
      }
    }
    const auto &body = universe.body("Planet");
    const CoordFrameSnapshot frame{
        {universe.ut_sec(), {}, universe.origin_id("Planet")},
        body.rotation().angle_rad(universe.ut_sec()),
        body.rotation().rate_rad_per_s()
    };
    const auto parts = universe.sample_craft_parts(id, frame);
    if (parts.empty()) continue;
    const auto &part = parts.front();
    previous_speed = part.velocity_m_per_s.length();
    previous_spin = std::abs(part.angular_velocity_rad_per_s);
    const auto outward = part.pose.position_meters / part.pose.position_meters.length();
    max_outward_m_per_s = std::max(max_outward_m_per_s, part.velocity_m_per_s.dot(outward));
    max_spin_rad_per_s = std::max(max_spin_rad_per_s, std::abs(part.angular_velocity_rad_per_s));
    for (const auto corner : geometry.polygons.front()) {
      const auto point = part.pose.position_meters + corner.rotate(part.pose.angle_rad);
      const auto longitude = std::atan2(point.y, point.x);
      max_depth_meters =
          std::max(max_depth_meters, radius_meters + terrain.elevation(longitude) - point.length());
    }
  }
  int warp_rails = 0;
  if (universe.landed_state(id)) {
    universe.submit(StepWarp{20});
    const auto result = universe.step(StepRequest::service);
    warp_rails = !result.blocked && universe.warp().rails_only;
  }
  std::cout << "support," << longitude_rad << ',' << gravity_m_per_s2 << ',' << half_width_meters
            << ',' << half_height_meters << ',' << controlled << ',' << warp_during_support << ','
            << first_support << ',' << supports << ',' << settlements << ',' << steps << ','
            << blocked << ',' << max_depth_meters << ',' << max_outward_m_per_s << ','
            << max_spin_rad_per_s << ',' << warp_rails << ',' << early_rails << ','
            << speed_before_settlement << ',' << spin_before_settlement << ','
            << first_contact_ut_sec << ',' << first_support_ut_sec << ',' << block_reason << ','
            << std::quoted(block_detail) << '\n';
}

void coverage(double install_margin_meters, double retain_margin_meters, double movement_meters) {
  Flight flight;
  const auto origin = flight.universe.origin_id("Planet");
  SurfaceFrame frame(
      {std::numeric_limits<double>::infinity()}, {0, {{RADIUS_METERS, 0}, {}}, origin}
  );
  physics::PhysicsNeighborhood local(
      flight.universe.orbital_origins(), frame.snapshot(), CollisionRepresentation::compound, true
  );
  std::set<TerrainSegmentId> previous;
  std::size_t missing = 0, added = 0, removed = 0;
  double total_us = 0;
  for (int i = 0; i < 150; ++i) {
    const double longitude = i * movement_meters / RADIUS_METERS;
    const std::array install{TerrainInterval{
        longitude - install_margin_meters / RADIUS_METERS,
        longitude + install_margin_meters / RADIUS_METERS
    }};
    const std::array retain{TerrainInterval{
        longitude - retain_margin_meters / RADIUS_METERS,
        longitude + retain_margin_meters / RADIUS_METERS
    }};
    const auto before = Clock::now();
    local.prepare_terrain(flight.universe.body("Planet").id(), flight.terrain, install, retain);
    total_us += std::chrono::duration<double, std::micro>(Clock::now() - before).count();
    std::set<TerrainSegmentId> current;
    for (const auto &segment : local.terrain_segments())
      current.insert(segment.id);
    const auto index =
        static_cast<std::int64_t>(
            std::floor(longitude * flight.terrain.sample_count() / (2 * std::numbers::pi))
        ) %
        flight.terrain.sample_count();
    for (int offset : {-1, 0, 1}) {
      const auto wrapped =
          (index + offset + flight.terrain.sample_count()) % flight.terrain.sample_count();
      missing += !current.contains({flight.universe.body("Planet").id(), wrapped});
    }
    for (const auto &id : current)
      added += !previous.contains(id);
    for (const auto &id : previous)
      removed += !current.contains(id);
    previous = std::move(current);
  }
  std::cout << "coverage," << install_margin_meters << ',' << retain_margin_meters << ','
            << movement_meters << ',' << missing << ',' << added << ',' << removed << ','
            << total_us / 150 << '\n';
}

void aliasing() {
  namespace definition = terrain_profile_definition;
  TerrainProfile terrain{"Planet", 1000};
  const auto seed = noise_seed(definition::seed_basis, "Planet");
  double maximum_error_meters = 0, maximum_steep_error_meters = 0;
  double max_slope = 0;
  std::int64_t steep = 0;
  const double delta = 2 * std::numbers::pi / terrain.sample_count();
  for (std::int64_t i = 0; i < terrain.sample_count(); ++i) {
    const double slope = std::abs(terrain.sample(i + 1) - terrain.sample(i)) / terrain.spacing_m();
    if (slope > max_slope) {
      max_slope = slope;
      steep = i;
    }
    for (int phase = 1; phase < 8; ++phase) {
      const double angle = (i + phase / 8.0) * delta;
      const double x = 1000 * definition::embedding_scale_per_m * std::cos(angle);
      const double y = 1000 * definition::embedding_scale_per_m * std::sin(angle);
      double amplitude = definition::base_amplitude_m, scale = 1, raw = 0;
      for (int octave = 0; octave < definition::octaves; ++octave) {
        raw += amplitude * (2 * perlin_noise(x * scale, y * scale, seed) - 1);
        amplitude *= definition::gain;
        scale *= definition::lacunarity;
      }
      const double error = std::abs(raw - terrain.elevation(angle));
      maximum_error_meters = std::max(maximum_error_meters, error);
      if (slope >= 0.8) maximum_steep_error_meters = std::max(maximum_steep_error_meters, error);
    }
  }
  std::cout << "alias," << terrain.spacing_m() << ',' << terrain.sample_count() << ',' << max_slope
            << ',' << steep << ',' << maximum_error_meters << ',' << maximum_steep_error_meters
            << '\n';
}

void recenter(double separation_meters) {
  Flight surface;
  Flight reference;
  const auto longitude = 2 * std::asin(separation_meters / (2 * (RADIUS_METERS + 1500)));
  const auto anchor = surface.add(1500, {}, 0);
  const auto distant = surface.add(1500, {}, longitude, false);
  const auto reference_anchor = reference.add(1500, {}, 0);
  const auto reference_distant = reference.add(1500, {}, longitude, false);
  const std::array shapes{surface.geometry};
  UniversePhysicsAccess::add(surface.universe, distant, shapes, {5, 4, 0.6f, 0.6f});
  UniversePhysicsAccess::add(reference.universe, reference_distant, shapes, {5, 4, 0.6f, 0.6f});
  if (!UniversePhysicsAccess::transfer_frame(surface.universe, anchor, "Planet"))
    throw std::runtime_error("surface transfer failed");
  const auto *local = UniversePhysicsAccess::neighborhood(surface.universe, anchor);
  const auto before_origin = local->snapshot().origin_offset_meters;
  const auto before = Clock::now();
  const auto tick = UniverseTickAccess::tick(surface.universe, STEP_SEC);
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  const auto reference_tick = UniverseTickAccess::tick(reference.universe, STEP_SEC);
  local = UniversePhysicsAccess::neighborhood(surface.universe, anchor);
  const double moved =
      local ? (local->snapshot().origin_offset_meters - before_origin).length() : -1;
  const auto state =
      surface.universe.sample_live_craft(distant, surface.universe.origin_id("Planet"));
  const auto expected = reference.universe.sample_live_craft(
      reference_distant, reference.universe.origin_id("Planet")
  );
  const double position_error =
      state && expected ? (state->state.position - expected->state.position).length() : -1;
  const double velocity_error =
      state && expected ? (state->state.velocity - expected->state.velocity).length() : -1;
  std::cout << "recenter," << separation_meters << ',' << moved << ',' << position_error << ','
            << velocity_error << ',' << static_cast<bool>(tick.blocked || reference_tick.blocked)
            << ',' << elapsed_us << '\n';
}

void footprint(double segment_span) {
  Flight flight;
  const auto origin = flight.universe.origin_id("Planet");
  SurfaceFrame frame(
      {std::numeric_limits<double>::infinity()}, {0, {{RADIUS_METERS, 0}, {}}, origin}
  );
  physics::PhysicsNeighborhood local(
      flight.universe.orbital_origins(), frame.snapshot(), CollisionRepresentation::compound, true
  );
  const double angle = 2 * std::numbers::pi * segment_span / flight.terrain.sample_count();
  const std::array interval{TerrainInterval{0, angle}};
  bool rejected = false;
  const auto before = Clock::now();
  try {
    local.prepare_terrain(flight.universe.body("Planet").id(), flight.terrain, interval, interval);
  } catch (const std::domain_error &) {
    rejected = true;
  }
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  std::cout << "footprint," << segment_span << ',' << rejected << ','
            << local.terrain_segments().size() << ',' << elapsed_us << '\n';
}

void grouped_landing(int count) {
  Flight flight;
  std::vector<CraftId> ids;
  for (int i = 0; i < count; ++i)
    ids.push_back(flight.add(3, {-2, 0}, i * 10 / RADIUS_METERS));
  int ticks = 0, settlements = 0, blocked = 0, links = 0;
  double total_us = 0, maximum_us = 0;
  for (; ticks < 1200; ++ticks) {
    const auto before = Clock::now();
    const auto tick = UniverseTickAccess::tick(flight.universe, STEP_SEC);
    const auto elapsed_us =
        std::chrono::duration<double, std::micro>(Clock::now() - before).count();
    total_us += elapsed_us;
    maximum_us = std::max(maximum_us, elapsed_us);
    if (tick.blocked) {
      ++blocked;
      ++ticks;
      break;
    }
    for (const auto &fact : tick.facts) {
      settlements += std::holds_alternative<LandedSettlement>(fact);
      if (const auto *link = std::get_if<SurfaceGrouping>(&fact); link && !link->decline) ++links;
    }
    if (std::ranges::all_of(ids, [&](CraftId id) { return flight.universe.landed_state(id); })) {
      ++ticks;
      break;
    }
  }
  const auto parked =
      std::ranges::count_if(ids, [&](CraftId id) { return flight.universe.landed_state(id); });
  std::cout << "landing," << count << ',' << ticks << ',' << settlements << ',' << parked << ','
            << links << ',' << blocked << ',' << total_us / ticks << ',' << maximum_us << '\n';
}

void release(double velocity_m_per_s, double spin_rad_per_s) {
  Flight flight;
  const auto id = flight.add(20, {});
  const auto initial = UniverseTickAccess::tick(flight.universe, 0.004);
  if (initial.blocked || !flight.surface(id)) throw std::runtime_error("release setup failed");
  auto &local = UniversePhysicsAccess::resident(flight.universe, id);
  local.world.apply_rigid_increment(id, {0, velocity_m_per_s}, spin_rad_per_s);
  const auto result = UniverseTickAccess::tick(flight.universe, 0.004);
  int releases = 0;
  double observed_speed = -1, observed_part_speed = -1;
  for (const auto &fact : result.facts) {
    if (const auto *entry = std::get_if<SurfaceAdmission>(&fact)) {
      if (entry->decision == SurfaceAdmission::Decision::release) {
        ++releases;
        observed_speed = entry->surface_speed_m_per_s;
        observed_part_speed = entry->part_speed_m_per_s;
      }
    }
  }
  std::cout << "release," << velocity_m_per_s << ',' << spin_rad_per_s << ',' << releases << ','
            << flight.surface(id) << ',' << observed_speed << ',' << observed_part_speed << ','
            << static_cast<bool>(result.blocked) << '\n';
}

void pair_index(int count, double spacing_meters) {
  struct Bounds {
    int id;
    b2AABB bounds;
  };
  std::vector<Bounds> bounds;
  for (int i = 0; i < count; ++i) {
    const float x = static_cast<float>(i * spacing_meters);
    bounds.push_back({i, {{x - 0.52f, -0.52f}, {x + 0.52f, 0.52f}}});
  }
  int overlaps = 0;
  const auto before = Clock::now();
  physics::visit_swept_overlaps(std::span(bounds), [&](const Bounds &, const Bounds &) {
    ++overlaps;
  });
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  std::cout << "pair_index," << count << ',' << spacing_meters << ',' << overlaps << ','
            << count * (count - 1) / 2 << ',' << elapsed_us << '\n';
}

void chain_recenter(int chunks) {
  Flight flight;
  const auto origin = flight.universe.origin_id("Planet");
  SurfaceFrame frame(
      {std::numeric_limits<double>::infinity()}, {0, {{RADIUS_METERS, 0}, {}}, origin}
  );
  physics::PhysicsNeighborhood local(
      flight.universe.orbital_origins(), frame.snapshot(), CollisionRepresentation::compound, true
  );
  const double span = (chunks * TerrainProfile::segments_per_chunk - 3) * 2 * std::numbers::pi /
                      flight.terrain.sample_count();
  const std::array coverage{TerrainInterval{0, span}};
  local.prepare_terrain(flight.universe.body("Planet").id(), flight.terrain, coverage, coverage);
  const auto initial = local.terrain_segments();
  auto step = frame.prepare_step(0.001);
  (void)local.step_in_frame(
      {}, step.motion().end(), [&](double ut_sec) { return step.snapshot_at(ut_sec); }, 4, false
  );
  const Vec2d shift{4001, 0};
  const auto motion = frame.finish_step(std::move(step), flight.universe.orbital_origins(), shift);
  if (!motion) throw std::runtime_error("recenter frame failed");
  const auto before = Clock::now();
  local.finish_frame_step(*motion);
  const auto elapsed_us = std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  const auto after = local.terrain_segments();
  double max_error = 0;
  if (initial.size() != after.size()) throw std::runtime_error("recenter changed segment count");
  for (std::size_t i = 0; i < initial.size(); ++i) {
    if (initial[i].id != after[i].id) throw std::runtime_error("recenter changed segment identity");
    max_error =
        std::max(max_error, (after[i].first_meters + shift - initial[i].first_meters).length());
  }
  std::cout << "chain_recenter," << chunks << ',' << initial.size() << ',' << max_error << ','
            << elapsed_us << '\n';
}

void group_release(double separation_meters) {
  Flight flight(0.01);
  const auto first = flight.add(32, {});
  const auto second = flight.add(32, {0, 10}, separation_meters / RADIUS_METERS);
  const auto initial = UniverseTickAccess::tick(flight.universe, 0.004);
  if (initial.blocked) throw std::runtime_error("group release setup blocked");
  const bool shared_initially = UniversePhysicsAccess::neighborhood(flight.universe, first) ==
                                UniversePhysicsAccess::neighborhood(flight.universe, second);
  double last_shared = separation_meters, split_distance = -1;
  int blocked = 0, steps = 0;
  for (; shared_initially && steps < 120; ++steps) {
    const auto result = UniverseTickAccess::tick(flight.universe, 0.1);
    if (result.blocked) {
      ++blocked;
      break;
    }
    const auto a = flight.universe.sample_live_craft(first);
    const auto b = flight.universe.sample_live_craft(second);
    if (!a || !b) throw std::runtime_error("group release sample unavailable");
    const double distance = (a->state.position - b->state.position).length();
    if (UniversePhysicsAccess::neighborhood(flight.universe, first) !=
        UniversePhysicsAccess::neighborhood(flight.universe, second)) {
      split_distance = distance;
      break;
    }
    last_shared = distance;
  }
  std::cout << "group_release," << separation_meters << ',' << shared_initially << ','
            << last_shared << ',' << split_distance << ',' << steps << ',' << blocked << '\n';
}

void rapid_universe(std::int64_t segment, double normal_m_per_s, double tangent_m_per_s) {
  Flight flight;
  const double longitude = 2 * std::numbers::pi * (segment + 0.5) / flight.terrain.sample_count();
  const auto id = flight.add(25, {-normal_m_per_s, tangent_m_per_s}, longitude, false);
  const double duration = tangent_m_per_s == 0 ? std::min(0.3, 30 / normal_m_per_s) : 0.1;
  const auto before = Clock::now();
  const auto result = UniverseTickAccess::tick(flight.universe, duration);
  const double elapsed_us =
      std::chrono::duration<double, std::micro>(Clock::now() - before).count();
  int contacts = 0, fallbacks = 0, candidates = 0;
  for (const auto &fact : result.facts) {
    if (const auto *contact = std::get_if<TerrainContact>(&fact);
        contact && contact->part.craft == id)
      ++contacts;
    if (const auto *diagnostic = std::get_if<TerrainCollisionDiagnostic>(&fact);
        diagnostic && diagnostic->craft_id == id)
      ++fallbacks;
  }
  for (const auto &candidate : result.candidates)
    candidates += candidate.craft_id == id && candidate.terrain_contact.has_value();
  std::cout << "rapid_universe," << segment << ',' << normal_m_per_s << ',' << tangent_m_per_s
            << ',' << duration << ',' << contacts << ',' << fallbacks << ',' << candidates << ','
            << static_cast<bool>(result.blocked) << ',' << elapsed_us << '\n';
}

void clearance_release(double initial_speed_m_per_s) {
  Flight flight;
  const auto id = flight.add(30, {initial_speed_m_per_s, 0});
  int entries = 0, releases = 0, blocked = 0;
  double last_retained_meters = -1, released_meters = -1;
  for (int i = 0; i < 200; ++i) {
    const auto result = UniverseTickAccess::tick(flight.universe, 0.02);
    for (const auto &fact : result.facts) {
      if (const auto *admission = std::get_if<SurfaceAdmission>(&fact)) {
        if (admission->decision == SurfaceAdmission::Decision::enter) ++entries;
        if (admission->decision == SurfaceAdmission::Decision::release) {
          ++releases;
          released_meters = admission->clearance_meters;
        }
      }
    }
    if (result.blocked) {
      ++blocked;
      break;
    }
    const auto sample = flight.universe.sample_live_craft(id, flight.universe.origin_id("Planet"));
    if (sample && flight.surface(id)) {
      const auto fixed = sample->state.position.rotate(
          -flight.universe.body("Planet").rotation().angle_rad(flight.universe.ut_sec())
      );
      last_retained_meters =
          fixed.length() - RADIUS_METERS - flight.terrain.elevation(std::atan2(fixed.y, fixed.x));
    }
    if (releases) break;
  }
  std::cout << "clearance_release," << initial_speed_m_per_s << ',' << entries << ',' << releases
            << ',' << last_retained_meters << ',' << released_meters << ',' << blocked << '\n';
}

} // namespace

int main() try {
  std::cout << std::setprecision(9);
  std::cout << "kind,initial_clearance_m,radial_m_s,tangent_m_s,spin_rad_s,entries,releases,"
               "contacts,fallbacks,blocked,inconclusive,segments_added,segments_removed,min_center_"
               "clearance_m,mean_step_us,entry_ut_sec,contact_ut_sec,entry_part_speed_m_s,max_"
               "corner_depth_m,near_ground_checks,missing_segments\n";
  for (double clearance : {10.0, 44.0, 46.0, 89.0, 91.0})
    for (double speed : {0.0, 54.0, 56.0, 84.0, 86.0})
      admission(clearance, -1, speed);
  for (double clearance : {10.0, 44.0, 89.0})
    for (double speed : {10.0, 54.0, 56.0, 84.0, 86.0})
      admission(clearance, -speed, 0);
  for (double speed : {10.0, 30.0, 54.0})
    for (double clearance : {60.0, 70.0, 80.0})
      admission(clearance, -speed, 0, 0, 240, true);
  for (double spin : {0.0, 70.0, 100.0, 110.0, 175.0, 180.0})
    admission(10, 0, 0, spin, 5);
  std::cout << "kind,velocity_increment_m_s,spin_increment_rad_s,releases,surface,release_speed_m_"
               "s,release_part_speed_m_s,blocked\n";
  for (double velocity : {84.0, 85.0, 86.0})
    release(velocity, 0);
  for (double spin : {170.0, 176.0, 180.0})
    release(0, spin);
  std::cout << "kind,initial_speed_m_s,entries,releases,last_retained_center_clearance_m,release_"
               "clearance_m,blocked\n";
  for (double speed : {35.0, 45.0, 54.0})
    clearance_release(speed);
  std::cout
      << "kind,initial_distance_m,shared_initially,last_shared_m,split_distance_m,steps,blocked\n";
  for (double distance : {500.0, 510.0, 514.0})
    group_release(distance);
  std::cout << "kind,count,spacing_m,worlds,links,declines,candidate_pairs,searched_pairs,blocked,"
               "step_us\n";
  for (double spacing : {400.0, 510.0, 514.0, 575.0, 580.0, 800.0})
    grouping(spacing, 2);
  for (int count : {4, 8, 16, 21})
    grouping(470, count);
  std::cout << "kind,count,ticks,settlements,parked,links,blocked,mean_step_us,max_step_us\n";
  for (int count : {2, 4, 8})
    grouped_landing(count);
  std::cout << "kind,segment,normal_m_s,tangent_m_s,state,contact,possible,contact_fallback,"
               "possible_fallback,motion_samples,bound_queries,forecast_us\n";
  for (std::int64_t segment : {3003, 2409})
    for (double speed : {100.0, 500.0, 2000.0, 10000.0}) {
      rapid(segment, speed, 0);
      rapid(segment, 4, speed);
    }
  TerrainProfile surface_sites{"Planet", RADIUS_METERS};
  std::int64_t mild = 0, steep = 0;
  for (std::int64_t i = 1; i < surface_sites.sample_count(); ++i) {
    const auto slope = [&](std::int64_t n) {
      return std::abs(surface_sites.sample(n + 1) - surface_sites.sample(n));
    };
    if (slope(i) < slope(mild)) mild = i;
    if (slope(i) > slope(steep)) steep = i;
  }
  std::cout << "kind,segment,normal_m_s,tangent_m_s,duration_sec,contacts,fallbacks,candidates,"
               "blocked,tick_us\n";
  for (const auto segment : {mild, steep})
    for (double speed : {100.0, 500.0, 1400.0, 5000.0}) {
      rapid_universe(segment, speed, 0);
      rapid_universe(segment, 4, speed);
    }
  std::cout << "kind,longitude_rad,gravity_m_s2,half_width_m,half_height_m,controlled,warp_during_"
               "support,first_support_step,supported_steps,settlements,steps,blocked,max_depth_m,"
               "max_outward_m_s,max_spin_rad_s,warp_rails,early_rails,pre_settlement_speed_m_s,pre_"
               "settlement_spin_rad_s,first_contact_ut_sec,first_support_ut_sec,block_reason,block_"
               "detail\n";
  for (double longitude : {0.0, 0.2})
    for (double gravity : {5.0, 8.0, 15.0})
      for (bool controlled : {false, true})
        for (bool early_warp : {false, true}) {
          support(longitude, gravity, 0.5, 0.5, controlled, early_warp);
          support(longitude, gravity, 1.0, 0.25, controlled, early_warp);
        }
  std::cout << "kind,install_margin_m,retain_margin_m,movement_m,missing_center_and_adjacent,added,"
               "removed,mean_prepare_us\n";
  for (double install : {4.0, 8.0, 16.0})
    for (double retain : {0.0, 64.0, 128.0})
      for (double movement : {2.0, 64.0})
        coverage(install, retain, movement);
  for (double window_sec : {0.25, 0.5, 1.0}) {
    const double footprint_meters = 8 + 55 * window_sec;
    coverage(footprint_meters, footprint_meters + 64, 55 * STEP_SEC);
  }
  std::cout << "kind,count,spacing_m,swept_proxy_pairs,possible_pairs,index_us\n";
  for (int count : {2, 4, 8, 16})
    for (double spacing : {0.8, 1.5, 10.0, 470.0})
      pair_index(count, spacing);
  std::cout << "kind,chunks_requested,segments,max_rebase_error_m,rebase_us\n";
  for (int chunks : {1, 4, 16, 64})
    chain_recenter(chunks);
  std::cout << "kind,segment_span,rejected,installed_segments,prepare_us\n";
  for (double span : {16000.0, 16380.0, 16382.0, 16384.0, 16400.0})
    footprint(span);
  std::cout << "kind,spacing_m,segments,max_abs_slope,steep_segment,max_raw_error_m,max_steep_raw_"
               "error_m\n";
  aliasing();
  std::cout << "kind,separation_m,frame_shift_m,distant_position_error_m,distant_velocity_error_m_"
               "s,blocked,step_us\n";
  for (double separation : {3900.0, 4000.0, 4100.0, 7800.0})
    recenter(separation);
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
