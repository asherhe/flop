#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <variant>
#include <vector>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapViewport;

struct MapSample {
  Focus id;
  std::string name;
  double ut_sec;
  orbit::OriginId origin_id;
  orbit::StateVectors state;
  std::optional<orbit::OriginId> primary;
  double radius_meters;
  double heading_rad{};
};

struct VisibleTrajectory {
  std::size_t path_index;
  orbit::OriginId attachment;
  // Range in MapDrawData::trajectory_strips for this placement.
  std::size_t first_strip;
  std::size_t strip_count;
  // A stroke can reach the viewport even if its centerline never enters it.
  std::vector<TrajectoryInterval> intervals;
};

struct ManeuverPathPlacement {
  orbit::OriginId origin_id;
  orbit::OriginId attachment;
  double epoch;
  TrajectoryInterval interval;
  std::optional<ManeuverTrajectorySource> maneuver_source{};
};

struct MapViewSnapshot {
  double ut_sec;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<MapSample> samples;
  MapDrawData draw;
  std::vector<VisibleTrajectory> visible_trajectories{};
  MapManeuverPresentation maneuver{};
  std::vector<ManeuverPathPlacement> maneuver_placements{};
  std::vector<std::pair<world::CraftId, Vec2d>> craft_pixels{};
};

struct MapEncounter {
  struct TargetOrbitPoint {
    orbit::OriginId primary;
    double epoch;
    Vec2d position_meters;
  };

  OrbitMarkerId id;
  Vec2d position_meters;
  Vec2d target_position_meters;
  double separation_meters;
  double ut_sec;
  TrajectoryInterval forecast_interval;
  std::optional<TargetOrbitPoint> target_orbit_point{};
  std::optional<double> craft_period{};
};

struct MapForecastCoverage {
  double orbit_through{-std::numeric_limits<double>::infinity()};
  double encounter_through{-std::numeric_limits<double>::infinity()};
  bool orbit_limited{};
  bool encounter_limited{};
};

class MapMarkerTracker {
public:
  // Return the serials retired by this update so selection can drop their pins.
  std::span<const std::uint64_t> update(
      std::span<MapOrbitMarkerDraw> markers,
      double ut,
      world::CraftId active,
      const std::optional<Focus> &target,
      MapForecastCoverage coverage
  );

private:
  struct Event {
    OrbitMarkerId id;
    double ut;
    TrajectoryInterval interval;
    bool recurring;
  };
  std::vector<Event> events_;
  std::vector<std::uint64_t> retired_;
  std::uint64_t next_id_{};
};

class MapEncounterForecast {
public:
  static constexpr std::size_t default_search_steps = 1024;
  void invalidate() { target_revision_.reset(); }
  [[nodiscard]] std::span<const MapEncounter> update(
      const world::Universe &universe,
      world::CraftId subject,
      const std::optional<Focus> &target,
      std::span<const TrajectoryPath> paths,
      double orbit_through,
      std::size_t search_steps = default_search_steps,
      std::span<const orbit::OrbitState> passage = {}
  );
  [[nodiscard]] double searched_through() const { return searched_through_; }

private:
  struct TargetForecast {
    std::uint64_t seed_revision;
    orbit::OrbitPatchSegments segments;
  };

  std::optional<Focus> target_;
  world::CraftId craft_{};
  std::optional<TargetForecast> target_forecast_;
  std::shared_ptr<const world::AtmosphericPrediction> target_prediction_;
  std::optional<std::uint64_t> target_revision_;
  double resume_ut_{};
  std::vector<MapEncounter> encounters_;
  double searched_through_{-std::numeric_limits<double>::infinity()};
};

class MapTrajectory {
public:
  // Resolve arrivals in the same update and retain the verified prefix on budget exhaustion.
  [[nodiscard]] std::span<const TrajectoryPath> update(
      const world::Universe &universe, world::CraftId subject, std::size_t search_steps = 4096
  );
  [[nodiscard]] std::span<const MapEncounter> encounters(
      const world::Universe &universe, const std::optional<Focus> &target
  );
  [[nodiscard]] const orbit::OrbitForecast &forecast() const { return forecast_; }
  [[nodiscard]] MapForecastCoverage coverage() const { return coverage_; }

private:
  struct Request {
    world::CraftId craft;
    std::uint64_t seed_revision;
    double begin_ut;
    double end_ut;
    double refresh_ut;
    bool reached_solar_limit{};
  };

  std::weak_ptr<const world::AtmosphericPrediction> sampled_prediction_;
  std::size_t search_steps_{};
  orbit::OrbitForecast forecast_{};
  std::optional<Request> request_;
  std::optional<std::uint64_t> sampled_revision_;
  std::vector<TrajectoryPath> paths_;
  MapForecastCoverage coverage_;
  MapEncounterForecast encounters_;
};

// Choose a horizon in the seed's own frame, including its escape when reachable.
[[nodiscard]] double trajectory_forecast_end(
    const orbit::OriginHierarchy &origins, const orbit::OrbitState &seed, double begin_ut
);

// Preserve subsequent arcs past a crossing at the current horizon.
[[nodiscard]] double extend_arrival_horizon(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitPatchSegments &coverage,
    double begin_ut,
    double end_ut
);

inline constexpr std::size_t map_forecast_horizon_passes = 8;

// End open trajectories at the primary's SOI or at the solar display limit.
[[nodiscard]] double open_orbit_end(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &seed,
    const orbit::StateVectors &live,
    double ut
);

[[nodiscard]] camera::State make_map_camera(
    const world::Universe &universe, world::CraftId craft_id
);
struct CraftRoute {
  world::CraftId craft;
  std::span<const TrajectoryPath> paths;
};

// Approach spans are ordered by event time. The map can group its next two events.
struct MapBuildInputs {
  const world::Universe &universe;
  world::CraftId subject;
  const camera::State &camera;
  Viewport viewport;
  std::span<const TrajectoryPath> trajectories = {};
  std::span<const BodyOrbitPath> body_orbits = {};
  std::span<const config::BodyVisualConfig> visuals = {};
  std::span<const MapEncounter> encounters = {};
  const MapViewport *layout = nullptr;
  std::span<const TrajectoryPath> maneuver_preview = {};
  std::span<const MapEncounter> preview_encounters = {};
  std::span<const TrajectoryPath> time_edit_paths = {};
  std::span<const CraftRoute> other_routes = {};
};
[[nodiscard]] MapViewSnapshot build_map_view(const MapBuildInputs &inputs);
} // namespace flop::view
