#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <variant>
#include <vector>

#include "flop/view/frame.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapViewport;

struct MapSample {
  Focus id;
  std::string name;
  double ut_sec;
  orbit::FrameId frame;
  orbit::StateVectors state;
  std::optional<orbit::FrameId> primary;
  double radius_meters;
  double heading_rad{};
};

struct VisibleTrajectory {
  std::size_t path_index;
  orbit::FrameId attachment;
  // Range in MapDrawData::trajectory_strips for this placement.
  std::size_t first_strip;
  std::size_t strip_count;
  // A stroke can reach the viewport even if its centerline never enters it.
  std::vector<TrajectoryInterval> intervals;
};

struct ManeuverPathPlacement {
  orbit::FrameId frame;
  orbit::FrameId attachment;
  double epoch;
  TrajectoryInterval interval;
  std::optional<ManeuverTrajectorySource> maneuver_source{};
};

struct MapFrame {
  double ut_sec;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<MapSample> samples;
  MapDrawData draw;
  std::vector<VisibleTrajectory> visible_trajectories{};
  MapManeuverPresentation maneuver{};
  std::vector<ManeuverPathPlacement> maneuver_placements{};
};

struct MapEncounter {
  OrbitMarkerId id;
  Vec2d position_meters;
  Vec2d target_position_meters;
  double separation_meters;
  double ut_sec;
  TrajectoryInterval forecast_interval;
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
  void invalidate() { target_revision_.reset(); }
  [[nodiscard]] std::span<const MapEncounter> update(
      world::Universe &universe,
      const std::optional<Focus> &target,
      std::span<const TrajectoryPath> paths,
      double orbit_through,
      std::size_t search_steps = 8192
  );
  [[nodiscard]] double searched_through() const { return searched_through_; }

private:
  struct PendingSearch {
    std::size_t path_index;
    std::variant<orbit::FrameId, orbit::OrbitState> target;
    double begin_ut;
    double end_ut;
    std::optional<double> approaching_ut{};
  };

  std::optional<Focus> target_;
  world::CraftId craft_{};
  std::optional<std::uint64_t> target_revision_;
  std::vector<MapEncounter> encounters_;
  std::vector<PendingSearch> pending_;
  double searched_through_{-std::numeric_limits<double>::infinity()};
};

class MapTrajectory {
public:
  // Resolve arrivals in the same update and retain the verified prefix on budget exhaustion.
  [[nodiscard]] std::span<const TrajectoryPath> update(
      world::Universe &universe, std::size_t search_steps = 4096
  ) {
    return update(universe, {}, search_steps);
  }
  [[nodiscard]] std::span<const TrajectoryPath> update(
      world::Universe &universe, const std::optional<Focus> &target, std::size_t search_steps = 4096
  );
  [[nodiscard]] std::span<const MapEncounter> encounters(
      world::Universe &universe, const std::optional<Focus> &target
  );
  [[nodiscard]] MapForecastCoverage coverage() const { return coverage_; }

private:
  struct Request {
    world::CraftId craft;
    std::uint64_t seed_revision;
    std::optional<Focus> target;
    double begin_ut;
    double end_ut;
    double refresh_ut;
    bool reached_solar_limit{};
  };

  std::optional<Request> request_;
  std::optional<std::uint64_t> sampled_revision_;
  std::vector<TrajectoryPath> paths_;
  MapForecastCoverage coverage_;
  MapEncounterForecast encounters_;
};

// Choose a horizon in the seed's own frame, including its escape when reachable.
[[nodiscard]] double trajectory_forecast_end(
    const orbit::RefFrameManager &frames,
    const orbit::OrbitState &seed,
    double begin_ut,
    const orbit::OrbitState *target = nullptr
);

// Preserve subsequent arcs past a crossing at the current horizon.
[[nodiscard]] double extend_arrival_horizon(
    const orbit::RefFrameManager &frames,
    const orbit::OrbitPatchSegments &coverage,
    double begin_ut,
    double end_ut,
    const orbit::OrbitState *target = nullptr
);

inline constexpr std::size_t map_forecast_horizon_passes = 8;

// End open trajectories at the primary's SOI or at the solar display limit.
[[nodiscard]] double open_orbit_end(
    const orbit::RefFrameManager &frames,
    const orbit::OrbitState &seed,
    const orbit::StateVectors &live,
    double ut
);

// Return the later approach to hide when both visible connectors are too close to distinguish.
[[nodiscard]] std::optional<unsigned> redundant_approach(
    std::span<const MapApproachConnector> connectors, const MapViewport &viewport
);

[[nodiscard]] CameraState make_map_camera(const world::Universe &universe, Viewport viewport);
// Approach spans are ordered by event time. The map displays the next two across both spans.
[[nodiscard]] MapFrame build_map_frame(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    std::span<const TrajectoryPath> trajectories = {},
    std::span<const BodyOrbitPath> body_orbits = {},
    std::span<const config::BodyVisualConfig> visuals = {},
    std::span<const MapEncounter> encounters = {},
    const MapViewport *layout = nullptr,
    std::span<const TrajectoryPath> maneuver_preview = {},
    std::span<const MapEncounter> preview_encounters = {},
    std::span<const TrajectoryPath> time_edit_paths = {}
);

} // namespace flop::view
