#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "flop/view/frame.hpp"
#include "flop/view/map_draw_data.hpp"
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

struct MapFrame {
  double ut_sec;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<MapSample> samples;
  MapDrawData draw;
  std::vector<VisibleTrajectory> visible_trajectories{};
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

class MapTrajectory {
public:
  // Request a bounded amount of forecast work per visible frame and retain sampled geometry.
  [[nodiscard]] std::span<const TrajectoryPath> update(
      world::Universe &universe, std::size_t search_steps = 1024
  );
  [[nodiscard]] std::span<const MapEncounter> encounters(
      const world::Universe &universe, const std::optional<Focus> &target
  );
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

  std::optional<Request> request_;
  std::optional<std::uint64_t> sampled_revision_;
  std::vector<TrajectoryPath> paths_;
  std::optional<Focus> encounter_target_;
  world::CraftId encounter_craft_{};
  std::optional<std::uint64_t> encounter_target_revision_;
  MapForecastCoverage coverage_;
  std::vector<MapEncounter> encounters_;
};

[[nodiscard]] CameraState make_map_camera(const world::Universe &universe, Viewport viewport);
[[nodiscard]] MapFrame build_map_frame(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    std::span<const TrajectoryPath> trajectories = {},
    std::span<const BodyOrbitPath> body_orbits = {},
    std::span<const config::BodyVisualConfig> visuals = {},
    std::span<const MapEncounter> encounters = {},
    const MapViewport *layout = nullptr
);

} // namespace flop::view
