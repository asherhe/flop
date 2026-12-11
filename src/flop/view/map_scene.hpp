#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "flop/view/frame.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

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

class MapTrajectory {
public:
  // Request a bounded amount of forecast work per visible frame and retain sampled geometry.
  [[nodiscard]] std::span<const TrajectoryPath> update(
      world::Universe &universe, std::size_t search_steps = 1024
  );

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
};

[[nodiscard]] CameraState make_map_camera(const world::Universe &universe, Viewport viewport);
[[nodiscard]] MapFrame build_map_frame(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    std::span<const TrajectoryPath> trajectories = {},
    std::span<const BodyOrbitPath> body_orbits = {},
    std::span<const config::BodyVisualConfig> visuals = {}
);

} // namespace flop::view
