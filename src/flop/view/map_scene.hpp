#pragma once

#include <optional>
#include <string>
#include <vector>

#include "flop/view/frame.hpp"

namespace flop::view {

struct MapSample {
  Focus id;
  std::string name;
  double ut_sec;
  orbit::FrameId frame;
  orbit::StateVectors state;
  std::optional<orbit::FrameId> primary;
  double radius_meters;
};

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<Vec2d> craft_symbols;
};

struct MapFrame {
  double ut_sec;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<MapSample> samples;
  MapDrawData draw;
};

[[nodiscard]] CameraState make_map_camera(const world::Universe &universe, Viewport viewport);
[[nodiscard]] MapFrame build_map_frame(
    const world::Universe &universe, const CameraState &camera, Viewport viewport
);

} // namespace flop::view
