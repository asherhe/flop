#pragma once

#include <vector>

#include "flop/view/orthographic_projection.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
};

struct MapOrbitMarkerDraw {
  OrbitMarkerKind kind;
  Vec2d center_pixels;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<Vec2d> craft_symbols;
  // one triangle strip per path segment, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
};

} // namespace flop::view
