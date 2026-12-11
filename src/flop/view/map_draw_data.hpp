#pragma once

#include <vector>

#include "flop/utils/color.hpp"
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
  Vec2d anchor_pixels;
};

struct MapSoiDraw {
  Vec2d center_pixels;
  double radius_pixels;
  double visibility;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<Vec2d> craft_symbols;
  // one triangle strip per continuous visible arc, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
  std::vector<std::vector<Vec2d>> body_orbit_strips{};
  std::vector<MapSoiDraw> spheres_of_influence{};
  // Each clipped arc inherits the orbiting body's linear color.
  std::vector<Color> body_orbit_colors{};
};

} // namespace flop::view
