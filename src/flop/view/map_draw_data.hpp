#pragma once

#include <string>
#include <vector>

#include "flop/view/orthographic_projection.hpp"
#include "flop/view/planet_grid.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
  std::string name;
  Vec2d sun_direction;
  double surface_angle_rad;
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
  // one triangle strip per path segment, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
  std::vector<std::vector<Vec2d>> body_orbit_strips{};
  std::vector<MapSoiDraw> spheres_of_influence{};
  PlanetGridPreview planet_grid_preview{PlanetGridPreview::off};
  int planet_texel_pixels{PlanetGrid::fixed_texel_pixels};
};

} // namespace flop::view
