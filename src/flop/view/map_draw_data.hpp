#pragma once

#include <string>
#include <vector>

#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
};

struct MapCraftSymbolDraw {
  Vec2d center_pixels;
  double heading_rad;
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

struct MapLabelDraw {
  Focus id;
  std::string name;
  Vec2d anchor_pixels;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<MapCraftSymbolDraw> craft_symbols;
  // one triangle strip per path segment, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
  std::vector<std::vector<Vec2d>> body_orbit_strips{};
  std::vector<MapSoiDraw> spheres_of_influence{};
  std::vector<MapLabelDraw> labels{};
};

} // namespace flop::view
