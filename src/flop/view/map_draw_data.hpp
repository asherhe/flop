#pragma once

#include <vector>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<Vec2d> craft_symbols;
  // one triangle strip per path segment, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
};

} // namespace flop::view
