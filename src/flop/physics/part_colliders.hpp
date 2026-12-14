#pragma once

#include <span>
#include <vector>

#include "flop/math/vec2.hpp"

namespace flop::physics {

// convex polygons expressed about an authored part origin
struct PartColliders {
  std::vector<std::vector<Vec2d>> polygons;
};

// Reject polygons that lose vertices when converted to the solver's convex hull.
void validate_collider_polygon(std::span<const Vec2d> vertices);

} // namespace flop::physics
