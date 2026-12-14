#pragma once

#include <vector>

#include "flop/math/vec2.hpp"

namespace flop::physics {

// convex polygons expressed about an authored part origin
struct PartColliders {
  std::vector<std::vector<Vec2d>> polygons;
};

} // namespace flop::physics
