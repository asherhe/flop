#pragma once

#include <optional>
#include <span>
#include <vector>

#include "flop/math/vec2.hpp"

namespace flop::physics {

// convex polygons expressed about an authored part origin
struct PartColliders {
  std::vector<std::vector<Vec2d>> polygons;
  std::optional<float> friction{};
  std::optional<float> restitution{};
};

// Reject polygons that lose vertices when converted to the solver's convex hull.
void validate_collider_polygon(std::span<const Vec2d> vertices);

// Inertia per unit mass about the authored part origin. Empty geometry contributes zero.
[[nodiscard]] double collider_specific_inertia_m2(const PartColliders &colliders);

} // namespace flop::physics
