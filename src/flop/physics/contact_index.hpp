#pragma once

#include <algorithm>
#include <box2d/box2d.h>
#include <span>

namespace flop::physics {

[[nodiscard]] inline bool swept_bounds_overlap(b2AABB a, b2AABB b) {
  return a.upperBound.x >= b.lowerBound.x && b.upperBound.x >= a.lowerBound.x &&
         a.upperBound.y >= b.lowerBound.y && b.upperBound.y >= a.lowerBound.y;
}

// Sort on the wider axis; check the other axis only against the active run.
template <typename Shape, typename Visit>
void visit_swept_overlaps(std::span<Shape> shapes, Visit visit) {
  if (shapes.empty()) return;
  auto bounds = shapes.front().bounds;
  for (const auto &shape : shapes) {
    bounds.lowerBound = b2Min(bounds.lowerBound, shape.bounds.lowerBound);
    bounds.upperBound = b2Max(bounds.upperBound, shape.bounds.upperBound);
  }
  const auto span = b2Sub(bounds.upperBound, bounds.lowerBound);
  const auto axis = [use_y = span.y > span.x](b2Vec2 point) { return use_y ? point.y : point.x; };
  std::stable_sort(shapes.begin(), shapes.end(), [&](const auto &a, const auto &b) {
    return axis(a.bounds.lowerBound) < axis(b.bounds.lowerBound);
  });
  for (auto a = shapes.begin(); a != shapes.end(); ++a) {
    for (auto b = a + 1; b != shapes.end(); ++b) {
      if (axis(b->bounds.lowerBound) > axis(a->bounds.upperBound)) break;
      if (swept_bounds_overlap(a->bounds, b->bounds)) visit(*a, *b);
    }
  }
}

} // namespace flop::physics
