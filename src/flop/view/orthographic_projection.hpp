#pragma once

#include "flop/math/vec2.hpp"

namespace flop::view {

struct OrthographicProjection {
  int viewport_width;
  int viewport_height;
  double pixels_per_meter;

  // camera-relative metres are y-up; viewport-local drawable pixels are y-down
  [[nodiscard]] Vec2d project(Vec2d position) const {
    return {
        viewport_width * 0.5 + position.x * pixels_per_meter,
        viewport_height * 0.5 - position.y * pixels_per_meter,
    };
  }

  [[nodiscard]] Vec2d unproject(Vec2d pixels) const {
    return {
        (pixels.x - viewport_width * 0.5) / pixels_per_meter,
        (viewport_height * 0.5 - pixels.y) / pixels_per_meter,
    };
  }
};

} // namespace flop::view
