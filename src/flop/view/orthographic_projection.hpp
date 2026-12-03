#pragma once

#include "flop/math/vec2.hpp"

namespace flop::view {

struct Viewport {
  int width;
  int height;
};

struct OrthographicProjection {
  Viewport viewport;
  double pixels_per_meter;

  // camera-relative metres are y-up; viewport-local drawable pixels are y-down
  [[nodiscard]] Vec2d project(Vec2d position) const {
    return {
        viewport.width * 0.5 + position.x * pixels_per_meter,
        viewport.height * 0.5 - position.y * pixels_per_meter,
    };
  }

  [[nodiscard]] Vec2d unproject(Vec2d pixels) const {
    return {
        (pixels.x - viewport.width * 0.5) / pixels_per_meter,
        (viewport.height * 0.5 - pixels.y) / pixels_per_meter,
    };
  }
};

} // namespace flop::view
