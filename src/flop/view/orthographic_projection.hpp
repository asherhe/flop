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
  double orientation_rad{};
  Vec2d screen_offset_pixels{};

  // relative metres are in the y-up anchor axes; drawable pixels are y-down
  [[nodiscard]] Vec2d project(Vec2d position) const {
    if (orientation_rad != 0.0) position = position.rotate(-orientation_rad);
    return {
        viewport.width * 0.5 + position.x * pixels_per_meter + screen_offset_pixels.x,
        viewport.height * 0.5 - position.y * pixels_per_meter + screen_offset_pixels.y,
    };
  }

  [[nodiscard]] Vec2d unproject(Vec2d pixels) const {
    return to_anchor_axes({
        (pixels.x - viewport.width * 0.5 - screen_offset_pixels.x) / pixels_per_meter,
        (viewport.height * 0.5 + screen_offset_pixels.y - pixels.y) / pixels_per_meter,
    });
  }

  [[nodiscard]] Vec2d to_anchor_axes(Vec2d position) const {
    return orientation_rad == 0.0 ? position : position.rotate(orientation_rad);
  }
};

} // namespace flop::view
