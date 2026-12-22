#pragma once

#include "flop/math/vec2.hpp"

namespace flop::view {

struct Viewport {
  int width;
  int height;
};

[[nodiscard]] inline Vec2d drawable_pixels(Vec2d pixels, Viewport logical, Viewport drawable) {
  const double sx = logical.width > 0 ? static_cast<double>(drawable.width) / logical.width : 1.0;
  const double sy =
      logical.height > 0 ? static_cast<double>(drawable.height) / logical.height : 1.0;
  return {pixels.x * sx, pixels.y * sy};
}

struct OrthographicProjection {
  Viewport viewport;
  double pixels_per_meter;
  double orientation_rad{};
  Vec2d screen_offset_pixels{};

  // relative metres are in the y-up anchor axes; drawable pixels are y-down
  [[nodiscard]] Vec2d project(Vec2d position) const {
    const auto pixels = project_direction(position) * pixels_per_meter;
    return {
        viewport.width * 0.5 + pixels.x + screen_offset_pixels.x,
        viewport.height * 0.5 + pixels.y + screen_offset_pixels.y,
    };
  }

  [[nodiscard]] Vec2d unproject(Vec2d pixels) const {
    const Vec2d center{
        viewport.width * 0.5 + screen_offset_pixels.x,
        viewport.height * 0.5 + screen_offset_pixels.y,
    };
    return unproject_direction(pixels - center) / pixels_per_meter;
  }

  [[nodiscard]] Vec2d project_direction(Vec2d position) const {
    if (orientation_rad != 0.0) position = position.rotate(-orientation_rad);
    return {position.x, -position.y};
  }

  [[nodiscard]] Vec2d unproject_direction(Vec2d pixels) const {
    const Vec2d position{pixels.x, -pixels.y};
    return orientation_rad == 0.0 ? position : position.rotate(orientation_rad);
  }
};

} // namespace flop::view
