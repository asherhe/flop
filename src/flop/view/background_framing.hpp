#pragma once

#include "flop/math/vec2.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

// screen-space transform for the background pass. A drawable pixel maps to a
// background texture coordinate by rotating its offset from screen center into
// world orientation and scaling by tiles_per_pixel. The transform carries no
// camera translation, so the field does not slide as the camera center moves.
struct BackgroundFraming {
  // background texture repeats per drawable pixel along each screen axis
  double tiles_per_pixel{};
  // cosine and sine of the inverse camera orientation, keeping stars world-fixed
  double cos_orientation{1.0};
  double sin_orientation{};
  // drawable extent used to locate screen center
  Viewport viewport{};

  [[nodiscard]] static BackgroundFraming make(double orientation_rad, Viewport viewport);

  // background texture coordinate at a drawable pixel, in tile units before wrap
  [[nodiscard]] Vec2d uv_at_pixel(Vec2d pixel) const;
};

} // namespace flop::view
