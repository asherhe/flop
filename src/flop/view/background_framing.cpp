#include "flop/view/background_framing.hpp"

#include <algorithm>
#include <cmath>

namespace flop::view {

BackgroundFraming BackgroundFraming::make(double orientation_rad, Viewport viewport) {
  const int smaller = std::min(viewport.width, viewport.height);
  return {
      smaller > 0 ? 1.0 / smaller : 0.0,
      std::cos(orientation_rad),
      -std::sin(orientation_rad),
      viewport
  };
}

Vec2d BackgroundFraming::uv_at_pixel(Vec2d pixel) const {
  // offset from screen center; the center maps to the texture origin, so a moving
  // camera center never shifts the field.
  const Vec2d offset{
      pixel.x - viewport.width * 0.5,
      pixel.y - viewport.height * 0.5,
  };
  // rotate the screen offset by the inverse camera orientation so stars stay
  // fixed in the world as the camera angle changes across free, surface, and
  // craft views. cos_orientation and sin_orientation already encode the inverse.
  const Vec2d rotated{
      cos_orientation * offset.x - sin_orientation * offset.y,
      sin_orientation * offset.x + cos_orientation * offset.y,
  };
  return rotated * tiles_per_pixel;
}

} // namespace flop::view
