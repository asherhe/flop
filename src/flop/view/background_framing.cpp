#include "flop/view/background_framing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace flop::view {

double BackgroundFraming::tiles_across(double span_meters, const BackgroundTuning &tuning) {
  const double log_span = std::log10(std::max(span_meters, std::numeric_limits<double>::min()));
  const double log_min = std::log10(tuning.span_min_meters);
  const double log_max = std::log10(tuning.span_max_meters);
  // the two endpoints are reference points for a line through log-span space; the
  // zoom extrapolates past them rather than clamping at the range.
  const double fraction = log_max > log_min ? (log_span - log_min) / (log_max - log_min) : 0.0;
  const double zoom = std::lerp(tuning.zoom_at_span_min, tuning.zoom_at_span_max, fraction);
  // a non-positive extrapolated zoom would invert or blow up the tile count; hold
  // at a tiny positive zoom so far-out spans stay finite.
  return tuning.tiles_across_at_unit_zoom / std::max(zoom, 1e-6);
}

BackgroundFraming BackgroundFraming::make(
    double span_meters, double orientation_rad, Viewport viewport, const BackgroundTuning &tuning
) {
  const int smaller = std::min(viewport.width, viewport.height);
  const double tiles = tiles_across(span_meters, tuning);
  BackgroundFraming framing;
  framing.tiles_per_pixel = smaller > 0 ? tiles / smaller : 0.0;
  // the field counter-rotates against the camera so stars stay fixed in the world:
  // mapping a screen offset back to a world direction inverts the camera orientation.
  framing.cos_orientation = std::cos(orientation_rad);
  framing.sin_orientation = -std::sin(orientation_rad);
  framing.viewport = viewport;
  return framing;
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
