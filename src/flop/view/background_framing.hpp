#pragma once

#include "flop/math/vec2.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

// provisional tuning for the star background. These endpoints follow the Unity
// BackgroundFraming component: the background zoom runs from larger-when-zoomed-in
// down to smaller-when-zoomed-out, interpolated by the base-ten logarithm of the
// camera span. The values match the Unity scene and will be re-tuned by eye.
struct BackgroundTuning {
  // reference spans in meters for the zoom line through log-span space. The zoom
  // extrapolates past them, so these are not limits.
  double span_min_meters{8.0};
  double span_max_meters{1e12};
  // background zoom at the two reference spans. A larger zoom spreads each star
  // tile over more of the screen, so stars look bigger when zoomed in. The two
  // endpoints hold a 2:1 ratio, so the smallest-span field reads twice the scale
  // of the largest-span field.
  double zoom_at_span_min{2.0};
  double zoom_at_span_max{1.0};
  // tile repeats across the smaller drawable dimension at zoom one. Lower means a
  // larger baseline star scale (each tile covers more screen). Provisional; tuned
  // up from the Unity two-across tiling so stars read at a comfortable size.
  double tiles_across_at_unit_zoom{1.0};
};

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

  // tile repeats across the smaller drawable dimension for a span. Exposed for
  // tests and for packing shader uniforms.
  [[nodiscard]] static double tiles_across(double span_meters, const BackgroundTuning &tuning);

  [[nodiscard]] static BackgroundFraming make(
      double span_meters, double orientation_rad, Viewport viewport, const BackgroundTuning &tuning
  );

  // background texture coordinate at a drawable pixel, in tile units before wrap
  [[nodiscard]] Vec2d uv_at_pixel(Vec2d pixel) const;
};

} // namespace flop::view
