#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/math/vec2.hpp"
#include "flop/view/background_framing.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::view::BackgroundFraming;
using flop::view::BackgroundTuning;
using flop::view::Viewport;

constexpr BackgroundTuning tuning{};

} // namespace

TEST_CASE("Background tile count follows the zoom endpoints at the span limits") {
  // at the smallest span the zoom is largest, so fewer tiles span the screen
  const double at_min = BackgroundFraming::tiles_across(tuning.span_min_meters, tuning);
  CHECK(at_min == Approx(tuning.tiles_across_at_unit_zoom / tuning.zoom_at_span_min));
  // at the largest span the zoom is one and the tile count is the unit-zoom base
  const double at_max = BackgroundFraming::tiles_across(tuning.span_max_meters, tuning);
  CHECK(at_max == Approx(tuning.tiles_across_at_unit_zoom / tuning.zoom_at_span_max));
  // the field spreads with zoom: smaller span means fewer, larger tiles
  CHECK(at_min < at_max);
  // the two reference scales hold a 2:1 ratio, so the smallest-span field reads at
  // twice the apparent scale of the largest-span field
  CHECK(at_max / at_min == Approx(tuning.zoom_at_span_min / tuning.zoom_at_span_max));
  CHECK(tuning.zoom_at_span_min / tuning.zoom_at_span_max == Approx(2.0));
}

TEST_CASE("Background tile count interpolates by the logarithm of the span") {
  // the midpoint of the log span range sits halfway between the zoom endpoints
  const double log_mid =
      0.5 * (std::log10(tuning.span_min_meters) + std::log10(tuning.span_max_meters));
  const double span_mid = std::pow(10.0, log_mid);
  const double zoom_mid = 0.5 * (tuning.zoom_at_span_min + tuning.zoom_at_span_max);
  CHECK(
      BackgroundFraming::tiles_across(span_mid, tuning) ==
      Approx(tuning.tiles_across_at_unit_zoom / zoom_mid)
  );
}

TEST_CASE("Background tile count extrapolates past the reference spans") {
  // the zoom endpoints are reference points on a line, not limits, so spans beyond
  // the range keep following the same slope rather than holding at an endpoint.
  const double at_min = BackgroundFraming::tiles_across(tuning.span_min_meters, tuning);
  const double at_max = BackgroundFraming::tiles_across(tuning.span_max_meters, tuning);
  // one decade below the low reference continues past the small-span tile count
  const double below = BackgroundFraming::tiles_across(tuning.span_min_meters / 10.0, tuning);
  CHECK(below < at_min);
  // one decade above the high reference continues past the large-span tile count
  const double above = BackgroundFraming::tiles_across(tuning.span_max_meters * 10.0, tuning);
  CHECK(above > at_max);

  // the extrapolated zoom is linear in log span: equal log steps give equal zoom steps
  const auto zoom_at = [&](double span) {
    return tuning.tiles_across_at_unit_zoom / BackgroundFraming::tiles_across(span, tuning);
  };
  const double step_lo = zoom_at(tuning.span_min_meters) - zoom_at(tuning.span_min_meters / 10.0);
  const double step_hi = zoom_at(tuning.span_max_meters * 10.0) - zoom_at(tuning.span_max_meters);
  const double decade = std::log10(tuning.span_max_meters) - std::log10(tuning.span_min_meters);
  const double slope_per_decade = (tuning.zoom_at_span_max - tuning.zoom_at_span_min) / decade;
  CHECK(step_lo == Approx(slope_per_decade));
  CHECK(step_hi == Approx(slope_per_decade));
}

TEST_CASE("Background screen center maps to the texture origin") {
  const Viewport viewport{1280, 720};
  const auto framing = BackgroundFraming::make(100.0, 0.7, viewport, tuning);
  const Vec2d center{viewport.width * 0.5, viewport.height * 0.5};
  CHECK(framing.uv_at_pixel(center).approx({0.0, 0.0}));
}

TEST_CASE("Background rotates the UV by the camera orientation") {
  const Viewport viewport{800, 800};
  const double span = 100.0;
  const auto upright = BackgroundFraming::make(span, 0.0, viewport, tuning);
  // a right-of-center pixel with no camera rotation maps to a pure +x texture offset
  const Vec2d right{viewport.width * 0.5 + 100.0, viewport.height * 0.5};
  const Vec2d upright_uv = upright.uv_at_pixel(right);
  CHECK(upright_uv.y == Approx(0.0).margin(1e-12));
  CHECK(upright_uv.x > 0.0);

  // the field counter-rotates against the camera: a quarter-turn camera rotates the
  // same pixel's UV a quarter turn the other way, so the stars stay world-fixed.
  const double quarter = std::numbers::pi / 2.0;
  const auto turned = BackgroundFraming::make(span, quarter, viewport, tuning);
  const Vec2d turned_uv = turned.uv_at_pixel(right);
  CHECK(turned_uv.approx(upright_uv.rotate(-quarter), 1e-9, 1e-12));
  CHECK(turned_uv.x == Approx(0.0).margin(1e-9));
  CHECK(turned_uv.y < 0.0);
}

TEST_CASE("Background UV offset does not translate with the camera center") {
  // the framing takes no camera center, so the same drawable pixel resolves to the
  // same texture coordinate whatever the camera is looking at. the field stays put
  // under pan while geometry moves over it.
  const Viewport viewport{1024, 768};
  const auto framing = BackgroundFraming::make(5000.0, 0.3, viewport, tuning);
  const Vec2d sample{300.0, 500.0};
  const Vec2d first = framing.uv_at_pixel(sample);
  // an identical framing built for a different world position is byte-identical, so a
  // moving camera center yields the same UV at every pixel.
  const auto same = BackgroundFraming::make(5000.0, 0.3, viewport, tuning);
  CHECK(framing.uv_at_pixel(sample) == same.uv_at_pixel(sample));
  // the offset between two pixels depends only on their screen separation, not position
  const Vec2d shifted{sample.x + 64.0, sample.y};
  const Vec2d delta = framing.uv_at_pixel(shifted) - first;
  const Vec2d delta_elsewhere = framing.uv_at_pixel({sample.x + 64.0 + 200.0, sample.y + 150.0}) -
                                framing.uv_at_pixel({sample.x + 200.0, sample.y + 150.0});
  CHECK(delta.approx(delta_elsewhere));
}
