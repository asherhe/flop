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
using flop::view::Viewport;

} // namespace

TEST_CASE("Background screen center maps to the texture origin") {
  const Viewport viewport{1280, 720};
  const auto framing = BackgroundFraming::make(0.7, viewport);
  const Vec2d center{viewport.width * 0.5, viewport.height * 0.5};
  CHECK(framing.uv_at_pixel(center).approx({0.0, 0.0}));
}

TEST_CASE("Background rotates the UV by the camera orientation") {
  const Viewport viewport{800, 800};
  const auto upright = BackgroundFraming::make(0.0, viewport);
  // a right-of-center pixel with no camera rotation maps to a pure +x texture offset
  const Vec2d right{viewport.width * 0.5 + 100.0, viewport.height * 0.5};
  const Vec2d upright_uv = upright.uv_at_pixel(right);
  CHECK(upright_uv.y == Approx(0.0).margin(1e-12));
  CHECK(upright_uv.x > 0.0);

  // the field counter-rotates against the camera: a quarter-turn camera rotates the
  // same pixel's UV a quarter turn the other way, so the stars stay world-fixed.
  const double quarter = std::numbers::pi / 2.0;
  const auto turned = BackgroundFraming::make(quarter, viewport);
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
  const auto framing = BackgroundFraming::make(0.3, viewport);
  const Vec2d sample{300.0, 500.0};
  const Vec2d first = framing.uv_at_pixel(sample);
  // an identical framing built for a different world position is byte-identical, so a
  // moving camera center yields the same UV at every pixel.
  const auto same = BackgroundFraming::make(0.3, viewport);
  CHECK(framing.uv_at_pixel(sample) == same.uv_at_pixel(sample));
  // the offset between two pixels depends only on their screen separation, not position
  const Vec2d shifted{sample.x + 64.0, sample.y};
  const Vec2d delta = framing.uv_at_pixel(shifted) - first;
  const Vec2d delta_elsewhere = framing.uv_at_pixel({sample.x + 64.0 + 200.0, sample.y + 150.0}) -
                                framing.uv_at_pixel({sample.x + 200.0, sample.y + 150.0});
  CHECK(delta.approx(delta_elsewhere));
}

TEST_CASE("Flight background has fixed scale and follows camera rotation") {
  const Viewport viewport{1280, 720};
  const auto upright = BackgroundFraming::make(0.0, viewport);
  const auto rotated = BackgroundFraming::make(std::numbers::pi / 2, viewport);
  const Vec2d center{640, 360};
  const Vec2d offset{100, 0};
  CHECK(upright.tiles_per_pixel == Approx(1.0 / 720));
  CHECK(rotated.tiles_per_pixel == Approx(upright.tiles_per_pixel));
  CHECK(rotated.uv_at_pixel(center + offset)
            .approx(upright.uv_at_pixel(center + offset).rotate(-std::numbers::pi / 2)));
}
