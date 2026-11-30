#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/utils/color.hpp"

TEST_CASE("particle rgb arithmetic preserves component values") {
  using flop::Color;
  const auto result = Color{0.2, 0.4, 0.6} * 0.25 + Color{0.8, 0.4, 0.0} * 0.75;
  CHECK(result.r == Catch::Approx(0.65));
  CHECK(result.g == Catch::Approx(0.4));
  CHECK(result.b == Catch::Approx(0.15));
  CHECK(result.a == 1.0f);

  const Color translucent{0.25f, 0.5f, 0.75f, 0.25f};
  const auto brightened = translucent.scale_rgb(2.0);
  CHECK(brightened.r == 0.5f);
  CHECK(brightened.g == 1.0f);
  CHECK(brightened.b == 1.5f);
  CHECK(brightened.a == translucent.a);
}
