#pragma once

#include <cmath>
#include <cstdint>

namespace flop {

// RGB uses the caller's color space. Alpha is linear opacity.
struct Color {
  float r{}, g{}, b{}, a{1.0f};

  friend constexpr Color operator+(Color left, Color right) {
    return {left.r + right.r, left.g + right.g, left.b + right.b, left.a + right.a};
  }

  friend constexpr Color operator*(Color color, double factor) {
    Color scaled = color.scale_rgb(factor);
    scaled.a = static_cast<float>(color.a * factor);
    return scaled;
  }

  [[nodiscard]] constexpr Color scale_rgb(double factor) const {
    return {
        static_cast<float>(r * factor),
        static_cast<float>(g * factor),
        static_cast<float>(b * factor),
        a
    };
  }

  [[nodiscard]] Color srgb_to_linear() const {
    const auto convert = [](float value) {
      return value <= 0.04045f ? value / 12.92f : std::pow((value + 0.055f) / 1.055f, 2.4f);
    };
    return {convert(r), convert(g), convert(b), a};
  }
};

enum class ColorSpace : std::uint8_t { linear, srgb };

} // namespace flop
