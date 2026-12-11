#pragma once

#include <charconv>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>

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

// Authored hex colors use normalized sRGB and linear alpha.
inline std::optional<Color> parse_hex_color(std::string_view value) {
  if ((value.size() != 7 && value.size() != 9) || value.front() != '#') return std::nullopt;
  float channels[4]{0.0f, 0.0f, 0.0f, 1.0f};
  for (std::size_t i = 0; i < (value.size() - 1) / 2; ++i) {
    unsigned channel = 0;
    const char *begin = value.data() + 1 + 2 * i;
    const auto parsed = std::from_chars(begin, begin + 2, channel, 16);
    if (parsed.ec != std::errc{} || parsed.ptr != begin + 2) return std::nullopt;
    channels[i] = static_cast<float>(channel) / 255.0f;
  }
  return Color{channels[0], channels[1], channels[2], channels[3]};
}

enum class ColorSpace : std::uint8_t { linear, srgb };

} // namespace flop
