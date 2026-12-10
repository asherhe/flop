#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

enum class PlanetGridPreview { off, fixed_screen, body_anchored };

[[nodiscard]] constexpr int next_planet_preview_texel_pixels(int texel_pixels) {
  return texel_pixels < 32 ? 2 * texel_pixels : 1;
}

struct PlanetGrid {
  static constexpr int fixed_texel_pixels = 2;

  Vec2d origin_pixels;
  Vec2d normalized_origin;
  double normalized_step;
  Viewport extent;
  double texel_pixels;
  double checker_phase;

  [[nodiscard]] static std::optional<PlanetGrid> visible(
      Vec2d center,
      double radius,
      Viewport viewport,
      PlanetGridPreview preview = PlanetGridPreview::off,
      int preview_texel_pixels = fixed_texel_pixels
  ) {
    double pitch = preview == PlanetGridPreview::off ? fixed_texel_pixels : preview_texel_pixels;
    if (!is_finite(center) || !std::isfinite(radius) || pitch <= 0 || radius < pitch ||
        viewport.width <= 0 || viewport.height <= 0)
      return std::nullopt;

    if (preview == PlanetGridPreview::body_anchored) {
      // Hold the number of texels across the disc until the next power of two.
      const double radius_texels = std::scalbn(1.0, std::ilogb(radius / pitch));
      pitch = radius / radius_texels;
    }
    const double left = std::max(-radius, -center.x);
    const double right = std::min(radius, viewport.width - center.x);
    const double top = std::max(-radius, -center.y);
    const double bottom = std::min(radius, viewport.height - center.y);
    if (left >= right || top >= bottom) return std::nullopt;

    // Keep the grid anchored to the projected center as the visible crop moves.
    const Vec2d start{std::floor(left / pitch), std::floor(top / pitch)};
    const Vec2d end{std::ceil(right / pitch), std::ceil(bottom / pitch)};
    const auto offset = start * pitch;
    return PlanetGrid{
        center + offset,
        offset / radius,
        pitch / radius,
        {static_cast<int>(end.x - start.x), static_cast<int>(end.y - start.y)},
        pitch,
        std::abs(std::fmod(start.x + start.y, 2.0))
    };
  }
};

} // namespace flop::view
