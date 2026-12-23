#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct PlanetGrid {
  static constexpr double pixels_per_texel = 4.0;

  Vec2d origin_pixels;
  Vec2d normalized_origin;
  double normalized_step;
  Viewport extent;

  // conservatively test the atmosphere sphere against the perspective view frustum
  [[nodiscard]] static std::optional<PlanetGrid> visible_perspective(
      Vec2d center, double radius, double shell_radius, Viewport viewport, double focal_length
  ) {
    if (!is_finite(center) || !std::isfinite(radius) || radius < pixels_per_texel ||
        !std::isfinite(shell_radius) || shell_radius < 1.0 || !std::isfinite(focal_length) ||
        focal_length <= 0.0 || viewport.width <= 0 || viewport.height <= 0)
      return std::nullopt;

    const Vec2d eye{
        (viewport.width * 0.5 - center.x) / radius,
        (viewport.height * 0.5 - center.y) / radius,
    };
    const double depth = focal_length / radius;
    const double horizontal = viewport.width * 0.5 / focal_length;
    const double vertical = viewport.height * 0.5 / focal_length;
    if (std::abs(eye.x) > horizontal * depth + shell_radius * std::hypot(1.0, horizontal) ||
        std::abs(eye.y) > vertical * depth + shell_radius * std::hypot(1.0, vertical))
      return std::nullopt;

    // the ray shader rejects misses; cover the viewport so it can evaluate every ray
    const double reach = std::max(
        {std::abs(center.x),
         std::abs(center.x - viewport.width),
         std::abs(center.y),
         std::abs(center.y - viewport.height)}
    );
    return visible(center, radius, viewport, std::max(0.0, reach - radius + pixels_per_texel));
  }

  [[nodiscard]] static std::optional<PlanetGrid> visible(
      Vec2d center, double radius, Viewport viewport, double padding = 0.0
  ) {
    if (!is_finite(center) || !std::isfinite(radius) || radius < pixels_per_texel ||
        viewport.width <= 0 || viewport.height <= 0)
      return std::nullopt;

    const double extent_radius = radius + padding;
    const double left = std::max(-extent_radius, -center.x);
    const double right = std::min(extent_radius, viewport.width - center.x);
    const double top = std::max(-extent_radius, -center.y);
    const double bottom = std::min(extent_radius, viewport.height - center.y);
    if (left >= right || top >= bottom) return std::nullopt;

    // Keep the grid anchored to the projected center as the visible crop moves.
    const Vec2d start{std::floor(left / pixels_per_texel), std::floor(top / pixels_per_texel)};
    const Vec2d end{std::ceil(right / pixels_per_texel), std::ceil(bottom / pixels_per_texel)};
    const auto offset = start * pixels_per_texel;
    return PlanetGrid{
        center + offset,
        offset / radius,
        pixels_per_texel / radius,
        {static_cast<int>(end.x - start.x), static_cast<int>(end.y - start.y)}
    };
  }
};

} // namespace flop::view
