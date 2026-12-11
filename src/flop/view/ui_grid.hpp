#pragma once

#include <optional>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct UiGrid {
  Viewport extent;
  int scale;
  Vec2d origin{};

  [[nodiscard]] static std::optional<UiGrid> make(Viewport drawable, int scale = 2) {
    return make(drawable, {}, scale);
  }

  [[nodiscard]] static std::optional<UiGrid> make(Viewport drawable, Vec2d origin, int scale = 2) {
    if (scale <= 0 || drawable.width < scale || drawable.height < scale) return std::nullopt;
    return UiGrid{{drawable.width / scale, drawable.height / scale}, scale, origin};
  }

  // Coordinates measure from texel edges at the destination's pixel origin.
  [[nodiscard]] Viewport drawable_extent() const {
    return {extent.width * scale, extent.height * scale};
  }

  [[nodiscard]] Vec2d to_ui(Vec2d pixels) const { return (pixels - origin) / scale; }
  [[nodiscard]] Vec2d to_drawable(Vec2d texels) const { return origin + texels * scale; }

  [[nodiscard]] std::optional<Vec2d> pick(Vec2d pixels) const {
    const auto size = drawable_extent();
    const auto local = pixels - origin;
    if (local.x >= 0 && local.y >= 0 && local.x < size.width && local.y < size.height)
      return local / scale;
    return std::nullopt;
  }
};

} // namespace flop::view
