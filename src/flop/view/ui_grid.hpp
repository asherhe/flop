#pragma once

#include <optional>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct UiGrid {
  Viewport extent;
  int scale;

  [[nodiscard]] static std::optional<UiGrid> make(Viewport drawable, int scale = 2) {
    if (scale <= 0 || drawable.width < scale || drawable.height < scale) return std::nullopt;
    return UiGrid{{drawable.width / scale, drawable.height / scale}, scale};
  }

  // The destination starts at the drawable's top left. Coordinates measure from texel edges.
  [[nodiscard]] Viewport drawable_extent() const {
    return {extent.width * scale, extent.height * scale};
  }

  [[nodiscard]] Vec2d to_ui(Vec2d pixels) const { return pixels / scale; }
  [[nodiscard]] Vec2d to_drawable(Vec2d texels) const { return texels * scale; }

  [[nodiscard]] std::optional<Vec2d> pick(Vec2d pixels) const {
    const auto size = drawable_extent();
    if (pixels.x >= 0 && pixels.y >= 0 && pixels.x < size.width && pixels.y < size.height)
      return to_ui(pixels);
    return std::nullopt;
  }
};

} // namespace flop::view
