#pragma once

#include <optional>
#include <vector>

#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct PixelRect {
  int x{}, y{}, width{}, height{};
};

struct MapViewport {
  Viewport drawable{};
  Viewport target{};
  PixelRect destination;
  PixelRect source;

  [[nodiscard]] static MapViewport full(Viewport drawable, Viewport target);
  [[nodiscard]] std::optional<Vec2d> to_target(Vec2d pixels, Viewport logical) const;
  [[nodiscard]] std::optional<Vec2d> delta_to_target(Vec2d delta, Viewport logical) const;
  [[nodiscard]] std::optional<Vec2d> to_drawable(Vec2d pixels) const;
};

struct PresentedMapLabel {
  Focus id;
  // Clipped drawable-pixel rectangles. Empty rectangles have zero width and height.
  PixelRect symbol;
  PixelRect name;
};

struct PresentedMap {
  MapViewport viewport;
  Viewport logical;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<PresentedMapLabel> labels{};

  [[nodiscard]] std::optional<Focus> label_at(Vec2d logical_pixels) const;

  // return anchor-relative metres for a logical pixel in the displayed map
  [[nodiscard]] std::optional<Vec2d> pick(Vec2d logical_pixels) const;
};

} // namespace flop::view
