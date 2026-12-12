#pragma once

#include <optional>
#include <span>
#include <vector>

#include "flop/view/map_label.hpp"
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
  double projection_scale{1.0};

  [[nodiscard]] static MapViewport full(Viewport drawable, Viewport target);
  [[nodiscard]] bool covers_drawable() const;
  [[nodiscard]] MapViewport with_drawable(Viewport next) const;
  [[nodiscard]] std::optional<Vec2d> to_target(Vec2d pixels, Viewport logical) const;
  [[nodiscard]] std::optional<Vec2d> delta_to_target(Vec2d delta, Viewport logical) const;
  [[nodiscard]] std::optional<Vec2d> to_drawable_unclipped(Vec2d pixels) const;
  // Padding keeps an anchor available while part of its sprite is still in the crop.
  [[nodiscard]] std::optional<Vec2d> to_drawable(Vec2d pixels, int padding = 0) const;
};

class MapPresentation {
public:
  void advance(double real_elapsed, bool fullscreen, bool inset_hovered = false);
  [[nodiscard]] std::optional<MapViewport> viewport(Viewport drawable) const;

private:
  double fullscreen_progress_{};
  double hover_progress_{};
};

// All rectangles here use UI texels. An empty result leaves just the symbol visible.
[[nodiscard]] PixelRect place_map_name(
    PixelRect symbol, Viewport text, PixelRect bounds, std::span<const PixelRect> occupied
);

struct PresentedMapLabel {
  MapLabelId id;
  // Clipped drawable-pixel rectangles. Empty rectangles have zero width and height.
  PixelRect symbol;
  PixelRect name;
  std::optional<Vec2d> drawable_anchor{};
};

struct PresentedMap {
  MapViewport viewport;
  Viewport logical;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<PresentedMapLabel> labels{};

  [[nodiscard]] std::optional<MapLabelId> label_at(Vec2d logical_pixels) const;

  // return anchor-relative metres for a logical pixel in the displayed map
  [[nodiscard]] std::optional<Vec2d> pick(Vec2d logical_pixels) const;
};

} // namespace flop::view
