#include "flop/view/map_viewport.hpp"

#include <algorithm>

namespace flop::view {
namespace {

bool fits(PixelRect rect, Viewport viewport) {
  return rect.x >= 0 && rect.y >= 0 && rect.width > 0 && rect.height > 0 &&
         rect.width <= viewport.width && rect.height <= viewport.height &&
         rect.x <= viewport.width - rect.width && rect.y <= viewport.height - rect.height;
}

bool contains(PixelRect rect, Vec2d pixels) {
  return pixels.x >= rect.x && pixels.x < rect.x + rect.width && pixels.y >= rect.y &&
         pixels.y < rect.y + rect.height;
}

Vec2d remap(Vec2d pixels, PixelRect from, PixelRect to) {
  return {
      to.x + (pixels.x - from.x) * to.width / from.width,
      to.y + (pixels.y - from.y) * to.height / from.height,
  };
}

} // namespace

MapViewport MapViewport::full(Viewport drawable, Viewport target) {
  return {
      drawable, target, {0, 0, drawable.width, drawable.height}, {0, 0, target.width, target.height}
  };
}

std::optional<Vec2d> MapViewport::to_target(Vec2d pixels, Viewport logical) const {
  if (logical.width <= 0 || logical.height <= 0 || !fits(destination, drawable) ||
      !fits(source, target))
    return std::nullopt;
  const auto point =
      remap(pixels, {0, 0, logical.width, logical.height}, {0, 0, drawable.width, drawable.height});
  if (!contains(destination, point)) return std::nullopt;
  return remap(point, destination, source);
}

std::optional<Vec2d> MapViewport::to_drawable(Vec2d pixels) const {
  if (!fits(destination, drawable) || !fits(source, target) || !contains(source, pixels))
    return std::nullopt;
  return remap(pixels, source, destination);
}

std::optional<Vec2d> MapViewport::delta_to_target(Vec2d delta, Viewport logical) const {
  if (logical.width <= 0 || logical.height <= 0 || !fits(destination, drawable) ||
      !fits(source, target))
    return std::nullopt;
  const auto drawable_delta =
      remap(delta, {0, 0, logical.width, logical.height}, {0, 0, drawable.width, drawable.height});
  return remap(
      drawable_delta,
      {0, 0, destination.width, destination.height},
      {0, 0, source.width, source.height}
  );
}

PixelRect place_map_name(
    PixelRect symbol, Viewport text, PixelRect bounds, std::span<const PixelRect> occupied
) {
  constexpr int gap = 3;
  if (bounds.height < text.height || text.width <= 0) return {};
  const auto overlaps = [](PixelRect a, PixelRect b) {
    return a.x < b.x + b.width && a.x + a.width > b.x && a.y < b.y + b.height &&
           a.y + a.height > b.y;
  };
  // A craft and its primary can share a screen position. Clear both icons in that case.
  int left = symbol.x, right = symbol.x + symbol.width;
  for (const auto other : occupied) {
    if (!overlaps(symbol, other)) continue;
    left = std::min(left, other.x);
    right = std::max(right, other.x + other.width);
  }
  const int y = std::clamp(
      symbol.y + (symbol.height - text.height) / 2, bounds.y, bounds.y + bounds.height - text.height
  );
  for (int x : {right + gap, left - gap - text.width}) {
    if (x < bounds.x || x + text.width > bounds.x + bounds.width) continue;
    const PixelRect candidate{x, y, text.width, text.height};
    if (std::ranges::none_of(occupied, [&](PixelRect other) { return overlaps(candidate, other); }))
      return candidate;
  }
  return {};
}

std::optional<MapLabelId> PresentedMap::label_at(Vec2d logical_pixels) const {
  if (logical.width <= 0 || logical.height <= 0) return {};
  const auto point = remap(
      logical_pixels,
      {0, 0, logical.width, logical.height},
      {0, 0, viewport.drawable.width, viewport.drawable.height}
  );
  // Names are painted over symbols. Within each layer the last draw wins.
  for (auto it = labels.rbegin(); it != labels.rend(); ++it)
    if (contains(it->name, point)) return it->id;
  for (auto it = labels.rbegin(); it != labels.rend(); ++it)
    if (contains(it->symbol, point)) return it->id;
  // Keep a revealed name reachable across the gap beside the symbol.
  for (const auto &[id, symbol, name] : labels) {
    if (!symbol.width || !name.width) continue;
    const int left = std::min(symbol.x + symbol.width, name.x + name.width);
    const int right = std::max(symbol.x, name.x);
    if (contains({left, name.y, right - left, name.height}, point)) return id;
  }
  return {};
}

std::optional<Vec2d> PresentedMap::pick(Vec2d logical_pixels) const {
  const auto pixels = viewport.to_target(logical_pixels, logical);
  if (!pixels) return std::nullopt;
  return camera_position_meters + projection.unproject(*pixels);
}

} // namespace flop::view
