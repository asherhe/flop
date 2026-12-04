#include "flop/view/map_viewport.hpp"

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

std::optional<Vec2d> PresentedMap::pick(Vec2d logical_pixels) const {
  const auto pixels = viewport.to_target(logical_pixels, logical);
  if (!pixels) return std::nullopt;
  return camera_position_meters + projection.unproject(*pixels);
}

} // namespace flop::view
