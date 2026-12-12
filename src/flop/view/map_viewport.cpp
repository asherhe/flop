#include "flop/view/map_viewport.hpp"

#include <algorithm>
#include <cmath>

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

constexpr int reference_height = 720;
constexpr int inset_width = 320;
constexpr int inset_height = 220;
constexpr int inset_margin = 16;
constexpr double hover_growth = 1.2;
constexpr double fullscreen_duration_sec = 0.2;
constexpr double hover_duration_sec = 0.14;

double advance_progress(double progress, bool extending, double elapsed, double duration) {
  const double step = std::max(0.0, elapsed) / duration;
  return std::clamp(progress + (extending ? step : -step), 0.0, 1.0);
}

double smoothstep(double progress) {
  return progress * progress * (3.0 - 2.0 * progress);
}

int interpolate_pixel(int from, int to, double progress) {
  return static_cast<int>(std::lround(std::lerp(double(from), double(to), progress)));
}

} // namespace

void MapPresentation::advance(double real_elapsed, bool fullscreen, bool inset_hovered) {
  fullscreen_progress_ =
      advance_progress(fullscreen_progress_, fullscreen, real_elapsed, fullscreen_duration_sec);
  hover_progress_ =
      advance_progress(hover_progress_, inset_hovered, real_elapsed, hover_duration_sec);
}

std::optional<MapViewport> MapPresentation::viewport(Viewport drawable) const {
  if (drawable.width <= 0 || drawable.height <= 0) return std::nullopt;

  const double window_scale = double(drawable.height) / reference_height;
  const int margin = std::min(
      static_cast<int>(std::lround(inset_margin * window_scale)),
      (std::min(drawable.width, drawable.height) - 1) / 2
  );
  const double scale = std::min(
      {window_scale,
       (drawable.width - 2 * margin) / (inset_width * hover_growth),
       (drawable.height - 2 * margin) / (inset_height * hover_growth)}
  );
  const auto extent = [scale](int size, double growth) {
    return std::max(1, static_cast<int>(std::lround(size * scale * growth)));
  };
  const Viewport resting{extent(inset_width, 1.0), extent(inset_height, 1.0)};
  const double growth = std::lerp(1.0, hover_growth, smoothstep(hover_progress_));
  const Viewport hovered{extent(inset_width, growth), extent(inset_height, growth)};
  const double progress = smoothstep(fullscreen_progress_);

  const int top = interpolate_pixel(margin, 0, progress);
  const int right = interpolate_pixel(drawable.width - margin, drawable.width, progress);
  const auto rectangle = [&](Viewport inset) {
    const int left = interpolate_pixel(drawable.width - margin - inset.width, 0, progress);
    const int bottom = interpolate_pixel(margin + inset.height, drawable.height, progress);
    return PixelRect{left, top, right - left, bottom - top};
  };
  const PixelRect framing = rectangle(resting);
  const PixelRect destination = rectangle(hovered);
  const double resting_scale =
      std::min(double(resting.width) / drawable.width, double(resting.height) / drawable.height);
  // Fit the resting world bounds through the full-screen transition. Hover only grows the crop.
  const double projection_scale =
      resting_scale *
      std::min(double(framing.width) / resting.width, double(framing.height) / resting.height);

  const PixelRect source{
      (drawable.width - destination.width) / 2,
      (drawable.height - destination.height) / 2,
      destination.width,
      destination.height
  };
  return MapViewport{drawable, drawable, destination, source, projection_scale};
}

MapViewport MapViewport::full(Viewport drawable, Viewport target) {
  return {
      drawable, target, {0, 0, drawable.width, drawable.height}, {0, 0, target.width, target.height}
  };
}

bool MapViewport::covers_drawable() const {
  return destination.x == 0 && destination.y == 0 && destination.width == drawable.width &&
         destination.height == drawable.height;
}

MapViewport MapViewport::with_drawable(Viewport next) const {
  if (next.width == drawable.width && next.height == drawable.height) return *this;
  if (!fits(destination, drawable) || next.width <= 0 || next.height <= 0)
    return {next, target, {}, source, projection_scale};

  // Reconcile a resize between building the map and acquiring the swapchain image.
  const auto scale_edge = [](int pixel, int before, int after) {
    return static_cast<int>(std::lround(double(pixel) * after / before));
  };
  const int left = std::min(scale_edge(destination.x, drawable.width, next.width), next.width - 1);
  const int top =
      std::min(scale_edge(destination.y, drawable.height, next.height), next.height - 1);
  const int right = scale_edge(destination.x + destination.width, drawable.width, next.width);
  const int bottom = scale_edge(destination.y + destination.height, drawable.height, next.height);
  return {
      next,
      target,
      {left, top, std::max(1, right - left), std::max(1, bottom - top)},
      source,
      projection_scale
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

std::optional<Vec2d> MapViewport::to_drawable_unclipped(Vec2d pixels) const {
  if (!fits(destination, drawable) || !fits(source, target) || !is_finite(pixels))
    return std::nullopt;
  const auto point = remap(pixels, source, destination);
  return is_finite(point) ? std::optional{point} : std::nullopt;
}

std::optional<Vec2d> MapViewport::to_drawable(Vec2d pixels, int padding) const {
  const auto point = to_drawable_unclipped(pixels);
  if (point && point->x >= double(destination.x) - padding &&
      point->y >= double(destination.y) - padding &&
      point->x < double(destination.x) + destination.width + padding &&
      point->y < double(destination.y) + destination.height + padding)
    return point;
  return std::nullopt;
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

Vec2d PresentedMap::to_drawable(Vec2d logical_pixels) const {
  return remap(
      logical_pixels,
      {0, 0, logical.width, logical.height},
      {0, 0, viewport.drawable.width, viewport.drawable.height}
  );
}

Vec2d PresentedMap::clamp_to_map(Vec2d logical_pixels) const {
  auto pixel = to_drawable(logical_pixels);
  const auto &destination = viewport.destination;
  pixel.x = std::clamp(pixel.x, double(destination.x), destination.x + destination.width - 0.5);
  pixel.y = std::clamp(pixel.y, double(destination.y), destination.y + destination.height - 0.5);
  return remap(
      pixel,
      {0, 0, viewport.drawable.width, viewport.drawable.height},
      {0, 0, logical.width, logical.height}
  );
}

bool PresentedMap::over_maneuver_editor(Vec2d logical_pixels) const {
  return maneuver.editor && contains(maneuver.editor->panel, to_drawable(logical_pixels));
}

std::optional<MapLabelId> PresentedMap::label_at(Vec2d logical_pixels) const {
  if (logical.width <= 0 || logical.height <= 0) return {};
  const auto point = to_drawable(logical_pixels);
  if (!fits(viewport.destination, viewport.drawable) || !contains(viewport.destination, point))
    return {};
  // Names are painted over symbols. Within each layer the last draw wins.
  for (auto it = labels.rbegin(); it != labels.rend(); ++it)
    if (contains(it->name, point)) return it->id;
  for (auto it = labels.rbegin(); it != labels.rend(); ++it)
    if (contains(it->symbol, point)) return it->id;
  // Keep a revealed name reachable across the gap beside the symbol.
  for (const auto &label : labels) {
    const auto &symbol = label.symbol;
    const auto &name = label.name;
    if (!symbol.width || !name.width) continue;
    const int left = std::min(symbol.x + symbol.width, name.x + name.width);
    const int right = std::max(symbol.x, name.x);
    if (contains({left, name.y, right - left, name.height}, point)) return label.id;
  }
  return {};
}

const Focus *PresentedMap::body_at(Vec2d logical_pixels) const {
  const auto pixels = viewport.to_target(logical_pixels, logical);
  if (!pixels) return nullptr;
  for (auto it = labels.rbegin(); it != labels.rend(); ++it) {
    const auto &disc = it->body_disc;
    if (disc && (*pixels - disc->center_pixels).length() <= disc->radius_pixels)
      return std::get_if<Focus>(&it->id);
  }
  return nullptr;
}

std::optional<Vec2d> PresentedMap::pick(Vec2d logical_pixels) const {
  const auto pixels = viewport.to_target(logical_pixels, logical);
  if (!pixels) return std::nullopt;
  return camera_position_meters + projection.unproject(*pixels);
}

} // namespace flop::view
