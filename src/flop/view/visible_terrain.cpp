#include "flop/view/visible_terrain.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <unordered_set>

namespace flop::view {

VisibleTerrain TerrainView::visible(
    Vec2d camera_from_body, double body_angle_rad, const OrthographicProjection &projection
) {
  if (!is_finite(camera_from_body) || !std::isfinite(body_angle_rad) ||
      !std::isfinite(projection.pixels_per_meter) || projection.pixels_per_meter <= 0 ||
      projection.viewport.width <= 0 || projection.viewport.height <= 0) {
    throw std::invalid_argument("invalid terrain view");
  }
  const auto &v = projection.viewport;
  const double view_radius = std::max({
      projection.unproject({0, 0}).length(),
      projection.unproject({static_cast<double>(v.width), 0}).length(),
      projection.unproject({0, static_cast<double>(v.height)}).length(),
      projection.unproject({static_cast<double>(v.width), static_cast<double>(v.height)}).length(),
  });
  const double distance = camera_from_body.length();
  const double margin =
      view_radius + world::TerrainProfile::maximum_elevation_m + 2 * profile_.spacing_m();
  VisibleTerrain result;
  if (distance + margin < profile_.radius_m()) result.solid_viewport = true;
  else if (distance - margin <= profile_.radius_m()) {
    constexpr double tau = 2 * std::numbers::pi;
    const double angle = std::atan2(camera_from_body.y, camera_from_body.x);
    const double center = std::remainder(angle - body_angle_rad, tau);
    const double width = distance <= margin ? std::numbers::pi : std::asin(margin / distance);
    const double step = tau / profile_.sample_count();
    const auto first = static_cast<std::int64_t>(std::floor((center - width) / step)) - 1;
    const auto last = static_cast<std::int64_t>(std::ceil((center + width) / step)) + 1;
    const auto count = profile_.sample_count();
    const auto wrap = [count](std::int64_t i) {
      const auto n = i % count;
      return n < 0 ? n + count : n;
    };
    std::unordered_set<std::int64_t> needed;
    result.surface.reserve(static_cast<std::size_t>(last - first + 1));
    const Vec2d radial{std::cos(angle), std::sin(angle)};
    const Vec2d tangent = radial.perpendicular();
    for (auto index = first; index <= last; ++index) {
      const auto canonical = wrap(index);
      const auto chunk_index = canonical / world::TerrainProfile::segments_per_chunk;
      needed.insert(chunk_index);
      const auto chunk = profile_.chunk(chunk_index);
      const double h =
          chunk->elevations[static_cast<std::size_t>(canonical - chunk->first_segment + 1)];
      const double delta = (static_cast<double>(index) * step) - center;
      const double sine = std::sin(delta);
      const double half_sine = std::sin(delta * 0.5);
      const double cosine_minus_one = -2 * half_sine * half_sine;
      const double r = profile_.radius_m() + h;
      const Vec2d direction = radial * (1 + cosine_minus_one) + tangent * sine;
      const Vec2d position =
          radial * (h - (distance - profile_.radius_m()) + r * cosine_minus_one) +
          tangent * (r * sine);
      result.surface.push_back({position, -direction});
    }
    for (const auto index : loaded_)
      if (!needed.contains(index)) profile_.evict(index);
    loaded_ = std::move(needed);
    return result;
  }
  for (const auto index : loaded_)
    profile_.evict(index);
  loaded_.clear();
  return result;
}

} // namespace flop::view
