#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>

#include "flop/view/map_viewport.hpp"

namespace flop::view {

inline constexpr double polar_grid_cell_pixels = 40;
inline constexpr double polar_grid_base_spokes = 12;

struct PolarGrid {
  Vec2d center_pixels;
  double ring_spacing_pixels;
  double spoke_count;
  double orientation_rad;
};

struct PolarGridRegion {
  PolarGrid grid;
  PixelRect bounds;
  double soi_radius_pixels;
  std::optional<std::size_t> parent;
};

[[nodiscard]] inline double polar_grid_radius(Vec2d center, PixelRect crop) {
  const Vec2d midpoint{crop.x + crop.width * 0.5, crop.y + crop.height * 0.5};
  const auto offset = midpoint - center;
  const double width = crop.width;
  const double height = crop.height;
  return std::sqrt(offset.dot(offset) + (width * width + height * height) / 12.0);
}

[[nodiscard]] inline double polar_ring_spacing(double target_meters) {
  const double decade = std::pow(10.0, std::floor(std::log10(target_meters)));
  const double within_decade = target_meters / decade;
  if (within_decade < std::numbers::sqrt2) return decade;
  if (within_decade < std::sqrt(10.0)) return 2 * decade;
  if (within_decade < std::sqrt(50.0)) return 5 * decade;
  return 10 * decade;
}

[[nodiscard]] inline double polar_spoke_count(double radius_pixels) {
  const double ideal = 2 * std::numbers::pi * radius_pixels / polar_grid_cell_pixels;
  const double subdivisions = std::round(std::log2(std::max(1.0, ideal / polar_grid_base_spokes)));
  return polar_grid_base_spokes * std::exp2(subdivisions);
}

[[nodiscard]] inline PolarGrid make_polar_grid(
    Vec2d center, const OrthographicProjection &projection, double radius_pixels
) {
  return {
      center,
      polar_ring_spacing(polar_grid_cell_pixels / projection.pixels_per_meter) *
          projection.pixels_per_meter,
      polar_spoke_count(radius_pixels),
      projection.orientation_rad,
  };
}

} // namespace flop::view
