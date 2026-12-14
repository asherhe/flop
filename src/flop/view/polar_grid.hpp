#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <unordered_map>

#include "flop/orbit/origin_id.hpp"
#include "flop/view/map_viewport.hpp"

namespace flop::view {

inline constexpr double polar_grid_cell_pixels = 40;
inline constexpr double polar_grid_base_spokes = 12;
inline constexpr double polar_grid_arc_to_ring_ratio = 2.0;

struct PolarGrid {
  Vec2d center_pixels;
  double orientation_rad;
  double ring_level;
  double representative_radius_pixels;
  double ring_spacing_pixels{};
  double spoke_count{};
  double next_ring_spacing_pixels{};
  double next_spoke_count{};
  double major_ring_spacing_pixels{};
  double next_major_ring_spacing_pixels{};
  double major_spoke_count{};
  double next_major_spoke_count{};
  float ring_blend{};
  float spoke_blend{};
  float major_spoke_blend{};
  double surface_radius_pixels{};
};

[[nodiscard]] inline double polar_ring_phase(double radius, double surface_radius, double spacing) {
  return std::remainder(radius - surface_radius, spacing);
}

struct PolarGridRegion {
  orbit::OriginId origin_id;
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

[[nodiscard]] inline double polar_ring_level(double target_meters) {
  const double logarithm = std::log10(target_meters);
  const double decade = std::floor(logarithm);
  const double fraction = logarithm - decade;
  constexpr double log_two = std::numbers::log10e * std::numbers::ln2;
  constexpr double log_five = 1 - log_two;
  if (fraction < log_two) return 3 * decade + fraction / log_two;
  if (fraction < log_five) return 3 * decade + 1 + (fraction - log_two) / (log_five - log_two);
  return 3 * decade + 2 + (fraction - log_five) / (1 - log_five);
}

[[nodiscard]] inline double polar_ring_interval(double level) {
  constexpr std::array intervals{1.0, 2.0, 5.0};
  const double decade = std::floor(level / 3);
  return intervals[static_cast<std::size_t>(level - 3 * decade)] * std::pow(10.0, decade);
}

[[nodiscard]] inline double polar_major_ring_interval(double minor_level) {
  // 1 -> 5, 2 -> 10, 5 -> 20 keeps each major ring on a minor ring
  return polar_ring_interval(minor_level + 2);
}

[[nodiscard]] inline double polar_spoke_level(double radius_pixels, double ring_spacing_pixels) {
  const double ideal =
      2 * std::numbers::pi * radius_pixels / (ring_spacing_pixels * polar_grid_arc_to_ring_ratio);
  return std::log2(std::max(1.0, ideal / polar_grid_base_spokes));
}

inline void set_polar_grid_major_spokes(PolarGrid &grid, double spoke) {
  const double lower = std::floor(spoke);
  grid.major_spoke_count = polar_grid_base_spokes * std::exp2(lower);
  grid.next_major_spoke_count = polar_grid_base_spokes * std::exp2(std::ceil(spoke));
  grid.major_spoke_blend = static_cast<float>(spoke - lower);
}

inline void set_polar_grid_rings(PolarGrid &grid, double ring, double pixels_per_meter) {
  const double ring_floor = std::floor(ring);
  grid.ring_spacing_pixels = polar_ring_interval(ring_floor) * pixels_per_meter;
  const double ring_ceil = std::ceil(ring);
  grid.next_ring_spacing_pixels = polar_ring_interval(ring_ceil) * pixels_per_meter;
  grid.major_ring_spacing_pixels = polar_major_ring_interval(ring_floor) * pixels_per_meter;
  grid.next_major_ring_spacing_pixels = polar_major_ring_interval(ring_ceil) * pixels_per_meter;
  grid.ring_blend = static_cast<float>(ring - ring_floor);
}

inline void set_polar_grid_spokes(PolarGrid &grid, double spoke) {
  const double spoke_floor = std::floor(spoke);
  grid.spoke_count = polar_grid_base_spokes * std::exp2(spoke_floor);
  grid.next_spoke_count = polar_grid_base_spokes * std::exp2(std::ceil(spoke));
  grid.spoke_blend = static_cast<float>(spoke - spoke_floor);
}

[[nodiscard]] inline PolarGrid make_polar_grid(
    Vec2d center, const OrthographicProjection &projection, double radius_pixels
) {
  PolarGrid grid{
      center,
      projection.orientation_rad,
      polar_ring_level(polar_grid_cell_pixels / projection.pixels_per_meter),
      radius_pixels,
  };
  set_polar_grid_rings(grid, std::round(grid.ring_level), projection.pixels_per_meter);
  set_polar_grid_spokes(
      grid, std::round(polar_spoke_level(radius_pixels, grid.ring_spacing_pixels))
  );
  set_polar_grid_major_spokes(
      grid, std::round(polar_spoke_level(radius_pixels, grid.major_ring_spacing_pixels))
  );
  return grid;
}

class PolarGridPresentation {
public:
  void advance(std::span<PolarGridRegion> regions, double pixels_per_meter, double elapsed_sec) {
    for (auto &region : regions) {
      auto &grid = region.grid;
      auto &levels = levels_[region.origin_id];
      set_polar_grid_rings(
          grid, levels.ring.advance(grid.ring_level, elapsed_sec), pixels_per_meter
      );
      // use the visible ring transition when choosing the angular spacing
      const auto spoke_level = [&](double spacing, double next) {
        const double blended = spacing * std::pow(next / spacing, grid.ring_blend);
        return polar_spoke_level(grid.representative_radius_pixels, blended);
      };
      set_polar_grid_spokes(
          grid,
          levels.spoke.advance(
              spoke_level(grid.ring_spacing_pixels, grid.next_ring_spacing_pixels), elapsed_sec
          )
      );
      set_polar_grid_major_spokes(
          grid,
          levels.major_spoke.advance(
              spoke_level(grid.major_ring_spacing_pixels, grid.next_major_ring_spacing_pixels),
              elapsed_sec
          )
      );
    }
  }

private:
  struct Level {
    std::optional<double> target;
    double displayed{};

    double advance(double ideal, double elapsed_sec) {
      constexpr double hysteresis = 0.08;
      constexpr double fade_sec = 0.16;
      const double nearest = std::round(ideal);
      if (!target || std::abs(nearest - displayed) > 1.5) {
        target = nearest;
        displayed = nearest;
      }
      if (std::abs(ideal - *target) > 0.5 + hysteresis) target = nearest;
      const double step = std::clamp(elapsed_sec / fade_sec, 0.0, 1.0);
      displayed += std::clamp(*target - displayed, -step, step);
      return displayed;
    }
  };

  struct Levels {
    Level ring;
    Level spoke;
    Level major_spoke;
  };
  std::unordered_map<orbit::OriginId, Levels> levels_;
};

} // namespace flop::view
