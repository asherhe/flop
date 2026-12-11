#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "flop/utils/color.hpp"
#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
  double semimajor_axis_pixels{};
  Color color{0.14f, 0.32f, 0.52f, 1.0f};

  // The sun has no parent orbit, but still fades as its disc grows.
  [[nodiscard]] float label_alpha(double icon_width_pixels) const {
    const double close = (icon_width_pixels / radius_pixels - 4) / 2;
    const double parent = root ? 1.0 : (semimajor_axis_pixels / icon_width_pixels - 1) * 2;
    return static_cast<float>(std::clamp(std::min(close, parent), 0.0, 1.0));
  }
};

struct MapCraftSymbolDraw {
  Vec2d center_pixels;
  double heading_rad;
};

struct MapOrbitMarkerDraw {
  OrbitMarkerKind kind;
  Vec2d anchor_pixels;
  double apsis_fade_size_pixels{std::numeric_limits<double>::infinity()};
  double distance_meters{};
  double ut_sec{};
  OrbitMarkerId id{};
  MapNameState state{MapNameState::hidden};
  float text_alpha{};
  unsigned encounter_number{};
  TrajectoryInterval forecast_interval{};
  bool recurring{};

  [[nodiscard]] float label_alpha(double icon_width_pixels) const {
    if (kind != OrbitMarkerKind::periapsis && kind != OrbitMarkerKind::apoapsis) return 1.0f;
    return static_cast<float>(
        std::clamp(2 * apsis_fade_size_pixels / icon_width_pixels - 1, 0.0, 1.0)
    );
  }
};

struct MapSoiDraw {
  Vec2d center_pixels;
  double radius_pixels;
  double visibility;
};

struct MapLabelDraw {
  Focus id;
  std::string name;
  Vec2d anchor_pixels;
  std::optional<std::size_t> body_index{};
  MapNameState state{MapNameState::hidden};

  float text_alpha{};
};

struct MapApproachConnector {
  Vec2d craft_pixels;
  Vec2d target_pixels;
  unsigned number;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<MapCraftSymbolDraw> craft_symbols;
  // one triangle strip per continuous visible arc, in map target pixels
  std::vector<std::vector<Vec2d>> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
  std::vector<MapApproachConnector> approach_connectors{};
  std::vector<std::vector<Vec2d>> body_orbit_strips{};
  std::vector<MapSoiDraw> spheres_of_influence{};
  // Each clipped arc inherits the orbiting body's linear color.
  std::vector<Color> body_orbit_colors{};
  std::vector<MapLabelDraw> labels{};
  double label_elapsed_sec{};
  bool reset_label_positions{true};
};

} // namespace flop::view
