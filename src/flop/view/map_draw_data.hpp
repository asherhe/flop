#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "flop/utils/color.hpp"
#include "flop/view/context_menu.hpp"
#include "flop/view/focus.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/polar_grid.hpp"
#include "flop/view/trajectory_path.hpp"

namespace flop::view {

inline constexpr Color craft_trajectory_color{0.33f, 0.68f, 0.88f, 1.0f};
inline constexpr Color other_craft_trajectory_color{0.72f, 0.79f, 0.84f, 0.65f};
// sRGB swatches at the live blue's OKLCH lightness (0.715) and chroma (0.113).
// The live route uses slot zero. Dashed routes retain their existing opacity.
inline constexpr std::array maneuver_trajectory_palette{
    Color{craft_trajectory_color.r, craft_trajectory_color.g, craft_trajectory_color.b, 0.85f},
    Color{0.45519f, 0.71288f, 0.46347f, 0.85f}, // Green, 145 degrees
    Color{0.84190f, 0.56964f, 0.33702f, 0.85f}, // Orange, 60 degrees
    Color{0.72446f, 0.55936f, 0.84703f, 0.85f}  // Purple, 310 degrees
};

struct MapDiscDraw {
  Vec2d center_pixels;
  double radius_pixels;
  bool root;
  double semimajor_axis_pixels{};
  Color color{0.14f, 0.32f, 0.52f, 1.0f};

  std::string name;
  Vec2d sun_direction;
  double surface_angle_rad;
  float sun_intensity{};
  double radius_meters{};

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

  // Steady visibility of the attached arc for the UI marker fade.
  float trajectory_opacity{1.0f};
  std::optional<double> periodic_epoch{};
  std::optional<Color> forecast_color{};
  std::string crossing_body{};
  std::string approach_eta{};
  std::string repeated_approach_eta{};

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

struct MapOrbitStripDraw {
  std::vector<Vec2d> vertices;
  // Linear RGB with straight alpha at peak visibility.
  Color color;
  // Position of each vertex in the sweep pass. A loop can continue past 1.
  // Empty when the strip does not take part in the sweep.
  std::vector<float> sweep{};
  // Opacity multiplier per vertex. An empty array leaves the strip at full strength.
  std::vector<float> vertex_opacity{};
};

inline constexpr double map_sweep_period_sec = 5.0;

// The opacity ramp travels the route once per period of real time.
struct MapSweep {
  bool active{};
  // Position of the sweep head in the pass.
  float phase{};
};

struct MapApproachConnector {
  Vec2d craft_pixels;
  Vec2d target_pixels;
  unsigned number;
  std::optional<Color> forecast_color{};
};

struct MapManeuverShape {
  Vec2d start;
  Vec2d end;
  double width;
  Color color;
};

struct MapDrawData {
  Viewport viewport{};
  std::vector<MapDiscDraw> bodies;
  std::vector<MapCraftSymbolDraw> craft_symbols;
  // one triangle strip per continuous visible arc, in map target pixels
  std::vector<MapOrbitStripDraw> trajectory_strips;
  std::vector<MapOrbitMarkerDraw> orbit_markers{};
  std::vector<MapApproachConnector> approach_connectors{};
  std::vector<MapOrbitStripDraw> body_orbit_strips{};
  std::vector<MapSoiDraw> spheres_of_influence{};
  std::vector<MapLabelDraw> labels{};
  std::vector<MapManeuverShape> maneuver_shapes{};
  MapSweep sweep{};
  double label_elapsed_sec{};
  bool reset_label_positions{true};
  bool show_atmosphere_sample_count{};
  std::optional<ContextMenu> context_menu{};
  std::vector<PolarGridRegion> polar_grids{};
  double virtual_focal_length_pixels{};
};

} // namespace flop::view
