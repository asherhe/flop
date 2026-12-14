#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "flop/app/maneuver_planner.hpp"
#include "flop/utils/color.hpp"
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

struct MapBodyDisc {
  // Geometry in map target pixels, before cropping and display scaling.
  Vec2d center_pixels;
  double radius_pixels;
};

struct PresentedMapLabel {
  MapLabelId id;
  // Clipped drawable-pixel rectangles. Empty rectangles have zero width and height.
  PixelRect symbol;
  PixelRect name;
  std::optional<Vec2d> drawable_anchor{};
  std::optional<MapBodyDisc> body_disc{};
};

struct MapTimedPoint {
  Vec2d target;
  double ut;
};

struct MapArcPick {
  orbit::OriginId origin_id;
  orbit::OriginId attachment;
  std::vector<MapTimedPoint> points;
  double epoch{};
  Color color{};
  std::optional<double> period{};
  std::optional<ManeuverTrajectorySource> maneuver_source{};
};

struct MapManeuverGrip {
  app::ManeuverId node;
  orbit::OriginId attachment;
  Vec2d drawable;
  Vec2d direction;
  unsigned axis;
  double radius;
  std::optional<double> epoch{};
  double arm_sign{1};
};

struct MapManeuverLabel {
  MapLabelId id;
  double ut;
  std::optional<double> period{};
  std::optional<double> periodic_epoch{};
};

enum class ManeuverField { time, prograde, radial, time_step, delta_v_step, orbit, erase, done };

struct ManeuverEditorControl {
  ManeuverField field;
  int step;
  PixelRect rect;
  std::string text;
  bool enabled{true};
  std::optional<std::size_t> caret{};
  bool emphasized{};
};

struct ManeuverEditorLabel {
  Vec2d origin;
  std::string text;
};

struct ManeuverEditorLayout {
  app::ManeuverId node;
  PixelRect panel;
  std::vector<ManeuverEditorControl> controls{};
  std::vector<ManeuverEditorLabel> labels{};
  std::optional<PixelRect> progress_panel{};
};

struct MapManeuverPresentation {
  Viewport logical{};
  std::vector<MapArcPick> arcs;
  std::vector<MapManeuverGrip> grips;
  std::vector<MapManeuverLabel> labels;
  std::optional<ManeuverEditorLayout> editor{};
  std::vector<MapArcPick> time_edit_arcs{};
};

struct PresentedMap {
  MapViewport viewport;
  Viewport logical;
  OrthographicProjection projection;
  Vec2d camera_position_meters;
  std::vector<PresentedMapLabel> labels{};
  MapManeuverPresentation maneuver{};
  world::CraftId subject{world::CraftId::invalid};

  [[nodiscard]] Vec2d to_drawable(Vec2d logical_pixels) const;
  [[nodiscard]] Vec2d clamp_to_map(Vec2d logical_pixels) const;
  [[nodiscard]] bool over_maneuver_editor(Vec2d logical_pixels) const;
  [[nodiscard]] std::optional<MapLabelId> label_at(Vec2d logical_pixels) const;
  [[nodiscard]] const Focus *body_at(Vec2d logical_pixels) const;

  // return anchor-relative metres for a logical pixel in the displayed map
  [[nodiscard]] std::optional<Vec2d> pick(Vec2d logical_pixels) const;
};

} // namespace flop::view
