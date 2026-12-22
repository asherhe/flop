#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "flop/config/body_visual_config.hpp"
#include "flop/math/vec2.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/view/auto_steer.hpp"
#include "flop/view/focus.hpp"
#include "flop/view/lighting.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/visible_terrain.hpp"
#include "flop/world/universe.hpp"

namespace flop::view {

struct FlightBuildInputs {
  const world::Universe &universe;
  world::CraftId subject;
  const std::vector<config::BodyVisualConfig> &body_visuals;
  const world::ParticleManager *particles{};
  Viewport viewport{1280, 720};
  std::optional<Vec2d> maneuver_direction{};
  // Animated autosteer target bearing for the subject; overrides the committed target so the
  // marker eases between holds. Presentation only.
  std::optional<double> auto_steer_target_rad{};
  std::map<std::string, TerrainView> *terrain_views{};
};
struct FlightDrawData;
struct CameraState;
// Tests whether either involved craft overlaps the current flight camera viewport.
[[nodiscard]] bool collision_visible(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    const world::PartCollision &collision
);
enum class CameraZoom { flight, map };
struct CameraState {
  explicit CameraState(Focus anchor = {}, CameraZoom zoom = CameraZoom::flight) :
      anchor_(std::move(anchor)), zoom_(zoom) {}
  CameraState(CameraState &&) noexcept = default;
  CameraState &operator=(CameraState &&) noexcept = default;

  [[nodiscard]] const Focus &anchor() const { return anchor_; }
  [[nodiscard]] double clamp_span(double span) const;

  void focus_on(const Focus &object) {
    anchor_ = object;
    position_meters = {};
    focus_tween_.reset();
  }

  bool frame_focus(
      const Focus &object,
      const world::Universe &universe,
      Viewport viewport,
      bool preserve_span = false
  );
  void advance_focus(double real_elapsed);
  // Update the flight presentation offset after the latest committed world tick.
  void advance_shake(const world::Universe &universe, Viewport drawable, double real_elapsed);
  [[nodiscard]] Vec2d shake_offset_pixels() const noexcept { return shake_offset_pixels_; }

  Vec2d position_meters{};
  double lens_span_meters{14.4};
  double orientation_rad{};

  // input uses logical pixels; the viewport uses drawable pixels
  void update(
      const platform::CameraInput &input,
      int logical_width,
      int logical_height,
      int pixel_width,
      int pixel_height
  );

  // return the picked position relative to the focus, in metres
  [[nodiscard]] std::optional<Vec2d> pick(Vec2d pixels, Viewport logical, Viewport drawable) const;
  [[nodiscard]] OrthographicProjection projection(Viewport drawable) const;
  [[nodiscard]] Vec2d offset_to_sun(const world::Universe &universe) const;

private:
  struct FocusTween {
    Vec2d start_position_meters;
    double start_span_meters;
    double target_span_meters;
    double elapsed_sec{};
  };

  Vec2d shake_offset_pixels_{};
  double shake_time_sec_{};
  Focus anchor_;
  CameraZoom zoom_;
  std::optional<FocusTween> focus_tween_;
};
struct SceneMaterials {
  std::vector<std::shared_ptr<const craft::plugin::SpriteConfig>> sprites;
  std::vector<std::shared_ptr<const craft::plugin::ParticleConfig>> particles;
};

[[nodiscard]] SceneMaterials collect_materials(const world::Universe &universe);
[[nodiscard]] FlightDrawData build_flight(
    const CameraState &camera, const FlightBuildInputs &context
);

struct PointF {
  float x{}, y{};
};
struct TerrainDraw {
  Color color;
  std::vector<PointF> vertices;
};
struct SpriteDraw {
  world::CraftId craft;
  craft::PartId part;
  craft::PluginId plugin;
  Vec2d camera_relative_meters;
  PointF center_pixels;
  double angle_rad{};
  std::shared_ptr<const craft::plugin::SpriteConfig> visual;
  // lower-left, lower-right, upper-right, upper-left in sprite-local coordinates
  std::array<PointF, 4> corners_pixels{};
  SpriteSunlight sun;
  SpritePlanetShine planet_shine;
};
struct LightDraw {
  world::CraftId craft;
  craft::PartId part;
  craft::PluginId plugin;
  Vec2d camera_relative_meters;
  PointF center_pixels;
  float inner_radius_pixels{};
  float outer_radius_pixels{};
  float falloff{};
  // linear rgb includes authored intensity and the runtime strength
  std::array<float, 3> color{};
  // distance above the sprite plane in drawable pixels
  float z_offset_pixels{};
};
struct PlanetDraw {
  std::string name;
  Vec2d camera_relative_meters;
  PointF center_pixels;
  double radius_meters{};
  float radius_pixels{};
  config::BodyVisualConfig visual;
};
enum class HudAnchor { top_left, bottom_center, bottom_right };

struct TextDraw {
  std::string text;
  HudAnchor anchor;
  Vec2d offset_texels;
  std::array<float, 4> tint{1, 1, 1, 1};
};
struct ResourceRowDraw {
  std::string name;
  std::string amount;
};
struct ResourceTableDraw {
  std::string heading{"===RESOURCES==="};
  std::vector<ResourceRowDraw> rows;
};

// Screen-space presentation layered over a view's scene.
struct HudDrawData {
  std::vector<TextDraw> text;
  std::optional<AutoSteerDraw> auto_steer;
  AutoSteerAppearance auto_steer_appearance;
};

[[nodiscard]] HudDrawData build_map_hud(
    const world::Universe &world,
    world::CraftId id,
    double camera_orientation_rad,
    std::optional<Vec2d> maneuver_direction = {},
    std::optional<double> auto_steer_target_rad = {}
);

struct ParticleDraw {
  PointF center_pixels;
  float size_pixels{};
  std::array<float, 4> color{}; // in linear rgb
  float angle_rad{};
  std::shared_ptr<const craft::plugin::ParticleConfig> config;
};

enum class ToneMapper { hable = 0, reinhard = 1, aces_fitted = 2 };

struct PostProcessSettings {
  bool antialiasing{true};
  bool tonemapping{true};
  float exposure_stops{0.0f}; // manual adjustment relative to the view baseline
  float view_exposure_stops{};
  float white_point{11.2f}; // linear scene value mapped to display white
  float vignette_intensity{0.308f};
  float vignette_smoothness{0.454f};
  ToneMapper tone_mapper{ToneMapper::hable};
  bool match_middle_gray{true};
  float solar_exposure_stops{};

  [[nodiscard]] float effective_exposure_stops() const;
};
struct FlightDrawData {
  double ut_sec{};
  Viewport viewport{};
  PostProcessSettings post_process;
  std::vector<std::pair<world::CraftId, Vec2d>> craft_pixels;
  std::vector<PlanetDraw> planets;
  std::vector<TerrainDraw> terrain;
  std::vector<SpriteDraw> sprites;
  std::vector<LightDraw> lights;
  std::vector<ParticleDraw> particles;
  HudDrawData hud;
  std::optional<ResourceTableDraw> resource_table;
};

} // namespace flop::view
