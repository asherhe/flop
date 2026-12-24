#pragma once

#include <array>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "flop/config/body_visual_config.hpp"
#include "flop/math/vec2.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/view/auto_steer.hpp"
#include "flop/view/camera.hpp"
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
// tests whether any involved craft overlaps the current flight camera viewport
[[nodiscard]] bool collision_visible(
    const world::Universe &universe,
    const camera::State &camera,
    Viewport viewport,
    std::span<const world::CraftId> craft_ids
);
struct SceneMaterials {
  std::vector<std::shared_ptr<const craft::plugin::SpriteConfig>> sprites;
  std::vector<std::shared_ptr<const craft::plugin::ParticleConfig>> particles;
};

[[nodiscard]] SceneMaterials collect_materials(const world::Universe &universe);
[[nodiscard]] FlightDrawData build_flight(
    const camera::State &camera, const FlightBuildInputs &context
);

struct PointF {
  float x{}, y{};
};
struct TerrainDraw {
  // solid terrain color treated as linear rgb albedo
  Color color;
  std::vector<PointF> vertices;
  // local radial up per vertex in world xy, parallel to vertices
  std::vector<PointF> up_normals;
  // incident sun color per vertex, parallel to vertices, already attenuated
  // through the atmosphere along each surface vertex sun ray
  std::vector<std::array<float, 3>> sun_colors;
  Sunlight sun;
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
  Vec2d center_pixels;
  double radius_meters{};
  double radius_pixels{};
  config::BodyVisualConfig visual;
  Vec2d sun_direction{};
  double surface_angle_rad{};
  float sun_intensity{};
  bool root{};
};
enum class HudAnchor { top_left, bottom_center, bottom_right };
enum class HudControl { velocity_reference, altitude_reference, auto_steer };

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
  std::optional<std::size_t> velocity_reference_text;
  std::optional<std::size_t> altitude_reference_text;
  std::optional<std::size_t> auto_steer_status_text;
};

struct HudControlButton {
  HudControl control;
  Vec2d position;
  Vec2d extent;
};

struct PresentedHudControls {
  world::CraftId craft;
  Viewport logical;
  Viewport drawable;
  UiGrid grid;
  std::optional<HudControlButton> velocity_reference;
  std::optional<HudControlButton> altitude_reference;
  std::optional<HudControlButton> auto_steer;

  [[nodiscard]] std::optional<HudControl> button_at(Vec2d logical_pixels) const;
};

[[nodiscard]] Vec2d hud_text_position(const TextDraw &draw, const UiGrid &grid);
[[nodiscard]] std::optional<PresentedHudControls> layout_hud_controls(
    const HudDrawData &hud, world::CraftId craft, Viewport logical, Viewport drawable
);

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
inline constexpr double flight_virtual_fov_rad = std::numbers::pi / 6;

struct FlightShineSource {
  Vec2d center;
  double radius{};
  Vec2d sun_direction;
  std::array<float, 3> color{};
};

struct FlightLighting {
  // metre positions are relative to the viewport center, in y-up view axes
  Vec2d view_size;
  Vec2d sun_center;
  double sun_radius{};
  Vec2d body_center;
  SunAtmosphere environment;
  FlightShineSource shine;
};

struct FlightDrawData {
  double ut_sec{};
  Viewport viewport{};
  // camera orientation used to frame the star background
  double orientation_rad{};
  PostProcessSettings post_process;
  FlightLighting lighting;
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
