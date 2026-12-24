#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <vector>
#ifdef FLOP_RENDER_TESTING
#include <cstdint>
#endif
#include "flop/config/asset_path.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/auto_steer.hpp"
#include "flop/view/map_viewport.hpp"

struct SDL_GPUCommandBuffer;
struct SDL_GPUDevice;
struct SDL_GPUSampler;
struct SDL_GPUTexture;
struct SDL_Window;

namespace flop::view {
struct SceneMaterials;
struct FlightDrawData;
struct HudDrawData;
struct MapDrawData;
struct MapViewSnapshot;
struct PostProcessSettings;
struct ResourceTableDraw;
struct UiGrid;
} // namespace flop::view
namespace flop::config {
class AssetResolver;
struct BodyVisualConfig;
struct MaterialOverrideConfig;
} // namespace flop::config
namespace flop::craft::plugin {
struct ParticleConfig;
struct SpriteConfig;
} // namespace flop::craft::plugin

namespace flop::render {
class TextureCache;
class PipelineCache;
class PostProcessor;
class MapPass;
class FlightAtmospherePass;
class UiPass;
class BackgroundPass;
namespace material {
class MaterialRegistry;
enum class DrawKind;
} // namespace material

// owns the GPU device and its claim on the platform window. The platform must
// outlive this object. Construction and presentation report failures by exception.
class Renderer {
public:
  Renderer(
      SDL_Window *window,
      const config::AssetResolver &resolver,
      shader::ShaderRegistry shader_registry
  );
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;
  ~Renderer();

  void prepare_scene(const view::SceneMaterials &materials);
  void present(
      const view::FlightDrawData &frame,
      view::AnnouncementDraw announcement = {},
      std::optional<view::AutoSteerLayout> *presented_auto_steer = nullptr
  );
  [[nodiscard]] std::optional<view::PresentedMap> present_map(
      const view::MapViewSnapshot &frame,
      const view::MapViewport &viewport,
      view::Viewport logical,
      const view::PostProcessSettings &settings,
      std::span<const config::BodyVisualConfig> visuals,
      const view::FlightDrawData *flight,
      const view::HudDrawData &map_hud,
      view::AnnouncementDraw announcement = {},
      std::optional<view::AutoSteerLayout> *presented_auto_steer = nullptr
  );
#ifdef FLOP_RENDER_TESTING
  std::array<std::uint8_t, 4> readback_pixel(
      const view::FlightDrawData &frame, std::array<unsigned, 2> output_extent = {}
  );
  std::vector<std::uint8_t> readback_frame(const view::FlightDrawData &frame);
  std::vector<std::uint8_t> readback_map(
      const view::MapDrawData &map,
      const view::PostProcessSettings &settings,
      std::span<const config::BodyVisualConfig> visuals,
      std::optional<view::MapViewport> region = std::nullopt
  );
  std::array<std::uint16_t, 4> readback_normal(const view::FlightDrawData &frame);
  std::array<std::uint16_t, 4> readback_scene(const view::FlightDrawData &frame);
  std::vector<std::uint16_t> readback_scene_frame(const view::FlightDrawData &frame);
  std::array<std::uint16_t, 4> readback_sanitized(const view::FlightDrawData &frame);
#endif

private:
  void prepare_map(const view::MapDrawData &map, std::span<const config::BodyVisualConfig> visuals);
  UiPass &ui_pass();
  std::optional<view::AutoSteerLayout> record_flight(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *output,
      view::Viewport drawable,
      const view::FlightDrawData &frame,
      view::AnnouncementDraw announcement
  );
  std::optional<view::AutoSteerLayout> record_hud(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *output,
      view::Viewport drawable,
      const view::HudDrawData &hud,
      view::AnnouncementDraw announcement,
      bool layout_current = true,
      const view::ResourceTableDraw *resource_table = nullptr
  );
  struct TerrainPass;
  struct LightingPasses;
  struct FlightTargets;
  struct PreparedMaterial;
  using PreparedMaterialCache = std::map<
      std::weak_ptr<const config::MaterialOverrideConfig>,
      std::unique_ptr<PreparedMaterial>,
      std::owner_less<>>;
  const PreparedMaterial &prepare_sprite(
      const std::shared_ptr<const craft::plugin::SpriteConfig> &visual
  );
  const PreparedMaterial &prepare_particle(
      const std::shared_ptr<const craft::plugin::ParticleConfig> &config
  );
  const PreparedMaterial &prepare_material(
      const std::shared_ptr<const config::MaterialOverrideConfig> &config,
      material::DrawKind draw_kind
  );

  SDL_Window *window_{};
  SDL_GPUDevice *device_{};
  std::unique_ptr<FlightTargets> flight_targets_;
  std::unique_ptr<FlightAtmospherePass> flight_atmosphere_;
  SDL_GPUSampler *sprite_sampler_{};
  SDL_GPUSampler *directional_sampler_{};
  shader::ShaderRegistry shader_registry_;
  shader::ShaderFormat shader_format_{};
  std::unique_ptr<TextureCache> textures_;
  std::unique_ptr<PipelineCache> pipelines_;
  std::unique_ptr<LightingPasses> lighting_passes_;
  std::unique_ptr<TerrainPass> terrain_pass_;
  std::unique_ptr<material::MaterialRegistry> materials_;
  std::unique_ptr<PostProcessor> post_processor_;
  std::unique_ptr<BackgroundPass> background_pass_;
  std::unique_ptr<MapPass> map_pass_;
  std::unique_ptr<UiPass> ui_pass_;
  PreparedMaterialCache sprite_materials_, particle_materials_;
  std::vector<std::byte> uniform_scratch_;
#ifdef FLOP_RENDER_TESTING
  bool capture_{};
  bool capture_full_frame_{};
  bool capture_normal_{};
  bool capture_scene_{};
  bool capture_sanitized_{};
  std::array<unsigned, 2> capture_output_extent_{};
  std::array<std::uint8_t, 4> captured_{};
  std::vector<std::uint8_t> captured_frame_;
  std::vector<std::uint16_t> captured_scene_frame_;
  std::array<std::uint16_t, 4> captured_normal_{};
#endif
};

} // namespace flop::render
