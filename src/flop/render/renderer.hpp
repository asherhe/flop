#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <memory>
#include <vector>
#ifdef FLOP_RENDER_TESTING
#include <cstdint>
#endif
#include "flop/config/asset_path.hpp"
#include "flop/render/shader/registry.hpp"

struct SDL_GPUDevice;
struct SDL_GPUSampler;
struct SDL_GPUTexture;
struct SDL_Window;

namespace flop::view {
struct FrameDrawData;
}
namespace flop::config {
class AssetResolver;
struct MaterialOverrideConfig;
} // namespace flop::config
namespace flop::craft::plugin {
struct ParticleConfig;
struct SpriteConfig;
} // namespace flop::craft::plugin
namespace flop::world {
class Universe;
}

namespace flop::render {
class TextureCache;
class PipelineCache;
class PostProcessor;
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

  void prepare_scene(const world::Universe &universe);
  void present(const view::FrameDrawData &frame);
#ifdef FLOP_RENDER_TESTING
  std::array<std::uint8_t, 4> readback_pixel(
      const view::FrameDrawData &frame, std::array<unsigned, 2> output_extent = {}
  );
  std::array<std::uint16_t, 4> readback_normal(const view::FrameDrawData &frame);
  std::array<std::uint16_t, 4> readback_scene(const view::FrameDrawData &frame);
  std::array<std::uint16_t, 4> readback_sanitized(const view::FrameDrawData &frame);
#endif

private:
  struct LightingPasses;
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
  SDL_GPUTexture *light_texture_{};
  SDL_GPUTexture *normal_texture_{};
  SDL_GPUTexture *scene_texture_{};
  unsigned scene_width_{}, scene_height_{};
  SDL_GPUSampler *sprite_sampler_{};
  shader::ShaderRegistry shader_registry_;
  std::unique_ptr<TextureCache> textures_;
  std::unique_ptr<PipelineCache> pipelines_;
  std::unique_ptr<LightingPasses> lighting_passes_;
  std::unique_ptr<material::MaterialRegistry> materials_;
  std::unique_ptr<PostProcessor> post_processor_;
  PreparedMaterialCache sprite_materials_, particle_materials_;
  std::vector<std::byte> uniform_scratch_;
#ifdef FLOP_RENDER_TESTING
  bool capture_{};
  bool capture_normal_{};
  bool capture_scene_{};
  bool capture_sanitized_{};
  std::array<unsigned, 2> capture_output_extent_{};
  std::array<std::uint8_t, 4> captured_{};
  std::array<std::uint16_t, 4> captured_normal_{};
#endif
};

} // namespace flop::render
