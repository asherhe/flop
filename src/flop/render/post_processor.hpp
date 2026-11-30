#pragma once

#include <array>

#include <SDL3/SDL_gpu.h>

namespace flop::view {
struct PostProcessSettings;
}

namespace flop::render {
class PipelineCache;
class TextureCache;
namespace shader {
class ShaderRegistry;
}

class PostProcessor {
public:
  PostProcessor(
      SDL_GPUDevice *device,
      const shader::ShaderRegistry &shaders,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat output_format,
      SDL_GPUSampler *nearest_sampler
  );
  PostProcessor(const PostProcessor &) = delete;
  PostProcessor &operator=(const PostProcessor &) = delete;
  ~PostProcessor();

  // upload the lookup textures before acquiring the frame command buffer.
  void prepare(TextureCache &textures);
  void record(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *scene,
      SDL_GPUTexture *output,
      Uint32 width,
      Uint32 height,
      const view::PostProcessSettings &settings
  );

#ifdef FLOP_RENDER_TESTING
  [[nodiscard]] SDL_GPUTexture *sanitized_texture() const { return targets_.sanitized; }
#endif

private:
  struct Targets {
    SDL_GPUTexture *sanitized{};
    SDL_GPUTexture *smaa_edges{};
    SDL_GPUTexture *smaa_weights{};
    SDL_GPUTexture *smaa_output{};
    std::array<SDL_GPUTexture *, 6> bloom_down{};
    std::array<SDL_GPUTexture *, 6> bloom_up{};
    unsigned bloom_count{};
    Uint32 width{}, height{};
  };

  void resize(Uint32 width, Uint32 height);
  void release_targets(const Targets &targets) const;

  SDL_GPUDevice *device_;
  SDL_GPUSampler *nearest_sampler_;
  SDL_GPUSampler *linear_sampler_;
  SDL_GPUGraphicsPipeline *composite_pipeline_{};
  SDL_GPUGraphicsPipeline *sanitize_pipeline_{};
  SDL_GPUGraphicsPipeline *bloom_pipeline_{};
  SDL_GPUGraphicsPipeline *smaa_edge_pipeline_{};
  SDL_GPUGraphicsPipeline *smaa_weights_pipeline_{};
  SDL_GPUGraphicsPipeline *smaa_blend_pipeline_{};
  SDL_GPUTexture *smaa_area_{};
  SDL_GPUTexture *smaa_search_{};
  Targets targets_;
};

} // namespace flop::render
