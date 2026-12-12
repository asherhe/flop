#pragma once

#include <span>
#include <vector>

#include <SDL3/SDL_gpu.h>

#include "flop/render/shader/binding.hpp"
#include "flop/view/ui_grid.hpp"

namespace flop::view {
struct AnnouncementDraw;
}

namespace flop::view::font7x9 {
struct Layout;
}

namespace flop::render {

class PipelineCache;

struct UiSprite {
  SDL_GPUTexture *texture;
  shader::Float4 bounds;
  shader::Float4 uv_rect;
  shader::Float4 tint;
  shader::Float4 rotation_axes{1, 0, 0, 1};
  float white_opacity{1.0f};
};

void append_text_sprites(
    std::vector<UiSprite> &sprites,
    SDL_GPUTexture *font,
    const view::font7x9::Layout &layout,
    Vec2d origin,
    view::Viewport extent,
    shader::Float4 tint = {1, 1, 1, 1},
    SDL_GPUTexture *symbols = nullptr
);

void append_announcement_sprites(
    std::vector<UiSprite> &sprites,
    SDL_GPUTexture *font,
    view::Viewport extent,
    view::AnnouncementDraw announcement
);

class UiPass {
public:
  UiPass(
      SDL_GPUDevice *device,
      const shader::Shader &sprite,
      shader::ShaderFormat format,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat output_format,
      SDL_GPUSampler *nearest_sampler
  );
  UiPass(const UiPass &) = delete;
  UiPass &operator=(const UiPass &) = delete;
  ~UiPass();

  void rasterize(
      SDL_GPUCommandBuffer *commands,
      const view::UiGrid &grid,
      view::Viewport drawable,
      std::span<const UiSprite> sprites
  );
  // Blend the rasterized grid into the loaded output using the caller's scissor.
  void composite(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      const view::UiGrid &grid,
      view::Viewport drawable
  );

private:
  void resize(view::Viewport extent);

  SDL_GPUDevice *device_;
  SDL_GPUSampler *sampler_;
  SDL_GPUGraphicsPipeline *sprites_;
  SDL_GPUGraphicsPipeline *composite_;
  shader::UniformBuffer<shader::CameraUniforms> camera_;
  shader::UniformBuffer<UiSprite> sprite_;
  shader::TextureSlot atlas_;
  SDL_GPUTexture *target_{};
  view::Viewport extent_{};
  std::vector<std::byte> scratch_;
};

} // namespace flop::render
