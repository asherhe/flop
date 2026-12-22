#pragma once

#include <vector>

#include <SDL3/SDL_gpu.h>

#include "flop/render/shader/binding.hpp"
#include "flop/view/background_framing.hpp"

namespace flop::render {

class PipelineCache;
class TextureCache;
namespace shader {
class Shader;
}

// draws the star field into the scene buffer before geometry. The exposure stage
// in post then fades it near bright bodies and reveals it in deep space.
class BackgroundPass {
public:
  BackgroundPass(
      SDL_GPUDevice *device,
      const shader::Shader &background,
      shader::ShaderFormat format,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat scene_format
  );
  BackgroundPass(const BackgroundPass &) = delete;
  BackgroundPass &operator=(const BackgroundPass &) = delete;
  ~BackgroundPass();

  // upload the star texture before acquiring the frame command buffer
  void prepare(TextureCache &textures);
  // draw into the caller's scene render pass, which must already be open
  void record(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      const view::BackgroundFraming &framing
  );

private:
  struct Frame {
    shader::Float4 orientation_scale;
    shader::Float4 extent_brightness;
    shader::Float4 tint;
  };

  SDL_GPUDevice *device_;
  SDL_GPUGraphicsPipeline *pipeline_;
  shader::UniformBuffer<Frame> frame_;
  shader::TextureSlot stars_;
  SDL_GPUSampler *sampler_{};
  SDL_GPUTexture *texture_{};
  std::vector<std::byte> scratch_;
};

} // namespace flop::render
