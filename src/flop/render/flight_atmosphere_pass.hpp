#pragma once

#include <memory>
#include <span>

#include <SDL3/SDL_gpu.h>

#include "flop/render/shader/shader.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::view {
struct PlanetDraw;
}

namespace flop::render {
class PipelineCache;
class TextureCache;
namespace shader {
class ShaderRegistry;
}

class FlightAtmospherePass {
public:
  FlightAtmospherePass(
      SDL_GPUDevice *device,
      const shader::ShaderRegistry &shaders,
      shader::ShaderFormat format,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat scene_format,
      SDL_GPUSampler *nearest_sampler
  );
  ~FlightAtmospherePass();
  FlightAtmospherePass(const FlightAtmospherePass &) = delete;
  FlightAtmospherePass &operator=(const FlightAtmospherePass &) = delete;

  void prepare(
      TextureCache &textures, std::span<const view::PlanetDraw> bodies, view::Viewport viewport
  );
  void record(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *scene,
      SDL_GPUTexture *depth,
      std::span<const view::PlanetDraw> bodies,
      view::Viewport viewport
  );

private:
  struct Drawing;
  std::unique_ptr<Drawing> drawing_;
};
} // namespace flop::render
