#pragma once

#include <memory>
#include <span>

#include <SDL3/SDL_gpu.h>

#include "flop/render/shader/shader.hpp"

namespace flop::config {
struct BodyVisualConfig;
}

namespace flop::view {
struct MapDiscDraw;
struct MapDrawData;
} // namespace flop::view

namespace flop::render {

class PipelineCache;
class TextureCache;
namespace shader {
class ShaderRegistry;
}

class PlanetPass {
public:
  PlanetPass(
      SDL_GPUDevice *device,
      const shader::ShaderRegistry &shaders,
      shader::ShaderFormat format,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat scene_format,
      SDL_GPUSampler *nearest_sampler
  );
  PlanetPass(const PlanetPass &) = delete;
  PlanetPass &operator=(const PlanetPass &) = delete;
  ~PlanetPass();

  void prepare(
      TextureCache &textures,
      const view::MapDrawData &map,
      std::span<const config::BodyVisualConfig> visuals
  );
  [[nodiscard]] bool can_draw(const view::MapDiscDraw &body) const;
  enum class Layer { all, surface, atmosphere };
  void record(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *scene,
      const view::MapDrawData &map,
      Layer layer = Layer::all,
      SDL_GPUTexture *depth = nullptr
  );

private:
  struct Drawing;
  std::unique_ptr<Drawing> drawing_;
};

} // namespace flop::render
