#pragma once

#include <map>
#include <string_view>
#include <tuple>

#include <SDL3/SDL_gpu.h>

#include "flop/render/material/blend_state.hpp"
#include "flop/render/shader/shader.hpp"

namespace flop::render {

class PipelineCache {
public:
  enum class VertexLayout { procedural, trajectory, terrain, terrain_normal };

  PipelineCache(SDL_GPUDevice *device, shader::ShaderFormat format);
  PipelineCache(const PipelineCache &) = delete;
  PipelineCache &operator=(const PipelineCache &) = delete;
  ~PipelineCache();

  [[nodiscard]] SDL_GPUGraphicsPipeline *get(
      const shader::Shader &shader,
      material::BlendState blend,
      SDL_GPUTextureFormat target,
      VertexLayout layout = VertexLayout::procedural,
      bool depth = false,
      Uint32 color_target_count = 1
  );

private:
  // Shader format and all other fixed pipeline state are constant per cache.
  using Key = std::tuple<
      std::string_view,
      material::BlendState,
      SDL_GPUTextureFormat,
      VertexLayout,
      bool,
      Uint32>;
  SDL_GPUDevice *device_;
  shader::ShaderFormat format_;
  std::map<Key, SDL_GPUGraphicsPipeline *> pipelines_;
};

} // namespace flop::render
