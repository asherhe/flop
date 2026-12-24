#include "flop/render/pipeline_cache.hpp"

#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace flop::render {
namespace {

SDL_GPUBlendFactor blend_factor(material::BlendFactor factor) {
  using enum material::BlendFactor;
  switch (factor) {
  case zero: return SDL_GPU_BLENDFACTOR_ZERO;
  case one: return SDL_GPU_BLENDFACTOR_ONE;
  case src_color: return SDL_GPU_BLENDFACTOR_SRC_COLOR;
  case one_minus_src_color: return SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_COLOR;
  case dest_color: return SDL_GPU_BLENDFACTOR_DST_COLOR;
  case one_minus_dest_color: return SDL_GPU_BLENDFACTOR_ONE_MINUS_DST_COLOR;
  case src_alpha: return SDL_GPU_BLENDFACTOR_SRC_ALPHA;
  case one_minus_src_alpha: return SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
  case dest_alpha: return SDL_GPU_BLENDFACTOR_DST_ALPHA;
  case one_minus_dest_alpha: return SDL_GPU_BLENDFACTOR_ONE_MINUS_DST_ALPHA;
  case src_alpha_saturate: return SDL_GPU_BLENDFACTOR_SRC_ALPHA_SATURATE;
  }
  throw std::invalid_argument("Invalid blend factor");
}

SDL_GPUBlendOp blend_op(material::BlendOp op) {
  using enum material::BlendOp;
  switch (op) {
  case add: return SDL_GPU_BLENDOP_ADD;
  case subtract: return SDL_GPU_BLENDOP_SUBTRACT;
  case reverse_subtract: return SDL_GPU_BLENDOP_REVERSE_SUBTRACT;
  case min: return SDL_GPU_BLENDOP_MIN;
  case max: return SDL_GPU_BLENDOP_MAX;
  }
  throw std::invalid_argument("Invalid blend operation");
}

SDL_GPUShader *create_shader(SDL_GPUDevice *device, const shader::ShaderStage &entry) {
  SDL_GPUShaderCreateInfo info{};
  const bool vertex = entry.stage == shader::Stage::vertex;
  info.stage = vertex ? SDL_GPU_SHADERSTAGE_VERTEX : SDL_GPU_SHADERSTAGE_FRAGMENT;
  info.format = entry.format == shader::ShaderFormat::spirv ? SDL_GPU_SHADERFORMAT_SPIRV
                                                            : SDL_GPU_SHADERFORMAT_DXIL;
  info.entrypoint = entry.entrypoint.data();
  info.code = entry.code;
  info.code_size = entry.size;
  info.num_samplers = entry.samplers;
  info.num_storage_textures = entry.storage_textures;
  info.num_storage_buffers = entry.storage_buffers;
  info.num_uniform_buffers = entry.uniform_buffers;
  auto *shader = SDL_CreateGPUShader(device, &info);
  if (!shader)
    throw std::runtime_error(
        std::string(entry.id) + (vertex ? " vertex shader: " : " fragment shader: ") +
        SDL_GetError()
    );
  return shader;
}

} // namespace

PipelineCache::PipelineCache(SDL_GPUDevice *device, shader::ShaderFormat format) :
    device_(device), format_(format) {}

PipelineCache::~PipelineCache() {
  for (const auto &[key, pipeline] : pipelines_)
    SDL_ReleaseGPUGraphicsPipeline(device_, pipeline);
}

SDL_GPUGraphicsPipeline *PipelineCache::get(
    const shader::Shader &program,
    material::BlendState blend,
    SDL_GPUTextureFormat format,
    VertexLayout layout,
    bool depth,
    Uint32 color_target_count
) {
  const auto &vertex_entry = program.stage(shader::Stage::vertex, format_);
  if (!blend.enabled) blend = {.enabled = false};
  const Key key{vertex_entry.id, blend, format, layout, depth, color_target_count};
  if (const auto existing = pipelines_.find(key); existing != pipelines_.end())
    return existing->second;

  const auto release_shader = [this](SDL_GPUShader *shader) {
    SDL_ReleaseGPUShader(device_, shader);
  };
  std::unique_ptr<SDL_GPUShader, decltype(release_shader)> vertex(
      create_shader(device_, vertex_entry), release_shader
  );
  std::unique_ptr<SDL_GPUShader, decltype(release_shader)> fragment(
      create_shader(device_, program.stage(shader::Stage::fragment, format_)), release_shader
  );
  SDL_GPUColorTargetDescription target{};
  target.format = format;
  if (blend.enabled) {
    target.blend_state.enable_blend = true;
    target.blend_state.src_color_blendfactor = blend_factor(blend.color.src);
    target.blend_state.dst_color_blendfactor = blend_factor(blend.color.dest);
    target.blend_state.color_blend_op = blend_op(blend.color.op);
    target.blend_state.src_alpha_blendfactor = blend_factor(blend.alpha.src);
    target.blend_state.dst_alpha_blendfactor = blend_factor(blend.alpha.dest);
    target.blend_state.alpha_blend_op = blend_op(blend.alpha.op);
  }
  SDL_GPUGraphicsPipelineCreateInfo info{};
  info.vertex_shader = vertex.get();
  info.fragment_shader = fragment.get();
  // Interleaved pixel positions and trajectory attributes.
  const SDL_GPUVertexBufferDescription position_buffer{
      0, 4 * sizeof(float), SDL_GPU_VERTEXINPUTRATE_VERTEX, 0
  };
  const std::array attributes{
      SDL_GPUVertexAttribute{0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, 0},
      SDL_GPUVertexAttribute{1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, 2 * sizeof(float)},
  };
  // terrain vertices carry pixel position, up normal, and incident sun color
  const SDL_GPUVertexBufferDescription terrain_buffer{
      0, 7 * sizeof(float), SDL_GPU_VERTEXINPUTRATE_VERTEX, 0
  };
  const std::array terrain_attributes{
      SDL_GPUVertexAttribute{0, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, 0},
      SDL_GPUVertexAttribute{1, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT2, 2 * sizeof(float)},
      SDL_GPUVertexAttribute{2, 0, SDL_GPU_VERTEXELEMENTFORMAT_FLOAT3, 4 * sizeof(float)},
  };
  if (layout == VertexLayout::trajectory) {
    info.vertex_input_state = {&position_buffer, 1, attributes.data(), attributes.size()};
  } else if (layout == VertexLayout::terrain || layout == VertexLayout::terrain_normal) {
    const auto count = layout == VertexLayout::terrain ? terrain_attributes.size() : 2;
    info.vertex_input_state = {
        &terrain_buffer, 1, terrain_attributes.data(), static_cast<Uint32>(count)
    };
  }
  info.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLESTRIP;
  info.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
  info.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
  info.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
  const std::vector targets(color_target_count, target);
  info.target_info.color_target_descriptions = targets.data();
  info.target_info.num_color_targets = color_target_count;
  if (depth) {
    info.target_info.has_depth_stencil_target = true;
    info.target_info.depth_stencil_format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
    info.depth_stencil_state.enable_depth_test = true;
    info.depth_stencil_state.enable_depth_write = true;
    info.depth_stencil_state.compare_op = SDL_GPU_COMPAREOP_LESS_OR_EQUAL;
  }
  auto *pipeline = SDL_CreateGPUGraphicsPipeline(device_, &info);
  if (!pipeline)
    throw std::runtime_error(std::string(vertex_entry.id) + " pipeline: " + SDL_GetError());
  try {
    pipelines_.emplace(key, pipeline);
  } catch (...) {
    SDL_ReleaseGPUGraphicsPipeline(device_, pipeline);
    throw;
  }
  return pipeline;
}

} // namespace flop::render
