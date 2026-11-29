#include "flop/render/renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/render/material_recipe.hpp"
#include "flop/render/shaders/shader_embed.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/view/frame.hpp"

#include "SDL3/SDL_gpu.h"
#include "smaa_lookup.hpp"

namespace flop::render {
namespace {
struct alignas(16) SpriteGeometry {
  float origin_x, origin_y, viewport_width, viewport_height;
  float x_axis_x, x_axis_y, y_axis_x, y_axis_y;
};
static_assert(sizeof(SpriteGeometry) == 8 * sizeof(float));
static_assert(offsetof(SpriteGeometry, x_axis_x) == 4 * sizeof(float));

struct NormalGeometry {
  SpriteGeometry quad;
  std::array<float, 4> rotation;
};
static_assert(offsetof(NormalGeometry, rotation) == 8 * sizeof(float));
static_assert(sizeof(NormalGeometry) == 12 * sizeof(float));

SpriteGeometry pack_sprite_geometry(
    const view::SpriteDraw &sprite, const view::CameraState &camera
) {
  const auto &corners = sprite.corners_pixels;
  return {
      corners[0].x,
      corners[0].y,
      static_cast<float>(camera.viewport_width),
      static_cast<float>(camera.viewport_height),
      corners[1].x - corners[0].x,
      corners[1].y - corners[0].y,
      corners[3].x - corners[0].x,
      corners[3].y - corners[0].y
  };
}

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

SDL_GPUGraphicsPipeline *create_pipeline(
    SDL_GPUDevice *device,
    SDL_Window *window,
    const shaders::Shader &shader,
    bool blend,
    CraftSpriteBindings *bindings = nullptr,
    const MaterialRecipe *recipe = nullptr,
    CraftLitSpriteBindings *lit_bindings = nullptr,
    SDL_GPUTextureFormat target_format = SDL_GPU_TEXTUREFORMAT_INVALID,
    bool additive = false
) {
  const auto formats = SDL_GetGPUShaderFormats(device);
  const bool spirv = (formats & SDL_GPU_SHADERFORMAT_SPIRV) != 0;
  const bool dxil = (formats & SDL_GPU_SHADERFORMAT_DXIL) != 0;
  if (!spirv && !dxil) {
    throw std::runtime_error(
        "no packaged shader format supported by the GPU device"
    );
  }
  const auto format = spirv ? shaders::ShaderFormat::spirv : shaders::ShaderFormat::dxil;
  const auto &vertex_entry = shader.stage(shaders::Stage::vertex, format);
  const auto &fragment_entry = shader.stage(shaders::Stage::fragment, format);
  const std::string id{vertex_entry.id};
  if (bindings)
    *bindings = resolve_craft_sprite_bindings(*recipe, vertex_entry, fragment_entry);
  if (lit_bindings)
    *lit_bindings = resolve_craft_lit_sprite_bindings(*recipe, vertex_entry, fragment_entry);
  SDL_GPUShaderCreateInfo info{};
  info.format = spirv ? SDL_GPU_SHADERFORMAT_SPIRV : SDL_GPU_SHADERFORMAT_DXIL;
  info.stage = SDL_GPU_SHADERSTAGE_VERTEX;
  info.entrypoint = vertex_entry.entrypoint.data();
  info.code = vertex_entry.code;
  info.code_size = vertex_entry.size;
  info.num_samplers = vertex_entry.samplers;
  info.num_storage_textures = vertex_entry.storage_textures;
  info.num_storage_buffers = vertex_entry.storage_buffers;
  info.num_uniform_buffers = vertex_entry.uniform_buffers;
  SDL_GPUShader *vertex = SDL_CreateGPUShader(device, &info);
  if (!vertex)
    throw std::runtime_error(std::string(id) + " vertex shader: " + SDL_GetError());
  info.stage = SDL_GPU_SHADERSTAGE_FRAGMENT;
  info.entrypoint = fragment_entry.entrypoint.data();
  info.code = fragment_entry.code;
  info.code_size = fragment_entry.size;
  info.num_samplers = fragment_entry.samplers;
  info.num_storage_textures = fragment_entry.storage_textures;
  info.num_storage_buffers = fragment_entry.storage_buffers;
  info.num_uniform_buffers = fragment_entry.uniform_buffers;
  SDL_GPUShader *fragment = SDL_CreateGPUShader(device, &info);
  if (!fragment) {
    const auto error = std::runtime_error(std::string(id) + " fragment shader: " + SDL_GetError());
    SDL_ReleaseGPUShader(device, vertex);
    throw error;
  }
  SDL_GPUColorTargetDescription target{};
  target.format = target_format == SDL_GPU_TEXTUREFORMAT_INVALID
                      ? SDL_GetGPUSwapchainTextureFormat(device, window)
                      : target_format;
  if (additive) {
    target.blend_state.enable_blend = true;
    target.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    target.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    target.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    target.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    target.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    target.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
  } else if (blend) {
    target.blend_state.enable_blend = true;
    target.blend_state.src_color_blendfactor = SDL_GPU_BLENDFACTOR_SRC_ALPHA;
    target.blend_state.dst_color_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    target.blend_state.color_blend_op = SDL_GPU_BLENDOP_ADD;
    target.blend_state.src_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE;
    target.blend_state.dst_alpha_blendfactor = SDL_GPU_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
    target.blend_state.alpha_blend_op = SDL_GPU_BLENDOP_ADD;
  }
  SDL_GPUGraphicsPipelineCreateInfo pipeline_info{};
  pipeline_info.vertex_shader = vertex;
  pipeline_info.fragment_shader = fragment;
  pipeline_info.primitive_type = SDL_GPU_PRIMITIVETYPE_TRIANGLESTRIP;
  pipeline_info.rasterizer_state.fill_mode = SDL_GPU_FILLMODE_FILL;
  pipeline_info.rasterizer_state.cull_mode = SDL_GPU_CULLMODE_NONE;
  pipeline_info.multisample_state.sample_count = SDL_GPU_SAMPLECOUNT_1;
  pipeline_info.target_info.color_target_descriptions = &target;
  pipeline_info.target_info.num_color_targets = 1;
  SDL_GPUGraphicsPipeline *pipeline = SDL_CreateGPUGraphicsPipeline(device, &pipeline_info);
  const auto error = pipeline
                         ? std::runtime_error("")
                         : std::runtime_error(std::string(id) + " pipeline: " + SDL_GetError());
  SDL_ReleaseGPUShader(device, fragment);
  SDL_ReleaseGPUShader(device, vertex);
  if (!pipeline)
    throw error;
  return pipeline;
}
} // namespace

Renderer::Renderer(
    SDL_Window *window, const config::AssetResolver &resolver, shaders::ShaderRegistry shader_registry
) : window_(window), resolver_(resolver), shader_registry_(std::move(shader_registry)) {
  SDL_GPUShaderFormat formats = SDL_GPU_SHADERFORMAT_INVALID;
  const auto &craft_shader = shader_registry_.find(craft_sprite_recipe.shader);
  const auto has_stages = [&](shaders::ShaderFormat format) {
    try {
      craft_shader.stage(shaders::Stage::vertex, format);
      craft_shader.stage(shaders::Stage::fragment, format);
      return true;
    } catch (const std::out_of_range &) {
      return false;
    }
  };
  if (has_stages(shaders::ShaderFormat::spirv))
    formats |= SDL_GPU_SHADERFORMAT_SPIRV;
  if (has_stages(shaders::ShaderFormat::dxil))
    formats |= SDL_GPU_SHADERFORMAT_DXIL;
  if (formats == SDL_GPU_SHADERFORMAT_INVALID) {
    throw std::runtime_error(
        "shader:craft/sprite: no complete packaged shader format; rebuild with shader reflection "
        "enabled"
    );
  }
  device_ = SDL_CreateGPUDevice(formats, true, nullptr);
  if (!device_) {
    throw failure("SDL_CreateGPUDevice");
  }
  if (!SDL_ClaimWindowForGPUDevice(device_, window_)) {
    const auto error = failure("SDL_ClaimWindowForGPUDevice");
    SDL_DestroyGPUDevice(device_);
    device_ = nullptr;
    throw error;
  }
  SDL_Log("GPU backend: %s", SDL_GetGPUDeviceDriver(device_));
  const auto device_properties = SDL_GetGPUDeviceProperties(device_);
  SDL_Log(
      "GPU device: %s; driver: %s",
      SDL_GetStringProperty(device_properties, SDL_PROP_GPU_DEVICE_NAME_STRING, "unknown"),
      SDL_GetStringProperty(device_properties, SDL_PROP_GPU_DEVICE_DRIVER_VERSION_STRING, "unknown")
  );
  try {
    // Sampled sRGB textures yield linear RGB. An sRGB swapchain encodes the
    // blended linear result for display; SDL's default SDR swapchain does not.
    if (!SDL_SetGPUSwapchainParameters(
            device_, window_, SDL_GPU_SWAPCHAINCOMPOSITION_SDR_LINEAR, SDL_GPU_PRESENTMODE_VSYNC
        )) {
      throw failure("SDL_SetGPUSwapchainParameters (linear SDR)");
    }
    particle_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:particle"),
        true,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    post_composite_pipeline_ = create_pipeline(device_, window_, shader_registry_.find("shader:post/composite"), false);
    sanitize_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:post/sanitize"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    bloom_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:post/bloom"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    smaa_edge_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:post/smaa/edge"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    smaa_weights_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:post/smaa/weights"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    smaa_blend_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:post/smaa/blend"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    point_light_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:point_light"),
        false,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT,
        true
    );
    normal_pipeline_ = create_pipeline(
        device_,
        window_,
        shader_registry_.find("shader:craft/normal"),
        true,
        nullptr,
        nullptr,
        nullptr,
        SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
    );
    {
      const auto loaded_recipe = load_craft_sprite_recipe(resolver);
      if (loaded_recipe.shader != craft_sprite_recipe.shader)
        throw std::runtime_error("assets/shared/shaders/craft/sprite.yaml: unexpected shader ID");
      const auto recipe = loaded_recipe.view();
      try {
        craft_pipeline_ = create_pipeline(
            device_,
            window_,
            shader_registry_.find(loaded_recipe.shader),
            true,
            &craft_bindings_,
            &recipe,
            nullptr,
            SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
        );
      } catch (const std::exception &error) {
        throw std::runtime_error(
            std::string("assets/shared/shaders/craft/sprite.yaml: ") + error.what()
        );
      }
      SDL_GPUSamplerCreateInfo sampler{};
      sampler.min_filter = SDL_GPU_FILTER_NEAREST;
      sampler.mag_filter = SDL_GPU_FILTER_NEAREST;
      sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
      sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
      sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
      sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
      sprite_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
      if (!sprite_sampler_)
        throw failure("SDL_CreateGPUSampler");
      sampler.min_filter = SDL_GPU_FILTER_LINEAR;
      sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
      post_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
      if (!post_sampler_)
        throw failure("SDL_CreateGPUSampler (post)");
    }
    textures_ = std::make_unique<TextureCache>(device_, resolver);
  } catch (...) {
    if (smaa_edge_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_edge_pipeline_);
    if (smaa_weights_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_weights_pipeline_);
    if (smaa_blend_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_blend_pipeline_);
    if (post_sampler_)
      SDL_ReleaseGPUSampler(device_, post_sampler_);
    if (bloom_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, bloom_pipeline_);
    if (sanitize_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, sanitize_pipeline_);
    if (post_composite_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, post_composite_pipeline_);
    if (normal_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, normal_pipeline_);
    if (sprite_sampler_)
      SDL_ReleaseGPUSampler(device_, sprite_sampler_);
    if (craft_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, craft_pipeline_);
    if (particle_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, particle_pipeline_);
    if (point_light_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, point_light_pipeline_);
    if (lit_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, lit_pipeline_);
    SDL_ReleaseWindowFromGPUDevice(device_, window_);
    SDL_DestroyGPUDevice(device_);
    device_ = nullptr;
    throw;
  }
}

Renderer::~Renderer() {
  if (device_) {
    SDL_WaitForGPUIdle(device_);
    textures_.reset();
    if (light_texture_)
      SDL_ReleaseGPUTexture(device_, light_texture_);
    if (normal_texture_)
      SDL_ReleaseGPUTexture(device_, normal_texture_);
    if (scene_texture_)
      SDL_ReleaseGPUTexture(device_, scene_texture_);
    if (sanitized_texture_)
      SDL_ReleaseGPUTexture(device_, sanitized_texture_);
    if (smaa_edges_)
      SDL_ReleaseGPUTexture(device_, smaa_edges_);
    if (smaa_weights_)
      SDL_ReleaseGPUTexture(device_, smaa_weights_);
    if (smaa_output_)
      SDL_ReleaseGPUTexture(device_, smaa_output_);
    if (smaa_edge_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_edge_pipeline_);
    if (smaa_weights_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_weights_pipeline_);
    if (smaa_blend_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, smaa_blend_pipeline_);
    for (auto *texture : bloom_down_)
      if (texture)
        SDL_ReleaseGPUTexture(device_, texture);
    for (auto *texture : bloom_up_)
      if (texture)
        SDL_ReleaseGPUTexture(device_, texture);
    if (post_sampler_)
      SDL_ReleaseGPUSampler(device_, post_sampler_);
    if (bloom_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, bloom_pipeline_);
    if (sanitize_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, sanitize_pipeline_);
    if (post_composite_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, post_composite_pipeline_);
    if (normal_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, normal_pipeline_);
    if (sprite_sampler_)
      SDL_ReleaseGPUSampler(device_, sprite_sampler_);
    if (craft_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, craft_pipeline_);
    if (particle_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, particle_pipeline_);
    if (point_light_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, point_light_pipeline_);
    if (lit_pipeline_)
      SDL_ReleaseGPUGraphicsPipeline(device_, lit_pipeline_);
    SDL_ReleaseWindowFromGPUDevice(device_, window_);
    SDL_DestroyGPUDevice(device_);
  }
}

void Renderer::present(const view::FrameDrawData &frame) {
  auto *smaa_area = textures_->get_embedded("smaa area", smaa::area, sizeof(smaa::area));
  auto *smaa_search = textures_->get_embedded("smaa search", smaa::search, sizeof(smaa::search));
  struct SpriteTextures {
    SDL_GPUTexture *albedo{}, *normal{}, *emission{};
    bool lit{};
  };
  std::vector<SpriteTextures> sprite_textures;
  sprite_textures.reserve(frame.sprites.size());
  for (const auto &sprite : frame.sprites) {
    const auto &material = sprite.visual.material;
    const bool lit = material.shader == "shader:craft/lit_sprite";
    if (!lit && material.shader != craft_sprite_recipe.shader)
      throw std::runtime_error("unsupported sprite shader '" + sprite.visual.material.shader + "'");
    if (lit && !lit_pipeline_) {
      const auto loaded = load_craft_lit_sprite_recipe(resolver_);
      const auto recipe = loaded.view();
      lit_pipeline_ = create_pipeline(
          device_,
          window_,
          shader_registry_.find("shader:craft/lit_sprite"),
          true,
          nullptr,
          &recipe,
          &lit_bindings_,
          SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT
      );
    }
    SpriteTextures maps{};
    maps.lit = lit;
    try {
      maps.albedo = textures_->get(sprite.visual.sprite, TextureColorSpace::srgb);
    } catch (const std::exception &error) {
      const auto &source = sprite.visual.sprite_source;
      throw std::runtime_error(source.address + ": " + source.key + ": " + error.what());
    }
    if (lit) {
      const auto load_map = [&](const std::string &path,
                                const auto &source,
                                TextureColorSpace space,
                                DefaultTexture fallback) {
        try {
          return path.empty() ? textures_->get_default(fallback) : textures_->get(path, space);
        } catch (const std::exception &error) {
          throw std::runtime_error(source.address + ": " + source.key + ": " + error.what());
        }
      };
      maps.normal = load_map(
          material.normal_map,
          material.normal_map_source,
          TextureColorSpace::linear,
          DefaultTexture::flat_normal
      );
      maps.emission = load_map(
          material.emission_map,
          material.emission_map_source,
          TextureColorSpace::srgb,
          DefaultTexture::transparent
      );
    }
    sprite_textures.push_back(maps);
  }
  SDL_GPUCommandBuffer *commands = SDL_AcquireGPUCommandBuffer(device_);
  if (!commands) {
    throw failure("SDL_AcquireGPUCommandBuffer");
  }
  SDL_GPUTexture *swapchain = nullptr;
  Uint32 width = 0, height = 0;
  if (!SDL_WaitAndAcquireGPUSwapchainTexture(commands, window_, &swapchain, &width, &height)) {
    const auto error = failure("SDL_WaitAndAcquireGPUSwapchainTexture");
    SDL_CancelGPUCommandBuffer(commands);
    throw error;
  }
#ifdef FLOP_RENDER_TESTING
  SDL_GPUTexture *capture_texture = nullptr;
  SDL_GPUTransferBuffer *download = nullptr;
  if (capture_) {
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = SDL_GetGPUSwapchainTextureFormat(device_, window_);
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET;
    width = static_cast<Uint32>(std::max(1, frame.camera.viewport_width));
    height = static_cast<Uint32>(std::max(1, frame.camera.viewport_height));
    info.width = width;
    info.height = height;
    info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    capture_texture = SDL_CreateGPUTexture(device_, &info);
    if (!capture_texture) {
      SDL_SubmitGPUCommandBuffer(commands);
      throw failure("create capture texture");
    }
    SDL_GPUTransferBufferCreateInfo transfer{};
    transfer.usage = SDL_GPU_TRANSFERBUFFERUSAGE_DOWNLOAD;
    transfer.size = (capture_normal_ || capture_scene_ || capture_sanitized_) ? 8 : 4;
    download = SDL_CreateGPUTransferBuffer(device_, &transfer);
    if (!download) {
      SDL_ReleaseGPUTexture(device_, capture_texture);
      SDL_SubmitGPUCommandBuffer(commands);
      throw failure("create capture buffer");
    }
    swapchain = capture_texture;
  }
#endif
  if (swapchain) {
    if (!light_texture_ || width != light_width_ || height != light_height_) {
      SDL_GPUTextureCreateInfo info{};
      info.type = SDL_GPU_TEXTURETYPE_2D;
      info.format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
      info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
      info.width = width;
      info.height = height;
      info.layer_count_or_depth = info.num_levels = 1;
      info.sample_count = SDL_GPU_SAMPLECOUNT_1;
      auto *replacement = SDL_CreateGPUTexture(device_, &info);
      if (!replacement) {
        const auto error = failure("create light texture");
        SDL_SubmitGPUCommandBuffer(commands);
        throw error;
      }
      auto *normal_replacement = SDL_CreateGPUTexture(device_, &info);
      if (!normal_replacement) {
        const auto error = failure("create normal texture");
        SDL_ReleaseGPUTexture(device_, replacement);
        SDL_SubmitGPUCommandBuffer(commands);
        throw error;
      }
      auto *scene_replacement = SDL_CreateGPUTexture(device_, &info);
      if (!scene_replacement) {
        const auto error = failure("create scene texture");
        SDL_ReleaseGPUTexture(device_, normal_replacement);
        SDL_ReleaseGPUTexture(device_, replacement);
        SDL_SubmitGPUCommandBuffer(commands);
        throw error;
      }
      auto *sanitized_replacement = SDL_CreateGPUTexture(device_, &info);
      if (!sanitized_replacement) {
        const auto error = failure("create sanitized texture");
        SDL_ReleaseGPUTexture(device_, scene_replacement);
        SDL_ReleaseGPUTexture(device_, normal_replacement);
        SDL_ReleaseGPUTexture(device_, replacement);
        SDL_SubmitGPUCommandBuffer(commands);
        throw error;
      }
      if (light_texture_)
        SDL_ReleaseGPUTexture(device_, light_texture_);
      if (normal_texture_)
        SDL_ReleaseGPUTexture(device_, normal_texture_);
      if (scene_texture_)
        SDL_ReleaseGPUTexture(device_, scene_texture_);
      if (sanitized_texture_)
        SDL_ReleaseGPUTexture(device_, sanitized_texture_);
      light_texture_ = replacement;
      normal_texture_ = normal_replacement;
      scene_texture_ = scene_replacement;
      sanitized_texture_ = sanitized_replacement;
      for (auto **texture : {&smaa_edges_, &smaa_weights_, &smaa_output_}) {
        if (*texture)
          SDL_ReleaseGPUTexture(device_, *texture);
        *texture = SDL_CreateGPUTexture(device_, &info);
        if (!*texture) {
          const auto error = failure("create SMAA texture");
          SDL_SubmitGPUCommandBuffer(commands);
          throw error;
        }
      }
      for (auto *&texture : bloom_down_) {
        if (texture)
          SDL_ReleaseGPUTexture(device_, texture);
        texture = nullptr;
      }
      for (auto *&texture : bloom_up_) {
        if (texture)
          SDL_ReleaseGPUTexture(device_, texture);
        texture = nullptr;
      }
      unsigned max_dimension = std::max(width >> 1, height >> 1);
      bloom_count_ = 1;
      while (max_dimension > 4 && bloom_count_ < bloom_down_.size()) {
        max_dimension >>= 1;
        ++bloom_count_;
      }
      info.width = std::max(1u, width >> 1);
      info.height = std::max(1u, height >> 1);
      for (unsigned i = 0; i < bloom_count_; ++i) {
        bloom_down_[i] = SDL_CreateGPUTexture(device_, &info);
        bloom_up_[i] = SDL_CreateGPUTexture(device_, &info);
        if (!bloom_down_[i] || !bloom_up_[i]) {
          const auto error = failure("create bloom texture");
          SDL_SubmitGPUCommandBuffer(commands);
          throw error;
        }
        info.width = std::max(1u, info.width >> 1);
        info.height = std::max(1u, info.height >> 1);
      }
      light_width_ = width;
      light_height_ = height;
    }
    SDL_GPUColorTargetInfo normal_target{};
    normal_target.texture = normal_texture_;
    normal_target.clear_color = SDL_FColor{0.5f, 0.5f, 1.0f, 1.0f};
    normal_target.load_op = SDL_GPU_LOADOP_CLEAR;
    normal_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *normal_pass = SDL_BeginGPURenderPass(commands, &normal_target, 1, nullptr);
    if (!normal_pass) {
      const auto error = failure("begin normal render pass");
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    SDL_BindGPUGraphicsPipeline(normal_pass, normal_pipeline_);
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &maps = sprite_textures[i];
        if (!maps.lit)
          continue;
        const auto &sprite = frame.sprites[i];
        const NormalGeometry geometry{
            pack_sprite_geometry(sprite, frame.camera),
            {static_cast<float>(std::cos(sprite.angle_rad)),
             static_cast<float>(std::sin(sprite.angle_rad)),
             0,
             0}
        };
        SDL_PushGPUVertexUniformData(commands, 0, &geometry, sizeof(geometry));
        SDL_GPUTextureSamplerBinding bindings[]{
            {maps.albedo, sprite_sampler_}, {maps.normal, sprite_sampler_}
        };
        SDL_BindGPUFragmentSamplers(normal_pass, 0, bindings, 2);
        SDL_DrawGPUPrimitives(normal_pass, 4, 1, 0, 0);
      }
    }
    SDL_EndGPURenderPass(normal_pass);
    SDL_GPUColorTargetInfo light_target{};
    light_target.texture = light_texture_;
    light_target.clear_color = SDL_FColor{0, 0, 0, 0};
    light_target.load_op = SDL_GPU_LOADOP_CLEAR;
    light_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *light_pass = SDL_BeginGPURenderPass(commands, &light_target, 1, nullptr);
    if (!light_pass) {
      const auto error = failure("begin light render pass");
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    SDL_BindGPUGraphicsPipeline(light_pass, point_light_pipeline_);
    SDL_GPUTextureSamplerBinding normal_binding{normal_texture_, sprite_sampler_};
    SDL_BindGPUFragmentSamplers(light_pass, 0, &normal_binding, 1);
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      for (const auto &light : frame.lights) {
        if (!(light.outer_radius_pixels > 0.0f))
          continue;
        struct LightGeometry {
          std::array<float, 4> center_radii, viewport_falloff, color;
        };
        const LightGeometry geometry{
            {light.center_pixels.x,
             light.center_pixels.y,
             light.inner_radius_pixels,
             light.outer_radius_pixels},
            {static_cast<float>(width),
             static_cast<float>(height),
             light.falloff,
             light.z_offset_pixels},
            {light.color[0], light.color[1], light.color[2], 0}
        };
        SDL_PushGPUVertexUniformData(commands, 0, &geometry, sizeof(geometry));
        SDL_DrawGPUPrimitives(light_pass, 4, 1, 0, 0);
      }
    }
    SDL_EndGPURenderPass(light_pass);
    SDL_GPUColorTargetInfo target{};
    target.texture = scene_texture_;
    target.clear_color = SDL_FColor{0.0f, 0.0f, 0.0f, 1.0f};
    target.load_op = SDL_GPU_LOADOP_CLEAR;
    target.store_op = SDL_GPU_STOREOP_STORE;
    SDL_GPURenderPass *pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!pass) {
      const auto error = failure("SDL_BeginGPURenderPass");
      // SDL requires submission once a swapchain texture has been acquired.
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      SDL_BindGPUGraphicsPipeline(pass, particle_pipeline_);
      for (const auto &particle : frame.particles) {
        struct ParticleGeometry {
          std::array<float, 4> origin_viewport, xy_axis, color;
        };
        const float size = particle.size_pixels;
        const float c = std::cos(particle.angle_rad) * size;
        const float s = std::sin(particle.angle_rad) * size;
        const ParticleGeometry geometry{
            {particle.center_pixels.x - 0.5f * (c + s),
             particle.center_pixels.y - 0.5f * (c - s),
             static_cast<float>(frame.camera.viewport_width),
             static_cast<float>(frame.camera.viewport_height)},
            {c, -s, s, c},
            particle.color
        };
        SDL_PushGPUVertexUniformData(commands, 0, &geometry, sizeof(geometry));
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &maps = sprite_textures[i];
        SDL_BindGPUGraphicsPipeline(pass, maps.lit ? lit_pipeline_ : craft_pipeline_);
        const auto geometry = pack_sprite_geometry(frame.sprites[i], frame.camera);
        const auto &bindings = maps.lit ? lit_bindings_.geometry : craft_bindings_;
        SDL_PushGPUVertexUniformData(commands, bindings.uniform_slot, &geometry, sizeof(geometry));
        SDL_GPUTextureSamplerBinding binding{maps.albedo, sprite_sampler_};
        SDL_BindGPUFragmentSamplers(pass, bindings.texture_slot, &binding, 1);
        if (maps.lit) {
          SDL_GPUTextureSamplerBinding normal{maps.normal, sprite_sampler_};
          SDL_GPUTextureSamplerBinding emission{maps.emission, sprite_sampler_};
          SDL_GPUTextureSamplerBinding local_light{light_texture_, sprite_sampler_};
          SDL_BindGPUFragmentSamplers(pass, lit_bindings_.normal_slot, &normal, 1);
          SDL_BindGPUFragmentSamplers(pass, lit_bindings_.emission_slot, &emission, 1);
          SDL_BindGPUFragmentSamplers(pass, lit_bindings_.local_light_slot, &local_light, 1);
          const auto &sun = frame.sprites[i].sun;
          struct Lighting {
            std::array<float, 4> direction, color, shine_direction, shine_color;
          };
          const auto &shine = frame.sprites[i].planet_shine;
          const Lighting light{sun.direction, sun.color, shine.direction_and_spread, shine.color};
          SDL_PushGPUFragmentUniformData(
              commands, lit_bindings_.light_uniform_slot, &light, sizeof(light)
          );
        }
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
    }
    SDL_EndGPURenderPass(pass);
    target.texture = sanitized_texture_;
    target.load_op = SDL_GPU_LOADOP_DONT_CARE;
    auto *sanitize_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!sanitize_pass) {
      const auto error = failure("begin sanitize render pass");
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    SDL_BindGPUGraphicsPipeline(sanitize_pass, sanitize_pipeline_);
    SDL_GPUTextureSamplerBinding scene_binding{scene_texture_, sprite_sampler_};
    SDL_BindGPUFragmentSamplers(sanitize_pass, 0, &scene_binding, 1);
    SDL_DrawGPUPrimitives(sanitize_pass, 3, 1, 0, 0);
    SDL_EndGPURenderPass(sanitize_pass);
    const std::array<float, 4> metrics{1.0f / width, 1.0f / height, float(width), float(height)};
    const auto smaa_pass = [&](SDL_GPUTexture *output,
                               SDL_GPUGraphicsPipeline *pipeline,
                               SDL_GPUTextureSamplerBinding *bindings,
                               unsigned count) {
      SDL_GPUColorTargetInfo smaa_target{};
      smaa_target.texture = output;
      smaa_target.load_op = SDL_GPU_LOADOP_CLEAR;
      smaa_target.store_op = SDL_GPU_STOREOP_STORE;
      auto *pass = SDL_BeginGPURenderPass(commands, &smaa_target, 1, nullptr);
      if (!pass)
        return false;
      SDL_BindGPUGraphicsPipeline(pass, pipeline);
      SDL_BindGPUFragmentSamplers(pass, 0, bindings, count);
      SDL_PushGPUFragmentUniformData(commands, 0, metrics.data(), sizeof(metrics));
      SDL_DrawGPUPrimitives(pass, 3, 1, 0, 0);
      SDL_EndGPURenderPass(pass);
      return true;
    };
    SDL_GPUTexture *post_source = sanitized_texture_;
    if (frame.post_process.antialiasing) {
      SDL_GPUTextureSamplerBinding edge_inputs[]{{sanitized_texture_, sprite_sampler_}};
      SDL_GPUTextureSamplerBinding weights_inputs[]{
          {smaa_edges_, post_sampler_}, {smaa_area, post_sampler_}, {smaa_search, post_sampler_}
      };
      SDL_GPUTextureSamplerBinding blend_inputs[]{
          {sanitized_texture_, post_sampler_}, {smaa_weights_, post_sampler_}
      };
      if (!smaa_pass(smaa_edges_, smaa_edge_pipeline_, edge_inputs, 1) ||
          !smaa_pass(smaa_weights_, smaa_weights_pipeline_, weights_inputs, 3) ||
          !smaa_pass(smaa_output_, smaa_blend_pipeline_, blend_inputs, 2)) {
        const auto error = failure("begin SMAA render pass");
        SDL_SubmitGPUCommandBuffer(commands);
        throw error;
      }
      post_source = smaa_output_;
    }
    const float threshold = 0.87f; // linear scene brightness
    const auto bloom_pass = [&](SDL_GPUTexture *output,
                                SDL_GPUTexture *source,
                                SDL_GPUTexture *low,
                                float mode) {
      SDL_GPUColorTargetInfo bloom_target{};
      bloom_target.texture = output;
      bloom_target.load_op = SDL_GPU_LOADOP_DONT_CARE;
      bloom_target.store_op = SDL_GPU_STOREOP_STORE;
      auto *bloom = SDL_BeginGPURenderPass(commands, &bloom_target, 1, nullptr);
      if (!bloom)
        return false;
      SDL_BindGPUGraphicsPipeline(bloom, bloom_pipeline_);
      SDL_GPUTextureSamplerBinding inputs[]{{source, post_sampler_}, {low, post_sampler_}};
      SDL_BindGPUFragmentSamplers(bloom, 0, inputs, 2);
      const std::array<float, 4> params{mode, threshold, threshold * 0.5f, 0.05f + 0.9f * 0.41f};
      SDL_PushGPUFragmentUniformData(commands, 0, params.data(), sizeof(params));
      SDL_DrawGPUPrimitives(bloom, 3, 1, 0, 0);
      SDL_EndGPURenderPass(bloom);
      return true;
    };
    bool bloom_ok = bloom_pass(bloom_down_[0], post_source, post_source, 0);
    for (unsigned i = 1; bloom_ok && i < bloom_count_; ++i)
      bloom_ok = bloom_pass(bloom_down_[i], bloom_down_[i - 1], bloom_down_[i - 1], 1);
    SDL_GPUTexture *bloom_result = bloom_down_[bloom_count_ - 1];
    for (unsigned i = bloom_count_ - 1; bloom_ok && i > 0; --i) {
      bloom_ok = bloom_pass(bloom_up_[i - 1], bloom_down_[i - 1], bloom_result, 2);
      bloom_result = bloom_up_[i - 1];
    }
    if (!bloom_ok) {
      const auto error = failure("begin bloom render pass");
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    target.texture = swapchain;
    target.load_op = SDL_GPU_LOADOP_DONT_CARE;
    auto *post_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!post_pass) {
      const auto error = failure("begin post-process render pass");
      SDL_SubmitGPUCommandBuffer(commands);
      throw error;
    }
    SDL_BindGPUGraphicsPipeline(post_pass, post_composite_pipeline_);
    SDL_GPUTextureSamplerBinding post_inputs[]{
        {post_source, sprite_sampler_}, {bloom_result, post_sampler_}
    };
    SDL_BindGPUFragmentSamplers(post_pass, 0, post_inputs, 2);
    const auto &settings = frame.post_process;
    const float exposure = std::isfinite(settings.exposure_stops)
                               ? std::clamp(settings.exposure_stops, -16.0f, 16.0f)
                               : 0.0f;
    const float white = std::isfinite(settings.white_point)
                            ? std::clamp(settings.white_point, 0.001f, 65504.0f)
                            : 11.2f;
    const float intensity = std::isfinite(settings.vignette_intensity)
                                ? std::clamp(settings.vignette_intensity, 0.0f, 1.0f)
                                : 0.0f;
    const float smoothness = std::isfinite(settings.vignette_smoothness)
                                 ? std::clamp(settings.vignette_smoothness, 0.01f, 1.0f)
                                 : 0.454f;
    const std::array<float, 8> display{
        std::exp2(exposure),
        white,
        intensity,
        smoothness,
        settings.tonemapping ? 1.0f : 0.0f,
        0,
        0,
        0
    };
    SDL_PushGPUFragmentUniformData(commands, 0, display.data(), sizeof(display));
    SDL_DrawGPUPrimitives(post_pass, 3, 1, 0, 0);
    SDL_EndGPURenderPass(post_pass);
  }
#ifdef FLOP_RENDER_TESTING
  if (capture_) {
    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy)
      throw failure("begin capture copy");
    SDL_GPUTextureRegion region{};
    region.texture =
        capture_normal_
            ? normal_texture_
            : (capture_scene_ ? scene_texture_
                              : (capture_sanitized_ ? sanitized_texture_ : capture_texture));
    region.w = region.h = region.d = 1;
    SDL_GPUTextureTransferInfo destination{};
    destination.transfer_buffer = download;
    SDL_DownloadFromGPUTexture(copy, &region, &destination);
    SDL_EndGPUCopyPass(copy);
    auto *fence = SDL_SubmitGPUCommandBufferAndAcquireFence(commands);
    if (!fence || !SDL_WaitForGPUFences(device_, true, &fence, 1))
      throw failure("capture submission");
    const auto *pixels =
        static_cast<const std::uint8_t *>(SDL_MapGPUTransferBuffer(device_, download, false));
    if (!pixels)
      throw failure("map capture");
    if (capture_normal_ || capture_scene_ || capture_sanitized_) {
      std::memcpy(captured_normal_.data(), pixels, 8);
    } else {
      const auto format = SDL_GetGPUSwapchainTextureFormat(device_, window_);
      const bool bgra = format == SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM_SRGB;
      captured_ = {pixels[bgra ? 2 : 0], pixels[1], pixels[bgra ? 0 : 2], pixels[3]};
    }
    SDL_UnmapGPUTransferBuffer(device_, download);
    SDL_ReleaseGPUFence(device_, fence);
    SDL_ReleaseGPUTransferBuffer(device_, download);
    SDL_ReleaseGPUTexture(device_, capture_texture);
    return;
  }
#endif
  if (!SDL_SubmitGPUCommandBuffer(commands)) {
    throw failure("SDL_SubmitGPUCommandBuffer");
  }
}
#ifdef FLOP_RENDER_TESTING
std::array<std::uint8_t, 4> Renderer::readback_pixel(const view::FrameDrawData &frame) {
  capture_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    throw;
  }
  capture_ = false;
  return captured_;
}
std::array<std::uint16_t, 4> Renderer::readback_normal(const view::FrameDrawData &frame) {
  capture_ = true;
  capture_normal_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_normal_ = false;
    throw;
  }
  capture_ = false;
  capture_normal_ = false;
  return captured_normal_;
}
std::array<std::uint16_t, 4> Renderer::readback_scene(const view::FrameDrawData &frame) {
  capture_ = true;
  capture_scene_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_scene_ = false;
    throw;
  }
  capture_ = false;
  capture_scene_ = false;
  return captured_normal_;
}
std::array<std::uint16_t, 4> Renderer::readback_sanitized(const view::FrameDrawData &frame) {
  capture_ = true;
  capture_sanitized_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_sanitized_ = false;
    throw;
  }
  capture_ = false;
  capture_sanitized_ = false;
  return captured_normal_;
}
#endif
} // namespace flop::render
