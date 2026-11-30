#include "flop/render/renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/render/material/registry.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/post_processor.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/utils/color.hpp"
#include "flop/view/frame.hpp"

namespace flop::render {
namespace {
constexpr auto scene_format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr material::BlendState alpha{
    {material::BlendFactor::src_alpha, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};
constexpr material::BlendState add{
    {material::BlendFactor::one, material::BlendFactor::one},
    {material::BlendFactor::one, material::BlendFactor::one}
};

struct alignas(16) SpriteGeometry {
  shader::Float4 origin_viewport, xy_axis;
};
static_assert(sizeof(SpriteGeometry) == 8 * sizeof(float));
static_assert(offsetof(SpriteGeometry, xy_axis) == 4 * sizeof(float));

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
      {corners[0].x, corners[0].y, float(camera.viewport_width), float(camera.viewport_height)},
      {corners[1].x - corners[0].x,
       corners[1].y - corners[0].y,
       corners[3].x - corners[0].x,
       corners[3].y - corners[0].y}
  };
}

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

#ifdef FLOP_RENDER_TESTING
struct CaptureResources {
  SDL_GPUDevice *device;
  SDL_GPUTexture *texture{};
  SDL_GPUTransferBuffer *download{};
  SDL_GPUFence *fence{};

  ~CaptureResources() {
    if (fence) SDL_ReleaseGPUFence(device, fence);
    if (download) SDL_ReleaseGPUTransferBuffer(device, download);
    if (texture) SDL_ReleaseGPUTexture(device, texture);
  }
};
#endif

void bind_material(
    SDL_GPUCommandBuffer *commands,
    SDL_GPURenderPass *pass,
    const shader::ShaderResources &resources,
    const shader::DrawUniforms &uniforms,
    SDL_GPUTexture *local_light,
    std::vector<std::byte> &scratch
) {
  for (const auto &buffer : resources.cbuffers) {
    std::span<const std::byte> bytes = buffer.bytes;
    if (!buffer.writes.empty()) {
      scratch.assign(buffer.bytes.begin(), buffer.bytes.end());
      for (const auto &write : buffer.writes) {
        const auto &value = uniforms[write.input];
        std::memcpy(scratch.data() + write.offset, value.data(), sizeof(value));
      }
      bytes = scratch;
    }
    const auto push = buffer.stage == shader::Stage::vertex ? SDL_PushGPUVertexUniformData
                                                            : SDL_PushGPUFragmentUniformData;
    push(commands, buffer.slot, bytes.data(), static_cast<Uint32>(bytes.size()));
  }
  for (const auto &texture : resources.textures) {
    const SDL_GPUTextureSamplerBinding binding{
        texture.texture ? texture.texture : local_light, texture.sampler
    };
    const auto bind = texture.stage == shader::Stage::vertex ? SDL_BindGPUVertexSamplers
                                                             : SDL_BindGPUFragmentSamplers;
    bind(pass, texture.slot, &binding, 1);
  }
}

} // namespace

struct Renderer::PreparedMaterial {
  material::Material material;
  SDL_GPUGraphicsPipeline *pipeline;
};

Renderer::Renderer(
    SDL_Window *window,
    const config::AssetResolver &resolver,
    shader::ShaderRegistry shader_registry
) : window_(window), shader_registry_(std::move(shader_registry)) {
  SDL_GPUShaderFormat formats = SDL_GPU_SHADERFORMAT_INVALID;
  const auto &fullscreen = shader_registry_.find("shader:post/composite");

  const auto has_stages = [&](shader::ShaderFormat format) {
    try {
      fullscreen.stage(shader::Stage::vertex, format);
      fullscreen.stage(shader::Stage::fragment, format);
      return true;
    } catch (const std::out_of_range &) {
      return false;
    }
  };

  if (has_stages(shader::ShaderFormat::spirv)) formats |= SDL_GPU_SHADERFORMAT_SPIRV;
  if (has_stages(shader::ShaderFormat::dxil)) formats |= SDL_GPU_SHADERFORMAT_DXIL;
  if (formats == SDL_GPU_SHADERFORMAT_INVALID) {
    throw std::runtime_error(
        "shader:post/composite: no complete packaged shader format; rebuild with shader reflection "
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
    // sampled sRGB textures yield linear RGB. An sRGB swapchain encodes the
    // blended linear result for display; SDL's default SDR swapchain does not.
    if (!SDL_SetGPUSwapchainParameters(
            device_, window_, SDL_GPU_SWAPCHAINCOMPOSITION_SDR_LINEAR, SDL_GPU_PRESENTMODE_VSYNC
        )) {
      throw failure("SDL_SetGPUSwapchainParameters (linear SDR)");
    }

    const auto format = (SDL_GetGPUShaderFormats(device_) & formats & SDL_GPU_SHADERFORMAT_SPIRV)
                            ? shader::ShaderFormat::spirv
                            : shader::ShaderFormat::dxil;
    pipelines_ = std::make_unique<PipelineCache>(device_, format);
    materials_ = std::make_unique<material::MaterialRegistry>(resolver, shader_registry_, format);

    const auto get_scene_format_pipeline =
        [this](std::string_view shader, material::BlendState blend) {
          return pipelines_->get(shader_registry_.find(shader), blend, scene_format);
        };
    point_light_pipeline_ = get_scene_format_pipeline("shader:point_light", add);
    normal_pipeline_ = get_scene_format_pipeline("shader:craft/normal", alpha);

    SDL_GPUSamplerCreateInfo sampler{};
    sampler.min_filter = SDL_GPU_FILTER_NEAREST;
    sampler.mag_filter = SDL_GPU_FILTER_NEAREST;
    sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
    sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sprite_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
    if (!sprite_sampler_) throw failure("SDL_CreateGPUSampler");

    textures_ = std::make_unique<TextureCache>(device_, resolver);
    post_processor_ = std::make_unique<PostProcessor>(
        device_,
        shader_registry_,
        *pipelines_,
        SDL_GetGPUSwapchainTextureFormat(device_, window_),
        sprite_sampler_
    );
  } catch (...) {
    textures_.reset();
    pipelines_.reset();
    if (sprite_sampler_) SDL_ReleaseGPUSampler(device_, sprite_sampler_);
    SDL_ReleaseWindowFromGPUDevice(device_, window_);
    SDL_DestroyGPUDevice(device_);
    device_ = nullptr;
    throw;
  }
}

Renderer::~Renderer() {
  if (device_) {
    SDL_WaitForGPUIdle(device_);
    prepared_materials_.clear();
    post_processor_.reset();
    pipelines_.reset();
    textures_.reset();
    if (light_texture_) SDL_ReleaseGPUTexture(device_, light_texture_);
    if (normal_texture_) SDL_ReleaseGPUTexture(device_, normal_texture_);
    if (scene_texture_) SDL_ReleaseGPUTexture(device_, scene_texture_);
    if (sprite_sampler_) SDL_ReleaseGPUSampler(device_, sprite_sampler_);
    SDL_ReleaseWindowFromGPUDevice(device_, window_);
    SDL_DestroyGPUDevice(device_);
  }
}

const Renderer::PreparedMaterial &Renderer::prepare_sprite(
    const std::shared_ptr<const craft::plugin::SpriteConfig> &visual
) {
  if (!visual) throw std::runtime_error("Sprite draw has no configuration");
  return prepare_material({visual, &visual->material});
}

const Renderer::PreparedMaterial &Renderer::prepare_particle(
    const std::shared_ptr<const craft::plugin::ParticleConfig> &config
) {
  if (!config) throw std::runtime_error("Particle draw has no configuration");
  return prepare_material({config, &config->material});
}

const Renderer::PreparedMaterial &Renderer::prepare_material(
    const std::shared_ptr<const config::MaterialOverrideConfig> &config
) {
  if (const auto existing = prepared_materials_.find(config); existing != prepared_materials_.end())
    return *existing->second;
  auto material = materials_->prepare(*config, *textures_, sprite_sampler_);
  for (const auto &buffer : material.resources().cbuffers)
    uniform_scratch_.reserve(buffer.bytes.size());
  auto *pipeline = pipelines_->get(material.shader(), material.blend(), scene_format);
  auto prepared =
      std::make_unique<PreparedMaterial>(PreparedMaterial{std::move(material), pipeline});
  return *prepared_materials_.emplace(config, std::move(prepared)).first->second;
}

void Renderer::prepare_scene(const world::Universe &universe) {
  std::erase_if(prepared_materials_, [](const auto &entry) { return entry.first.expired(); });
  for (const auto craft_id : universe.craft_ids()) {
    for (const auto &part : universe.craft(craft_id).parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        if (const auto *sprite = dynamic_cast<const craft::plugin::SpritePlugin *>(plugin.get()))
          static_cast<void>(prepare_sprite(sprite->visual()));
        else if (
            const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get())
        )
          static_cast<void>(prepare_particle(particle->emitter_config()));
      }
    }
  }
}

void Renderer::present(const view::FrameDrawData &frame) {
  post_processor_->prepare(*textures_);

  std::vector<const PreparedMaterial *> sprites;
  sprites.reserve(frame.sprites.size());
  for (const auto &sprite : frame.sprites)
    sprites.push_back(&prepare_sprite(sprite.visual));

  std::vector<const PreparedMaterial *> particles;
  particles.reserve(frame.particles.size());
  for (const auto &particle : frame.particles)
    particles.push_back(&prepare_particle(particle.config));

#ifdef FLOP_RENDER_TESTING
  CaptureResources capture{device_};
#endif
  SDL_GPUTexture *swapchain = nullptr;
  const auto finish_commands = [&swapchain](SDL_GPUCommandBuffer *commands) {
    // SDL requires submission once a swapchain texture has been acquired.
    if (swapchain) {
      SDL_SubmitGPUCommandBuffer(commands);
    } else {
      SDL_CancelGPUCommandBuffer(commands);
    }
  };
  std::unique_ptr<SDL_GPUCommandBuffer, decltype(finish_commands)> submission(
      SDL_AcquireGPUCommandBuffer(device_), finish_commands
  );
  auto *commands = submission.get();
  if (!commands) {
    throw failure("SDL_AcquireGPUCommandBuffer");
  }
  Uint32 width = 0, height = 0;
  if (!SDL_WaitAndAcquireGPUSwapchainTexture(commands, window_, &swapchain, &width, &height)) {
    throw failure("SDL_WaitAndAcquireGPUSwapchainTexture");
  }
  auto *output = swapchain;
#ifdef FLOP_RENDER_TESTING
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
    capture.texture = SDL_CreateGPUTexture(device_, &info);
    if (!capture.texture) throw failure("create capture texture");
    SDL_GPUTransferBufferCreateInfo transfer{};
    transfer.usage = SDL_GPU_TRANSFERBUFFERUSAGE_DOWNLOAD;
    transfer.size = (capture_normal_ || capture_scene_ || capture_sanitized_) ? 8 : 4;
    capture.download = SDL_CreateGPUTransferBuffer(device_, &transfer);
    if (!capture.download) throw failure("create capture buffer");
    output = capture.texture;
  }
#endif

  if (output) {
    if (!light_texture_ || width != light_width_ || height != light_height_) {
      SDL_GPUTextureCreateInfo info{};
      info.type = SDL_GPU_TEXTURETYPE_2D;
      info.format = scene_format;
      info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
      info.width = width;
      info.height = height;
      info.layer_count_or_depth = info.num_levels = 1;
      info.sample_count = SDL_GPU_SAMPLECOUNT_1;
      auto *replacement = SDL_CreateGPUTexture(device_, &info);
      if (!replacement) throw failure("create light texture");
      auto *normal_replacement = SDL_CreateGPUTexture(device_, &info);
      if (!normal_replacement) {
        const auto error = failure("create normal texture");
        SDL_ReleaseGPUTexture(device_, replacement);
        throw error;
      }
      auto *scene_replacement = SDL_CreateGPUTexture(device_, &info);
      if (!scene_replacement) {
        const auto error = failure("create scene texture");
        SDL_ReleaseGPUTexture(device_, normal_replacement);
        SDL_ReleaseGPUTexture(device_, replacement);
        throw error;
      }
      if (light_texture_) SDL_ReleaseGPUTexture(device_, light_texture_);
      if (normal_texture_) SDL_ReleaseGPUTexture(device_, normal_texture_);
      if (scene_texture_) SDL_ReleaseGPUTexture(device_, scene_texture_);
      light_texture_ = replacement;
      normal_texture_ = normal_replacement;
      scene_texture_ = scene_replacement;
      light_width_ = width;
      light_height_ = height;
    }

    SDL_GPUColorTargetInfo normal_target{};
    normal_target.texture = normal_texture_;
    normal_target.clear_color = SDL_FColor{0.5f, 0.5f, 1.0f, 1.0f};
    normal_target.load_op = SDL_GPU_LOADOP_CLEAR;
    normal_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *normal_pass = SDL_BeginGPURenderPass(commands, &normal_target, 1, nullptr);
    if (!normal_pass) throw failure("begin normal render pass");
    SDL_BindGPUGraphicsPipeline(normal_pass, normal_pipeline_);
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &resources = sprites[i]->material.resources();
        if (!resources.albedo || !resources.normal_map) continue;
        const auto &sprite = frame.sprites[i];
        auto quad = pack_sprite_geometry(sprite, frame.camera);
        if (resources.origin_viewport_override)
          quad.origin_viewport = *resources.origin_viewport_override;
        if (resources.xy_axis_override) quad.xy_axis = *resources.xy_axis_override;
        const NormalGeometry geometry{
            quad,
            {static_cast<float>(std::cos(sprite.angle_rad)),
             static_cast<float>(std::sin(sprite.angle_rad)),
             0,
             0}
        };
        SDL_PushGPUVertexUniformData(commands, 0, &geometry, sizeof(geometry));
        SDL_GPUTextureSamplerBinding bindings[]{
            {resources.albedo, sprite_sampler_}, {resources.normal_map, sprite_sampler_}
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
    if (!light_pass) throw failure("begin light render pass");
    SDL_BindGPUGraphicsPipeline(light_pass, point_light_pipeline_);
    SDL_GPUTextureSamplerBinding normal_binding{normal_texture_, sprite_sampler_};
    SDL_BindGPUFragmentSamplers(light_pass, 0, &normal_binding, 1);
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      for (const auto &light : frame.lights) {
        if (!(light.outer_radius_pixels > 0.0f)) continue;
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
    std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> scene_pass(
        SDL_BeginGPURenderPass(commands, &target, 1, nullptr), SDL_EndGPURenderPass
    );
    auto *pass = scene_pass.get();
    if (!pass) throw failure("SDL_BeginGPURenderPass");
    if (frame.camera.viewport_width > 0 && frame.camera.viewport_height > 0) {
      SDL_GPUGraphicsPipeline *particle_pipeline = nullptr;
      for (std::size_t i = 0; i < frame.particles.size(); ++i) {
        const auto &particle = frame.particles[i];
        const auto &prepared = *particles[i];
        if (particle_pipeline != prepared.pipeline) {
          particle_pipeline = prepared.pipeline;
          SDL_BindGPUGraphicsPipeline(pass, particle_pipeline);
        }
        const float size = particle.size_pixels;
        const float c = std::cos(particle.angle_rad) * size;
        const float s = std::sin(particle.angle_rad) * size;
        shader::DrawUniforms uniforms{};
        using enum shader::UniformInput;
        uniforms[origin_viewport] = {
            particle.center_pixels.x - 0.5f * (c + s),
            particle.center_pixels.y - 0.5f * (c - s),
            static_cast<float>(frame.camera.viewport_width),
            static_cast<float>(frame.camera.viewport_height)
        };
        uniforms[xy_axis] = {c, -s, s, c};
        uniforms[particle_color] = particle.color;
        bind_material(
            commands,
            pass,
            prepared.material.resources(),
            uniforms,
            light_texture_,
            uniform_scratch_
        );
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &draw = frame.sprites[i];
        const auto &prepared = *sprites[i];
        SDL_BindGPUGraphicsPipeline(pass, prepared.pipeline);
        const auto geometry = pack_sprite_geometry(draw, frame.camera);
        shader::DrawUniforms uniforms{};
        using enum shader::UniformInput;
        uniforms[origin_viewport] = geometry.origin_viewport;
        uniforms[xy_axis] = geometry.xy_axis;
        uniforms[sun_direction] = draw.sun.direction;
        uniforms[sun_color] = draw.sun.color;
        uniforms[planet_shine_direction_and_spread] = draw.planet_shine.direction_and_spread;
        uniforms[planet_shine_color] = draw.planet_shine.color;
        bind_material(
            commands,
            pass,
            prepared.material.resources(),
            uniforms,
            light_texture_,
            uniform_scratch_
        );
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
    }
    scene_pass.reset();
    post_processor_->record(commands, scene_texture_, output, width, height, frame.post_process);
  }
#ifdef FLOP_RENDER_TESTING

  if (capture_) {
    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy) throw failure("begin capture copy");
    SDL_GPUTextureRegion region{};
    region.texture = capture.texture;
    if (capture_normal_) {
      region.texture = normal_texture_;
    } else if (capture_scene_) {
      region.texture = scene_texture_;
    } else if (capture_sanitized_) {
      region.texture = post_processor_->sanitized_texture();
    }
    region.w = region.h = region.d = 1;
    SDL_GPUTextureTransferInfo destination{};
    destination.transfer_buffer = capture.download;
    SDL_DownloadFromGPUTexture(copy, &region, &destination);
    SDL_EndGPUCopyPass(copy);
    capture.fence = SDL_SubmitGPUCommandBufferAndAcquireFence(submission.release());
    if (!capture.fence || !SDL_WaitForGPUFences(device_, true, &capture.fence, 1))
      throw failure("capture submission");
    const auto *pixels = static_cast<const std::uint8_t *>(
        SDL_MapGPUTransferBuffer(device_, capture.download, false)
    );
    if (!pixels) throw failure("map capture");
    if (capture_normal_ || capture_scene_ || capture_sanitized_) {
      std::memcpy(captured_normal_.data(), pixels, 8);
    } else {
      const auto format = SDL_GetGPUSwapchainTextureFormat(device_, window_);
      const bool bgra = format == SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM_SRGB;
      captured_ = {pixels[bgra ? 2 : 0], pixels[1], pixels[bgra ? 0 : 2], pixels[3]};
    }
    SDL_UnmapGPUTransferBuffer(device_, capture.download);
    return;
  }
#endif

  if (!SDL_SubmitGPUCommandBuffer(submission.release())) {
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
