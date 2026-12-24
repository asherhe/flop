#include "flop/render/renderer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/render/background_pass.hpp"
#include "flop/render/flight_atmosphere_pass.hpp"
#include "flop/render/map_pass.hpp"
#include "flop/render/material/registry.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/post_processor.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/render/ui_pass.hpp"
#include "flop/utils/color.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/map_scene.hpp"

namespace flop::render {
namespace {
constexpr auto scene_format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr Uint32 directional_grid_divisor = 32;
constexpr std::array<std::string_view, 4> directional_grid_textures{
    "sun_direction_spread", "sun_color", "shine_direction_spread", "shine_color"
};
constexpr material::BlendState alpha{
    {material::BlendFactor::src_alpha, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};
constexpr material::BlendState add{
    {material::BlendFactor::one, material::BlendFactor::one},
    {material::BlendFactor::one, material::BlendFactor::one}
};

struct DirectionalGridInputs {
  shader::Float2 view_size;
  shader::Float4 sun, body;
  shader::Float2 density;
  std::array<float, 3> rayleigh_extinction, mie_extinction;
  shader::Float4 shine_body;
  shader::Float2 shine_sun_direction;
  std::array<float, 3> shine_color;
};

DirectionalGridInputs pack_directional_grid(const view::FlightLighting &lighting) {
  const auto pack = [](Vec2d v) -> shader::Float2 {
    return {static_cast<float>(v.x), static_cast<float>(v.y)};
  };
  const auto sun = pack(lighting.sun_center);
  const auto body = pack(lighting.body_center);
  const auto shine = pack(lighting.shine.center);
  const auto &air = lighting.environment;
  return {
      pack(lighting.view_size),
      {sun[0],
       sun[1],
       static_cast<float>(lighting.sun_radius),
       view::solar_reference_distance_meters},
      {body[0],
       body[1],
       static_cast<float>(air.radius_meters),
       static_cast<float>(air.height_meters)},
      {static_cast<float>(1.0 / std::max(air.rayleigh_height_meters, 1.0)),
       static_cast<float>(1.0 / std::max(air.mie_height_meters, 1.0))},
      air.rayleigh,
      air.mie,
      {shine[0], shine[1], static_cast<float>(lighting.shine.radius), 0.0f},
      pack(lighting.shine.sun_direction),
      lighting.shine.color
  };
}

struct PointLightInputs {
  shader::Float4 center_radii;
  shader::Float2 falloff_z_offset;
  shader::Float4 color;
};

shader::QuadGeometry pack_sprite_geometry(const view::SpriteDraw &sprite) {
  const auto &corners = sprite.corners_pixels;
  return {
      {corners[0].x, corners[0].y},
      {corners[1].x - corners[0].x,
       corners[1].y - corners[0].y,
       corners[3].x - corners[0].x,
       corners[3].y - corners[0].y}
  };
}

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

class WindowFrame {
public:
  WindowFrame(SDL_GPUDevice *device, SDL_Window *window) :
      commands(SDL_AcquireGPUCommandBuffer(device)) {
    if (!commands) throw failure("SDL_AcquireGPUCommandBuffer");
    if (!SDL_WaitAndAcquireGPUSwapchainTexture(commands, window, &output, &width, &height)) {
      const auto error = failure("SDL_WaitAndAcquireGPUSwapchainTexture");
      finish();
      throw error;
    }
  }
  WindowFrame(const WindowFrame &) = delete;
  WindowFrame &operator=(const WindowFrame &) = delete;
  ~WindowFrame() { finish(); }

  void submit() {
    if (!SDL_SubmitGPUCommandBuffer(take())) throw failure("SDL_SubmitGPUCommandBuffer");
  }
  SDL_GPUCommandBuffer *take() { return std::exchange(commands, nullptr); }

  SDL_GPUCommandBuffer *commands;
  SDL_GPUTexture *output{};
  Uint32 width{}, height{};

private:
  void finish() {
    if (!commands) return;
    // an acquired swapchain image is returned by submitting its command buffer
    if (output) SDL_SubmitGPUCommandBuffer(take());
    else SDL_CancelGPUCommandBuffer(take());
  }
};

#ifdef FLOP_RENDER_TESTING
struct CaptureResources {
  SDL_GPUDevice *device;
  SDL_GPUTexture *texture{};
  SDL_GPUTransferBuffer *download{};
  SDL_GPUFence *fence{};

  void create(
      SDL_GPUTextureFormat format, Uint32 output_width, Uint32 output_height, Uint32 bytes
  ) {
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = format;
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET;
    info.width = output_width;
    info.height = output_height;
    info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    texture = SDL_CreateGPUTexture(device, &info);
    if (!texture) throw failure("create capture texture");
    SDL_GPUTransferBufferCreateInfo transfer{};
    transfer.usage = SDL_GPU_TRANSFERBUFFERUSAGE_DOWNLOAD;
    transfer.size = bytes;
    download = SDL_CreateGPUTransferBuffer(device, &transfer);
    if (!download) throw failure("create capture buffer");
  }

  const std::uint8_t *read(
      WindowFrame &window_frame, SDL_GPUTexture *source, Uint32 width, Uint32 height
  ) {
    auto *copy = SDL_BeginGPUCopyPass(window_frame.commands);
    if (!copy) throw failure("begin capture copy");
    SDL_GPUTextureRegion region{};
    region.texture = source;
    region.w = width;
    region.h = height;
    region.d = 1;
    SDL_GPUTextureTransferInfo destination{};
    destination.transfer_buffer = download;
    SDL_DownloadFromGPUTexture(copy, &region, &destination);
    SDL_EndGPUCopyPass(copy);
    fence = SDL_SubmitGPUCommandBufferAndAcquireFence(window_frame.take());
    if (!fence || !SDL_WaitForGPUFences(device, true, &fence, 1))
      throw failure("capture submission");
    const auto *pixels =
        static_cast<const std::uint8_t *>(SDL_MapGPUTransferBuffer(device, download, false));
    if (!pixels) throw failure("map capture");
    return pixels;
  }

  ~CaptureResources() {
    if (fence) SDL_ReleaseGPUFence(device, fence);
    if (download) SDL_ReleaseGPUTransferBuffer(device, download);
    if (texture) SDL_ReleaseGPUTexture(device, texture);
  }
};

std::vector<std::uint8_t> rgba_frame(
    const std::uint8_t *pixels, Uint32 width, Uint32 height, bool bgra
) {
  std::vector<std::uint8_t> result(pixels, pixels + std::size_t(width) * height * 4);
  if (bgra) {
    for (std::size_t i = 0; i < result.size(); i += 4)
      std::swap(result[i], result[i + 2]);
  }
  return result;
}
#endif

struct SceneLightTextures {
  SDL_GPUTexture *local{};
  SDL_GPUTexture *combined{};
};

void bind_material(
    SDL_GPUCommandBuffer *commands,
    SDL_GPURenderPass *pass,
    const shader::ShaderResources &resources,
    const shader::UniformProviders &inputs,
    SceneLightTextures lights,
    std::vector<std::byte> &scratch
) {
  for (const auto &buffer : resources.cbuffers)
    shader::push_uniforms(commands, buffer, inputs, scratch);
  for (const auto &texture : resources.textures) {
    auto *source = texture.texture;
    switch (texture.source) {
    case shader::TextureSource::material: break;
    case shader::TextureSource::local_light: source = lights.local; break;
    case shader::TextureSource::lighting: source = lights.combined; break;
    }
    shader::bind_texture(pass, {texture.stage, texture.slot}, source, texture.sampler);
  }
}

void bind_sprite_material(
    SDL_GPUCommandBuffer *commands,
    SDL_GPURenderPass *pass,
    const shader::ShaderResources &resources,
    const view::SpriteDraw &sprite,
    const shader::CameraUniforms &camera,
    SceneLightTextures lights,
    std::vector<std::byte> &scratch
) {
  const auto quad = pack_sprite_geometry(sprite);
  const shader::SpriteLightingInputs lighting{sprite.sun, sprite.planet_shine};
  const shader::Float4 rotation{
      static_cast<float>(std::cos(sprite.angle_rad)),
      static_cast<float>(std::sin(sprite.angle_rad)),
      0,
      0
  };
  bind_material(
      commands,
      pass,
      resources,
      {.quad = quad, .camera = camera, .sprite_lighting = &lighting, .sprite_rotation = &rotation},
      lights,
      scratch
  );
}

} // namespace

struct Renderer::FlightTargets {
  explicit FlightTargets(SDL_GPUDevice *device) : device(device) {}
  FlightTargets(const FlightTargets &) = delete;
  FlightTargets &operator=(const FlightTargets &) = delete;
  ~FlightTargets() {
    for (auto *texture : directional)
      if (texture) SDL_ReleaseGPUTexture(device, texture);
    if (light) SDL_ReleaseGPUTexture(device, light);
    if (normal) SDL_ReleaseGPUTexture(device, normal);
    if (scene) SDL_ReleaseGPUTexture(device, scene);
    if (depth) SDL_ReleaseGPUTexture(device, depth);
  }

  void resize(Uint32 new_width, Uint32 new_height) {
    if (scene && width == new_width && height == new_height) return;
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = scene_format;
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    info.width = new_width;
    info.height = new_height;
    info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    const auto create = [&](const char *operation) {
      auto *texture = SDL_CreateGPUTexture(device, &info);
      if (!texture) throw failure(operation);
      return texture;
    };

    FlightTargets replacement(device);
    replacement.light = create("create light texture");
    replacement.normal = create("create normal texture");
    replacement.scene = create("create scene texture");
    info.format = SDL_GPU_TEXTUREFORMAT_D32_FLOAT;
    info.usage = SDL_GPU_TEXTUREUSAGE_DEPTH_STENCIL_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    replacement.depth = create("create scene depth texture");
    info.format = scene_format;
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    info.width = 1 + (new_width - 1) / directional_grid_divisor;
    info.height = 1 + (new_height - 1) / directional_grid_divisor;
    for (auto &texture : replacement.directional)
      texture = create("create directional grid texture");
    std::swap(directional, replacement.directional);
    std::swap(light, replacement.light);
    std::swap(normal, replacement.normal);
    std::swap(scene, replacement.scene);
    std::swap(depth, replacement.depth);
    width = new_width;
    height = new_height;
  }

  SDL_GPUDevice *device;
  SDL_GPUTexture *light{};
  std::array<SDL_GPUTexture *, directional_grid_textures.size()> directional{};
  SDL_GPUTexture *normal{};
  SDL_GPUTexture *scene{};
  SDL_GPUTexture *depth{};
  Uint32 width{}, height{};
};

struct Renderer::LightingPasses {
  struct {
    shader::UniformBuffer<PointLightInputs> uniforms;
    shader::UniformBuffer<shader::CameraUniforms> camera;
    shader::TextureSlot normal_texture;
    SDL_GPUGraphicsPipeline *pipeline;
  } point_light;
  struct {
    shader::UniformBuffer<DirectionalGridInputs> uniforms;
    SDL_GPUGraphicsPipeline *pipeline;
  } grid;
  struct {
    shader::TextureSlot normal_texture;
    std::array<shader::TextureSlot, directional_grid_textures.size()> grid_textures;
    SDL_GPUGraphicsPipeline *pipeline;
  } directional;
};

struct Renderer::TerrainPass {
  using Vertex = std::array<float, 7>;
  using Strips = std::array<std::span<const view::TerrainDraw>, 1>;
  SDL_GPUDevice *device;
  material::Material material;
  SDL_GPUGraphicsPipeline *pipeline;
  SDL_GPUGraphicsPipeline *normal_pipeline;
  SDL_GPUBuffer *vertices{};
  SDL_GPUTransferBuffer *transfer{};
  Uint32 capacity{};

  TerrainPass(SDL_GPUDevice *device, material::Material prepared, PipelineCache &pipelines) :
      device(device), material(std::move(prepared)), pipeline(pipelines.get(
                                                         material.passes.at("main").shader,
                                                         material.blend,
                                                         scene_format,
                                                         PipelineCache::VertexLayout::terrain,
                                                         true
                                                     )),
      normal_pipeline(pipelines.get(
          material.passes.at("normal").shader,
          {.enabled = false},
          scene_format,
          PipelineCache::VertexLayout::terrain_normal
      )) {}

  ~TerrainPass() {
    if (vertices) SDL_ReleaseGPUBuffer(device, vertices);
    if (transfer) SDL_ReleaseGPUTransferBuffer(device, transfer);
  }

  bool upload(SDL_GPUCommandBuffer *commands, const Strips &strips) {
    std::size_t count = 0;
    constexpr auto max_vertices = std::numeric_limits<Uint32>::max() / sizeof(Vertex);
    for (const auto draws : strips) {
      for (const auto &draw : draws) {
        if (draw.vertices.size() > max_vertices - count)
          throw std::length_error("terrain vertex buffer");
        count += draw.vertices.size();
      }
    }
    if (!count) return false;
    const auto bytes = static_cast<Uint32>(count * sizeof(Vertex));
    if (bytes > capacity) {
      const SDL_GPUBufferCreateInfo buffer_info{SDL_GPU_BUFFERUSAGE_VERTEX, bytes, 0};
      auto *next_vertices = SDL_CreateGPUBuffer(device, &buffer_info);
      if (!next_vertices) throw failure("create terrain vertex buffer");
      const SDL_GPUTransferBufferCreateInfo transfer_info{
          SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD, bytes, 0
      };
      auto *next_transfer = SDL_CreateGPUTransferBuffer(device, &transfer_info);
      if (!next_transfer) {
        SDL_ReleaseGPUBuffer(device, next_vertices);
        throw failure("create terrain transfer buffer");
      }
      if (vertices) SDL_ReleaseGPUBuffer(device, vertices);
      if (transfer) SDL_ReleaseGPUTransferBuffer(device, transfer);
      vertices = next_vertices;
      transfer = next_transfer;
      capacity = bytes;
    }
    auto *out = static_cast<Vertex *>(SDL_MapGPUTransferBuffer(device, transfer, true));
    if (!out) throw failure("map terrain transfer buffer");
    for (const auto draws : strips)
      for (const auto &draw : draws)
        for (std::size_t i = 0; i < draw.vertices.size(); ++i) {
          const auto &point = draw.vertices[i];
          const auto up = i < draw.up_normals.size() ? draw.up_normals[i] : view::PointF{0, 1};
          const auto sun =
              i < draw.sun_colors.size()
                  ? draw.sun_colors[i]
                  : std::array<float, 3>{draw.sun.color[0], draw.sun.color[1], draw.sun.color[2]};
          *out++ = {point.x, point.y, up.x, up.y, sun[0], sun[1], sun[2]};
        }
    SDL_UnmapGPUTransferBuffer(device, transfer);
    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy) throw failure("begin terrain upload");
    const SDL_GPUTransferBufferLocation source{transfer, 0};
    const SDL_GPUBufferRegion destination{vertices, 0, bytes};
    SDL_UploadToGPUBuffer(copy, &source, &destination, true);
    SDL_EndGPUCopyPass(copy);
    return true;
  }

  void draw(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      const shader::CameraUniforms &projection,
      const Strips &strips,
      SceneLightTextures lights,
      std::vector<std::byte> &scratch,
      const shader::Float2 &world_to_view,
      bool normals
  ) {
    SDL_BindGPUGraphicsPipeline(pass, normals ? normal_pipeline : pipeline);
    const auto &resources = material.passes.at(normals ? "normal" : "main").resources;
    const shader::QuadGeometry quad{};
    const SDL_GPUBufferBinding binding{vertices, 0};
    SDL_BindGPUVertexBuffers(pass, 0, &binding, 1);
    Uint32 first = 0;
    for (const auto draws : strips) {
      for (const auto &draw : draws) {
        const auto &c = draw.color;
        const shader::TerrainInputs inputs{{c.r, c.g, c.b, 1}, draw.sun.direction, world_to_view};
        bind_material(
            commands,
            pass,
            resources,
            {.quad = quad, .camera = projection, .terrain = &inputs},
            lights,
            scratch
        );
        SDL_DrawGPUPrimitives(pass, static_cast<Uint32>(draw.vertices.size()), 1, first, 0);
        first += static_cast<Uint32>(draw.vertices.size());
      }
    }
  }
};
struct Renderer::PreparedMaterial {
  material::Material material;
  SDL_GPUGraphicsPipeline *pipeline;
  SDL_GPUGraphicsPipeline *normal_pipeline;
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
    shader_format_ = format;
    pipelines_ = std::make_unique<PipelineCache>(device_, format);
    materials_ = std::make_unique<material::MaterialRegistry>(resolver, shader_registry_, format);

    const auto &point_light = shader_registry_.find("shader:point_light");
    const auto prepare_camera = [format](const shader::Shader &shader) {
      return shader::prepare_uniform_buffer<shader::CameraUniforms>(
          shader,
          format,
          "Camera",
          {{"pixel_to_clip",
            shader::uniform_source<
                shader::CameraUniforms,
                &shader::CameraUniforms::pixel_to_clip>()}}
      );
    };
    const auto &grid = shader_registry_.find("shader:directional_grid");
    const auto &directional = shader_registry_.find("shader:lighting");
    std::array<shader::TextureSlot, directional_grid_textures.size()> grid_slots{};
    std::ranges::transform(directional_grid_textures, grid_slots.begin(), [&](auto name) {
      return shader::find_texture_slot(directional, format, name);
    });
    lighting_passes_ = std::make_unique<LightingPasses>(LightingPasses{
        {shader::prepare_uniform_buffer<PointLightInputs>(
             point_light,
             format,
             "LightGeometry",
             {{"center_radii",
               shader::uniform_source<PointLightInputs, &PointLightInputs::center_radii>()},
              {"falloff_z_offset",
               shader::uniform_source<PointLightInputs, &PointLightInputs::falloff_z_offset>()},
              {"light_color", shader::uniform_source<PointLightInputs, &PointLightInputs::color>()}}
         ),
         prepare_camera(point_light),
         shader::find_texture_slot(point_light, format, "normal_texture"),
         pipelines_->get(point_light, add, scene_format)},
        {shader::prepare_uniform_buffer<DirectionalGridInputs>(
             grid,
             format,
             "DirectionalGrid",
             {{"view_size",
               shader::uniform_source<DirectionalGridInputs, &DirectionalGridInputs::view_size>()},
              {"sun", shader::uniform_source<DirectionalGridInputs, &DirectionalGridInputs::sun>()},
              {"body",
               shader::uniform_source<DirectionalGridInputs, &DirectionalGridInputs::body>()},
              {"density",
               shader::uniform_source<DirectionalGridInputs, &DirectionalGridInputs::density>()},
              {"rayleigh_extinction",
               shader::uniform_source<
                   DirectionalGridInputs,
                   &DirectionalGridInputs::rayleigh_extinction>()},
              {"mie_extinction",
               shader::uniform_source<
                   DirectionalGridInputs,
                   &DirectionalGridInputs::mie_extinction>()},
              {"shine_body",
               shader::uniform_source<DirectionalGridInputs, &DirectionalGridInputs::shine_body>()},
              {"shine_sun_direction",
               shader::uniform_source<
                   DirectionalGridInputs,
                   &DirectionalGridInputs::shine_sun_direction>()},
              {"shine_color",
               shader::uniform_source<
                   DirectionalGridInputs,
                   &DirectionalGridInputs::shine_color>()}}
         ),
         pipelines_->get(
             grid,
             {.enabled = false},
             scene_format,
             PipelineCache::VertexLayout::procedural,
             false,
             static_cast<Uint32>(grid_slots.size())
         )},
        {shader::find_texture_slot(directional, format, "normal_texture"),
         grid_slots,
         pipelines_->get(directional, {.enabled = false}, scene_format)}
    });
    uniform_scratch_.reserve(lighting_passes_->point_light.uniforms.bytes.size());

    SDL_GPUSamplerCreateInfo sampler{};
    sampler.min_filter = SDL_GPU_FILTER_NEAREST;
    sampler.mag_filter = SDL_GPU_FILTER_NEAREST;
    sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
    sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
    sprite_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
    if (!sprite_sampler_) throw failure("SDL_CreateGPUSampler");
    sampler.min_filter = sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
    directional_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
    if (!directional_sampler_) throw failure("create directional grid sampler");

    textures_ = std::make_unique<TextureCache>(device_, resolver);
    flight_targets_ = std::make_unique<FlightTargets>(device_);
    post_processor_ = std::make_unique<PostProcessor>(
        device_,
        shader_registry_,
        *pipelines_,
        SDL_GetGPUSwapchainTextureFormat(device_, window_),
        sprite_sampler_
    );
    background_pass_ = std::make_unique<BackgroundPass>(
        device_,
        shader_registry_.find("shader:background"),
        shader_format_,
        *pipelines_,
        scene_format
    );
  } catch (...) {
    textures_.reset();
    background_pass_.reset();
    pipelines_.reset();
    if (directional_sampler_) SDL_ReleaseGPUSampler(device_, directional_sampler_);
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
    sprite_materials_.clear();
    particle_materials_.clear();
    terrain_pass_.reset();
    map_pass_.reset();
    flight_atmosphere_.reset();
    ui_pass_.reset();
    post_processor_.reset();
    background_pass_.reset();
    pipelines_.reset();
    textures_.reset();
    flight_targets_.reset();
    if (directional_sampler_) SDL_ReleaseGPUSampler(device_, directional_sampler_);
    if (sprite_sampler_) SDL_ReleaseGPUSampler(device_, sprite_sampler_);
    SDL_ReleaseWindowFromGPUDevice(device_, window_);
    SDL_DestroyGPUDevice(device_);
  }
}

const Renderer::PreparedMaterial &Renderer::prepare_sprite(
    const std::shared_ptr<const craft::plugin::SpriteConfig> &visual
) {
  if (!visual) throw std::runtime_error("Sprite draw has no configuration");
  return prepare_material({visual, &visual->material}, material::DrawKind::sprite);
}

const Renderer::PreparedMaterial &Renderer::prepare_particle(
    const std::shared_ptr<const craft::plugin::ParticleConfig> &config
) {
  if (!config) throw std::runtime_error("Particle draw has no configuration");
  return prepare_material({config, &config->material}, material::DrawKind::particle);
}

const Renderer::PreparedMaterial &Renderer::prepare_material(
    const std::shared_ptr<const config::MaterialOverrideConfig> &config,
    material::DrawKind draw_kind
) {
  auto &cache = draw_kind == material::DrawKind::sprite ? sprite_materials_ : particle_materials_;
  if (const auto existing = cache.find(config); existing != cache.end()) return *existing->second;
  auto material = materials_->prepare(*config, draw_kind, *textures_, sprite_sampler_);
  for (const auto &[pass, program] : material.passes)
    for (const auto &buffer : program.resources.cbuffers)
      uniform_scratch_.reserve(buffer.bytes.size());
  auto *pipeline = pipelines_->get(
      material.passes.at("main").shader,
      material.blend,
      scene_format,
      PipelineCache::VertexLayout::procedural,
      true
  );
  SDL_GPUGraphicsPipeline *normal_pipeline = nullptr;
  if (const auto normal = material.passes.find("normal"); normal != material.passes.end())
    normal_pipeline = pipelines_->get(normal->second.shader, alpha, scene_format);
  auto prepared = std::make_unique<PreparedMaterial>(
      PreparedMaterial{std::move(material), pipeline, normal_pipeline}
  );
  return *cache.emplace(config, std::move(prepared)).first->second;
}

void Renderer::prepare_scene(const view::SceneMaterials &materials) {
  const auto expired = [](const auto &entry) { return entry.first.expired(); };
  std::erase_if(sprite_materials_, expired);
  std::erase_if(particle_materials_, expired);
  for (const auto &sprite : materials.sprites)
    static_cast<void>(prepare_sprite(sprite));
  for (const auto &particle : materials.particles)
    static_cast<void>(prepare_particle(particle));
}

UiPass &Renderer::ui_pass() {
  if (!ui_pass_) {
    ui_pass_ = std::make_unique<UiPass>(
        device_,
        shader_registry_.find("shader:ui/sprite"),
        shader_format_,
        *pipelines_,
        SDL_GetGPUSwapchainTextureFormat(device_, window_),
        sprite_sampler_
    );
  }
  return *ui_pass_;
}

std::optional<view::AutoSteerLayout> Renderer::record_flight(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *output,
    view::Viewport drawable,
    const view::FlightDrawData &frame,
    view::AnnouncementDraw announcement
) {
  if (!output || drawable.width <= 0 || drawable.height <= 0) return std::nullopt;
  post_processor_->prepare(*textures_);
  background_pass_->prepare(*textures_);
  std::vector<const PreparedMaterial *> sprites;
  sprites.reserve(frame.sprites.size());
  for (const auto &sprite : frame.sprites)
    sprites.push_back(&prepare_sprite(sprite.visual));

  std::vector<const PreparedMaterial *> particles;
  particles.reserve(frame.particles.size());
  for (const auto &particle : frame.particles)
    particles.push_back(&prepare_particle(particle.config));

  const auto frame_width = static_cast<Uint32>(std::max(0, frame.viewport.width));
  const auto frame_height = static_cast<Uint32>(std::max(0, frame.viewport.height));
  const bool draw_geometry = frame_width > 0 && frame_height > 0;
  auto &targets = *flight_targets_;
  if (draw_geometry || !targets.scene) {
    // keep the projected extent through lighting and scale only the final composite
    const Uint32 width = std::max(1u, frame_width), height = std::max(1u, frame_height);
    const shader::CameraUniforms camera{
        {2.0f / static_cast<float>(width), -2.0f / static_cast<float>(height), -1.0f, 1.0f}
    };
    targets.resize(width, height);
    bool draw_terrain = false;
    const TerrainPass::Strips flight_strips{frame.terrain};
    const shader::Float2 world_to_view{
        static_cast<float>(std::cos(frame.orientation_rad)),
        static_cast<float>(-std::sin(frame.orientation_rad))
    };
    if (draw_geometry && !frame.terrain.empty()) {
      if (!terrain_pass_) {
        terrain_pass_ = std::make_unique<TerrainPass>(
            device_,
            materials_->prepare(
                {.material_id = "material:terrain", .settings = {}},
                material::DrawKind::terrain,
                *textures_,
                sprite_sampler_
            ),
            *pipelines_
        );
      }
      draw_terrain = terrain_pass_->upload(commands, flight_strips);
    }

    if (draw_geometry && !frame.planets.empty()) {
      if (!flight_atmosphere_) {
        flight_atmosphere_ = std::make_unique<FlightAtmospherePass>(
            device_, shader_registry_, shader_format_, *pipelines_, scene_format, sprite_sampler_
        );
      }
      flight_atmosphere_->prepare(*textures_, frame.planets, frame.viewport);
    }

    SDL_GPUColorTargetInfo normal_target{};
    normal_target.texture = targets.normal;
    normal_target.clear_color = SDL_FColor{0.5f, 0.5f, 1.0f, 1.0f};
    normal_target.load_op = SDL_GPU_LOADOP_CLEAR;
    normal_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *normal_pass = SDL_BeginGPURenderPass(commands, &normal_target, 1, nullptr);
    if (!normal_pass) throw failure("begin normal render pass");
    if (draw_terrain)
      terrain_pass_->draw(
          commands, normal_pass, camera, flight_strips, {}, uniform_scratch_, world_to_view, true
      );
    if (draw_geometry) {
      SDL_GPUGraphicsPipeline *bound_pipeline = nullptr;
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &prepared = *sprites[i];
        if (!prepared.normal_pipeline) continue;
        if (bound_pipeline != prepared.normal_pipeline) {
          bound_pipeline = prepared.normal_pipeline;
          SDL_BindGPUGraphicsPipeline(normal_pass, bound_pipeline);
        }
        bind_sprite_material(
            commands,
            normal_pass,
            prepared.material.passes.at("normal").resources,
            frame.sprites[i],
            camera,
            {},
            uniform_scratch_
        );
        SDL_DrawGPUPrimitives(normal_pass, 4, 1, 0, 0);
      }
    }
    SDL_EndGPURenderPass(normal_pass);

    std::array<SDL_GPUColorTargetInfo, directional_grid_textures.size()> grid_targets{};
    for (std::size_t i = 0; i < grid_targets.size(); ++i) {
      grid_targets[i].texture = targets.directional[i];
      grid_targets[i].load_op = SDL_GPU_LOADOP_DONT_CARE;
      grid_targets[i].store_op = SDL_GPU_STOREOP_STORE;
    }
    auto *grid_pass = SDL_BeginGPURenderPass(
        commands, grid_targets.data(), static_cast<Uint32>(grid_targets.size()), nullptr
    );
    if (!grid_pass) throw failure("begin directional grid render pass");
    const auto &grid = lighting_passes_->grid;
    SDL_BindGPUGraphicsPipeline(grid_pass, grid.pipeline);
    shader::push_uniforms(
        commands, grid.uniforms, pack_directional_grid(frame.lighting), uniform_scratch_
    );
    SDL_DrawGPUPrimitives(grid_pass, 3, 1, 0, 0);
    SDL_EndGPURenderPass(grid_pass);

    SDL_GPUColorTargetInfo light_target{};
    light_target.texture = targets.light;
    light_target.clear_color = SDL_FColor{0, 0, 0, 0};
    light_target.load_op = SDL_GPU_LOADOP_CLEAR;
    light_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *light_pass = SDL_BeginGPURenderPass(commands, &light_target, 1, nullptr);
    if (!light_pass) throw failure("begin light render pass");
    const auto &directional = lighting_passes_->directional;
    SDL_BindGPUGraphicsPipeline(light_pass, directional.pipeline);
    shader::bind_texture(light_pass, directional.normal_texture, targets.normal, sprite_sampler_);
    for (std::size_t i = 0; i < targets.directional.size(); ++i)
      shader::bind_texture(
          light_pass, directional.grid_textures[i], targets.directional[i], directional_sampler_
      );
    SDL_DrawGPUPrimitives(light_pass, 3, 1, 0, 0);
    SDL_EndGPURenderPass(light_pass);

    light_target.load_op = SDL_GPU_LOADOP_LOAD;
    light_pass = SDL_BeginGPURenderPass(commands, &light_target, 1, nullptr);
    if (!light_pass) throw failure("begin point light render pass");
    const auto &point_light = lighting_passes_->point_light;
    SDL_BindGPUGraphicsPipeline(light_pass, point_light.pipeline);
    shader::bind_texture(light_pass, point_light.normal_texture, targets.normal, sprite_sampler_);
    if (draw_geometry) {
      shader::push_uniforms(commands, point_light.camera, camera, uniform_scratch_);
      for (const auto &light : frame.lights) {
        if (!(light.outer_radius_pixels > 0.0f)) continue;
        const PointLightInputs inputs{
            {light.center_pixels.x,
             light.center_pixels.y,
             light.inner_radius_pixels,
             light.outer_radius_pixels},
            {light.falloff, light.z_offset_pixels},
            {light.color[0], light.color[1], light.color[2], 0}
        };
        shader::push_uniforms(commands, point_light.uniforms, inputs, uniform_scratch_);
        SDL_DrawGPUPrimitives(light_pass, 4, 1, 0, 0);
      }
    }
    SDL_EndGPURenderPass(light_pass);
    // legacy and final material bindings share the combined lighting texture
    const SceneLightTextures lights{targets.light, targets.light};

    SDL_GPUColorTargetInfo target{};
    target.texture = targets.scene;
    target.clear_color = SDL_FColor{0.0f, 0.0f, 0.0f, 1.0f};
    target.load_op = SDL_GPU_LOADOP_CLEAR;
    target.store_op = SDL_GPU_STOREOP_STORE;
    std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> scene_pass(
        SDL_BeginGPURenderPass(commands, &target, 1, nullptr), SDL_EndGPURenderPass
    );
    auto *pass = scene_pass.get();
    if (!pass) throw failure("SDL_BeginGPURenderPass");
    // draw the star field first so geometry draws over it; the exposure stage in
    // post fades it near the sun and reveals it in deep space.
    const auto framing = view::BackgroundFraming::make(
        frame.orientation_rad, {static_cast<int>(targets.width), static_cast<int>(targets.height)}
    );
    background_pass_->record(commands, pass, framing);
    scene_pass.reset();
    target.load_op = SDL_GPU_LOADOP_LOAD;
    SDL_GPUDepthStencilTargetInfo depth_target{};
    depth_target.texture = targets.depth;
    depth_target.clear_depth = 1.0f;
    depth_target.load_op = SDL_GPU_LOADOP_CLEAR;
    depth_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *clear_depth = SDL_BeginGPURenderPass(commands, &target, 1, &depth_target);
    if (!clear_depth) throw failure("clear flight scene depth");
    SDL_EndGPURenderPass(clear_depth);
    depth_target.load_op = SDL_GPU_LOADOP_LOAD;
    scene_pass.reset(SDL_BeginGPURenderPass(commands, &target, 1, &depth_target));
    pass = scene_pass.get();
    if (!pass) throw failure("begin flight geometry pass");
    if (draw_geometry) {
      if (draw_terrain)
        terrain_pass_->draw(
            commands, pass, camera, flight_strips, lights, uniform_scratch_, world_to_view, false
        );
      SDL_GPUGraphicsPipeline *pipeline = nullptr;
      const auto bind_pipeline = [&](const PreparedMaterial &prepared) {
        if (pipeline == prepared.pipeline) return;
        pipeline = prepared.pipeline;
        SDL_BindGPUGraphicsPipeline(pass, pipeline);
      };
      for (std::size_t i = 0; i < frame.particles.size(); ++i) {
        const auto &particle = frame.particles[i];
        const auto &prepared = *particles[i];
        bind_pipeline(prepared);
        const float size = particle.size_pixels;
        const float c = std::cos(particle.angle_rad) * size;
        const float s = std::sin(particle.angle_rad) * size;
        const shader::QuadGeometry geometry{
            {particle.center_pixels.x - 0.5f * (c + s), particle.center_pixels.y - 0.5f * (c - s)},
            {c, -s, s, c}
        };
        bind_material(
            commands,
            pass,
            prepared.material.passes.at("main").resources,
            {.quad = geometry, .camera = camera, .particle_color = &particle.color},
            lights,
            uniform_scratch_
        );
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
      for (std::size_t i = 0; i < frame.sprites.size(); ++i) {
        const auto &draw = frame.sprites[i];
        const auto &prepared = *sprites[i];
        bind_pipeline(prepared);
        bind_sprite_material(
            commands,
            pass,
            prepared.material.passes.at("main").resources,
            draw,
            camera,
            lights,
            uniform_scratch_
        );
        SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      }
    }
    scene_pass.reset();
    if (draw_geometry && !frame.planets.empty())
      flight_atmosphere_->record(
          commands, targets.scene, targets.depth, frame.planets, frame.viewport
      );
  }
  // an empty viewport can occur just before restore; reuse the last scene until a valid frame
  post_processor_->record(
      commands, targets.scene, output, targets.width, targets.height, frame.post_process
  );

  if (!draw_geometry) return std::nullopt;
  // On resize, wait for the next craft projection at the actual drawable size.
  return record_hud(
      commands,
      output,
      drawable,
      frame.hud,
      announcement,
      frame.viewport.width == drawable.width && frame.viewport.height == drawable.height,
      frame.resource_table ? &*frame.resource_table : nullptr
  );
}

void Renderer::present(
    const view::FlightDrawData &frame,
    view::AnnouncementDraw announcement,
    std::optional<view::AutoSteerLayout> *presented_auto_steer
) {
  if (presented_auto_steer) presented_auto_steer->reset();
#ifdef FLOP_RENDER_TESTING
  CaptureResources capture{device_};
#endif
  WindowFrame window_frame(device_, window_);
  auto *commands = window_frame.commands;
  Uint32 output_width = window_frame.width, output_height = window_frame.height;
  auto *output = window_frame.output;
#ifdef FLOP_RENDER_TESTING
  if (capture_) {
    output_width = capture_output_extent_[0]
                       ? capture_output_extent_[0]
                       : static_cast<Uint32>(std::max(1, frame.viewport.width));
    output_height = capture_output_extent_[1]
                        ? capture_output_extent_[1]
                        : static_cast<Uint32>(std::max(1, frame.viewport.height));
    const Uint32 bytes = capture_full_frame_
                             ? output_width * output_height * (capture_scene_ ? 8 : 4)
                         : (capture_normal_ || capture_scene_ || capture_sanitized_) ? 8
                                                                                     : 4;
    capture.create(
        SDL_GetGPUSwapchainTextureFormat(device_, window_), output_width, output_height, bytes
    );
    output = capture.texture;
  }
#endif

  auto auto_steer = record_flight(
      commands,
      output,
      {static_cast<int>(output_width), static_cast<int>(output_height)},
      frame,
      announcement
  );
#ifdef FLOP_RENDER_TESTING

  if (capture_) {
    const auto &targets = *flight_targets_;
    auto *source = capture.texture;
    if (capture_normal_) {
      source = targets.normal;
    } else if (capture_scene_) {
      source = targets.scene;
    } else if (capture_sanitized_) {
      source = post_processor_->sanitized_texture();
    }
    const auto *pixels = capture.read(
        window_frame,
        source,
        capture_full_frame_ ? output_width : 1,
        capture_full_frame_ ? output_height : 1
    );
    if (capture_scene_ && capture_full_frame_) {
      captured_scene_frame_.resize(static_cast<std::size_t>(output_width) * output_height * 4);
      std::memcpy(captured_scene_frame_.data(), pixels, captured_scene_frame_.size() * 2);
    } else if (capture_normal_ || capture_scene_ || capture_sanitized_) {
      std::memcpy(captured_normal_.data(), pixels, 8);
    } else {
      const auto format = SDL_GetGPUSwapchainTextureFormat(device_, window_);
      const bool bgra = format == SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM_SRGB;
      if (capture_full_frame_) {
        captured_frame_ = rgba_frame(pixels, output_width, output_height, bgra);
      } else {
        captured_ = {pixels[bgra ? 2 : 0], pixels[1], pixels[bgra ? 0 : 2], pixels[3]};
      }
    }
    SDL_UnmapGPUTransferBuffer(device_, capture.download);
    return;
  }
#endif

  window_frame.submit();
  if (presented_auto_steer) *presented_auto_steer = std::move(auto_steer);
}

namespace {

void append_auto_steer_sprites(
    std::vector<UiSprite> &sprites, SDL_GPUTexture *atlas, const view::AutoSteerLayout &layout
) {
  constexpr float atlas_size = 64.0f;
  // Atlas coordinates follow auto_steer_controls, with the free-direction handle first.
  constexpr std::array<Vec2d, view::auto_steer_controls.size()> idle{
      {{0, 0}, {0, 16}, {16, 16}, {0, 32}, {16, 32}, {0, 48}}
  };
  constexpr std::array<Vec2d, view::auto_steer_controls.size()> active{
      {{16, 0}, {32, 16}, {48, 16}, {32, 32}, {48, 32}, {32, 48}}
  };

  const auto &handle = layout.buttons.front();
  const Vec2d line = handle.center - layout.center;
  const double length = line.length();
  if (length > 0.0) {
    const auto axis = line / length;
    const double thickness = layout.scale;
    sprites.push_back({
        atlas,
        {static_cast<float>(layout.center.x + (line.x - length) * 0.5),
         static_cast<float>(layout.center.y + (line.y - thickness) * 0.5),
         static_cast<float>(length),
         static_cast<float>(thickness)},
        {32 / atlas_size, 0, 1 / atlas_size, 1 / atlas_size},
        {1, 1, 1, 1},
        {static_cast<float>(axis.x),
         static_cast<float>(axis.y),
         static_cast<float>(-axis.y),
         static_cast<float>(axis.x)},
    });
  }

  for (auto slot = view::auto_steer_front_to_back.rbegin();
       slot != view::auto_steer_front_to_back.rend();
       ++slot) {
    const auto i = *slot;
    const auto &button = layout.buttons[i];
    if (button.size <= 0) continue;
    const auto tile = button.active || button.hovered ? active[i] : idle[i];
    const float size = static_cast<float>(button.size);
    sprites.push_back({
        atlas,
        {static_cast<float>(button.center.x - size * 0.5),
         static_cast<float>(button.center.y - size * 0.5),
         size,
         size},
        {static_cast<float>(tile.x) / atlas_size,
         static_cast<float>(tile.y) / atlas_size,
         16 / atlas_size,
         16 / atlas_size},
        {1, 1, 1, 1},
        {1, 0, 0, 1},
        button.hovered && !button.active ? 0.5f : 1.0f,
    });
  }
}

} // namespace

std::optional<view::AutoSteerLayout> Renderer::record_hud(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *output,
    view::Viewport drawable,
    const view::HudDrawData &hud,
    view::AnnouncementDraw announcement,
    bool layout_current,
    const view::ResourceTableDraw *resource_table
) {
  const auto grid = view::UiGrid::make(drawable);
  if (!grid) return std::nullopt;

  std::optional<view::AutoSteerLayout> auto_steer;
  if (layout_current && hud.auto_steer)
    auto_steer =
        view::layout_auto_steer(*hud.auto_steer, hud.auto_steer_appearance, drawable, *grid);

  std::vector<UiSprite> sprites;
  if (auto_steer)
    append_auto_steer_sprites(
        sprites, textures_->get("assets/shared/ui/directions.png", ColorSpace::srgb), *auto_steer
    );
  auto *font = hud.text.empty() && !resource_table && announcement.text.empty()
                   ? nullptr
                   : textures_->get("assets/shared/ui/font7x9.png", ColorSpace::srgb);
  for (const auto &draw : hud.text) {
    const auto run = view::font7x9::layout(draw.text);
    const Vec2d anchor = view::hud_text_position(draw, *grid);
    append_text_sprites(sprites, font, run, anchor + Vec2d{1, 1}, grid->extent, {0, 0, 0, 0.85f});
    append_text_sprites(sprites, font, run, anchor, grid->extent, draw.tint);
  }
  append_announcement_sprites(sprites, font, grid->extent, announcement);
  if (const auto *table = resource_table) {
    // The FlightScene table is anchored at the lower left in UI texels.
    constexpr double inset = 8, heading_height = 12, row_height = 10, spacing = 2, column_gap = 12;
    const auto position = [&](double x, double y) {
      return Vec2d{x, grid->extent.height - std::round(y)};
    };
    double y = inset + heading_height + (row_height + spacing) * table->rows.size();
    append_text_sprites(
        sprites, font, view::font7x9::layout(table->heading), position(inset, y), grid->extent
    );
    // The row labels use TMP middle alignment, which puts the glyph tops half a texel above the
    // row.
    y -= heading_height + spacing - 0.5;
    for (const auto &row : table->rows) {
      const auto name = view::font7x9::layout(row.name);
      append_text_sprites(sprites, font, name, position(inset, y), grid->extent);
      append_text_sprites(
          sprites,
          font,
          view::font7x9::layout(row.amount),
          position(inset + name.extent.x + column_gap, y),
          grid->extent
      );
      y -= row_height + spacing;
    }
  }
  if (sprites.empty()) return std::nullopt;

  auto &ui = ui_pass();
  ui.rasterize(commands, *grid, drawable, sprites);
  SDL_GPUColorTargetInfo target{};
  target.texture = output;
  target.load_op = SDL_GPU_LOADOP_LOAD;
  target.store_op = SDL_GPU_STOREOP_STORE;
  auto *pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!pass) throw failure("begin HUD composite");
  const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> overlay{
      pass, SDL_EndGPURenderPass
  };
  ui.composite(commands, pass, *grid, drawable);
  return auto_steer;
}

void Renderer::prepare_map(
    const view::MapDrawData &map, std::span<const config::BodyVisualConfig> visuals
) {
  if (!map_pass_) {
    map_pass_ = std::make_unique<MapPass>(
        device_,
        shader_registry_,
        shader_format_,
        *pipelines_,
        SDL_GetGPUSwapchainTextureFormat(device_, window_),
        sprite_sampler_
    );
  }
  map_pass_->prepare(*textures_, map, visuals);
}

std::optional<view::PresentedMap> Renderer::present_map(
    const view::MapViewSnapshot &frame_data,
    const view::MapViewport &map_viewport,
    view::Viewport logical,
    const view::PostProcessSettings &settings,
    std::span<const config::BodyVisualConfig> visuals,
    const view::FlightDrawData *flight,
    const view::HudDrawData &map_hud,
    view::AnnouncementDraw announcement,
    std::optional<view::AutoSteerLayout> *presented_auto_steer
) {
  if (presented_auto_steer) presented_auto_steer->reset();
  const auto &map = frame_data.draw;
  if (map.viewport.width <= 0 || map.viewport.height <= 0) return std::nullopt;
  prepare_map(map, visuals);
  WindowFrame frame(device_, window_);
  if (!frame.output || frame.width == 0 || frame.height == 0) return std::nullopt;
  const view::Viewport drawable{static_cast<int>(frame.width), static_cast<int>(frame.height)};
  const auto viewport = map_viewport.with_drawable(drawable);
  std::optional<view::AutoSteerLayout> auto_steer;
  if (flight) auto_steer = record_flight(frame.commands, frame.output, drawable, *flight, {});
  const auto &editor = frame_data.maneuver.editor;
  // frame the star field for the full map from its projection, in the map scene
  // viewport. The map post-process exposure then fades or reveals it.
  background_pass_->prepare(*textures_);
  const auto &map_projection = frame_data.projection;
  const auto map_background =
      view::BackgroundFraming::make(map_projection.orientation_rad, map.viewport);
  auto labels = map_pass_->record(
      frame.commands,
      frame.output,
      map,
      viewport,
      settings,
      ui_pass(),
      editor && viewport.covers_drawable() ? &*editor : nullptr,
      background_pass_.get(),
      map_background
  );
  // Put announcements above either map presentation. The inset covers part of flight UI, so
  // recording the announcement with flight would hide it under the map.
  if (viewport.covers_drawable()) {
    auto_steer = record_hud(frame.commands, frame.output, drawable, map_hud, announcement);
  } else {
    // The inset shares the map scene and labels, but only the full map owns a HUD.
    const view::HudDrawData no_hud{};
    static_cast<void>(
        record_hud(frame.commands, frame.output, drawable, no_hud, announcement, false)
    );
  }
  frame.submit();
  if (presented_auto_steer) *presented_auto_steer = std::move(auto_steer);
  return view::PresentedMap{
      viewport, logical, frame_data.projection, frame_data.camera_position_meters, std::move(labels)
  };
}
#ifdef FLOP_RENDER_TESTING
std::vector<std::uint8_t> Renderer::readback_map(
    const view::MapDrawData &map,
    const view::PostProcessSettings &settings,
    std::span<const config::BodyVisualConfig> visuals,
    std::optional<view::MapViewport> region
) {
  const auto viewport = region.value_or(view::MapViewport::full(map.viewport, map.viewport));
  if (viewport.drawable.width <= 0 || viewport.drawable.height <= 0)
    throw std::invalid_argument("empty map capture");
  prepare_map(map, visuals);
  const Uint32 width = viewport.drawable.width, height = viewport.drawable.height;
  const auto format = SDL_GetGPUSwapchainTextureFormat(device_, window_);
  CaptureResources capture{device_};
  capture.create(format, width, height, width * height * 4);
  WindowFrame frame(device_, window_);
  if (!viewport.covers_drawable()) {
    SDL_GPUColorTargetInfo target{};
    target.texture = capture.texture;
    target.clear_color = {0, 0, 0, 1};
    target.load_op = SDL_GPU_LOADOP_CLEAR;
    target.store_op = SDL_GPU_STOREOP_STORE;
    auto *pass = SDL_BeginGPURenderPass(frame.commands, &target, 1, nullptr);
    if (!pass) throw failure("clear map capture");
    SDL_EndGPURenderPass(pass);
  }
  map_pass_->record(frame.commands, capture.texture, map, viewport, settings, ui_pass());
  const auto *pixels = capture.read(frame, capture.texture, width, height);
  auto result =
      rgba_frame(pixels, width, height, format == SDL_GPU_TEXTUREFORMAT_B8G8R8A8_UNORM_SRGB);
  SDL_UnmapGPUTransferBuffer(device_, capture.download);
  return result;
}

std::array<std::uint8_t, 4> Renderer::readback_pixel(
    const view::FlightDrawData &frame, std::array<unsigned, 2> output_extent
) {
  capture_ = true;
  capture_output_extent_ = output_extent;

  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_output_extent_ = {};
    throw;
  }
  capture_ = false;
  capture_output_extent_ = {};
  return captured_;
}
std::vector<std::uint8_t> Renderer::readback_frame(const view::FlightDrawData &frame) {
  capture_ = true;
  capture_full_frame_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_full_frame_ = false;
    throw;
  }
  capture_ = false;
  capture_full_frame_ = false;
  return std::exchange(captured_frame_, {});
}

std::array<std::uint16_t, 4> Renderer::readback_normal(const view::FlightDrawData &frame) {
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
std::array<std::uint16_t, 4> Renderer::readback_scene(const view::FlightDrawData &frame) {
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
std::vector<std::uint16_t> Renderer::readback_scene_frame(const view::FlightDrawData &frame) {
  capture_ = true;
  capture_full_frame_ = true;
  capture_scene_ = true;
  try {
    present(frame);
  } catch (...) {
    capture_ = false;
    capture_full_frame_ = false;
    capture_scene_ = false;
    throw;
  }
  capture_ = false;
  capture_full_frame_ = false;
  capture_scene_ = false;
  return std::exchange(captured_scene_frame_, {});
}
std::array<std::uint16_t, 4> Renderer::readback_sanitized(const view::FlightDrawData &frame) {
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
