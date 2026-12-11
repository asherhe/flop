#include "flop/render/map_pass.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

#include "flop/render/pipeline_cache.hpp"
#include "flop/render/planet_pass.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/map_viewport.hpp"

namespace flop::render {
namespace {

constexpr auto scene_format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr material::BlendState opaque{{}, {}, false};
constexpr material::BlendState alpha{
    {material::BlendFactor::src_alpha, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};
constexpr float soi_opacity = 5.0f / 255.0f;
constexpr shader::Float4 craft_trajectory_color{0.33f, 0.68f, 0.88f, 1.0f};
constexpr float icon_tile_size = 16.0f;
constexpr float icon_atlas_size = 256.0f;

enum class ShapeKind { disc, diamond };

struct Shape {
  shader::Float4 bounds;
  shader::Float4 silhouette;
  shader::Float4 color;
};

struct UiSprite {
  shader::Float4 bounds;
  shader::Float4 uv_rect;
  shader::Float4 tint;
};

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

shader::CameraUniforms camera_uniforms(view::Viewport pixels) {
  return {
      {2.0f / static_cast<float>(pixels.width),
       -2.0f / static_cast<float>(pixels.height),
       -1.0f,
       1.0f}
  };
}

shader::CameraUniforms map_camera(const view::MapViewport &viewport) {
  const auto &source = viewport.source;
  const auto &destination = viewport.destination;
  const double sx = 2.0 * destination.width / source.width / viewport.drawable.width;
  const double sy = -2.0 * destination.height / source.height / viewport.drawable.height;
  return {{
      static_cast<float>(sx),
      static_cast<float>(sy),
      static_cast<float>(2.0 * destination.x / viewport.drawable.width - 1.0 - sx * source.x),
      static_cast<float>(1.0 - 2.0 * destination.y / viewport.drawable.height - sy * source.y),
  }};
}

using TrajectoryVertex = std::array<float, 2>;

struct LineLayer {
  std::span<const std::vector<Vec2d>> strips;
  shader::Float4 color;
};

struct TrajectoryStyle {
  shader::Float4 color;
};

struct TrajectoryBuffers {
  explicit TrajectoryBuffers(SDL_GPUDevice *device) : device(device) {}
  TrajectoryBuffers(const TrajectoryBuffers &) = delete;
  TrajectoryBuffers &operator=(const TrajectoryBuffers &) = delete;
  ~TrajectoryBuffers() {
    if (vertices) SDL_ReleaseGPUBuffer(device, vertices);
    if (transfer) SDL_ReleaseGPUTransferBuffer(device, transfer);
  }

  void reserve(Uint32 bytes) {
    if (bytes <= capacity) return;
    TrajectoryBuffers replacement(device);
    const SDL_GPUBufferCreateInfo buffer_info{SDL_GPU_BUFFERUSAGE_VERTEX, bytes, 0};
    replacement.vertices = SDL_CreateGPUBuffer(device, &buffer_info);
    if (!replacement.vertices) throw failure("create trajectory vertex buffer");
    const SDL_GPUTransferBufferCreateInfo transfer_info{
        SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD, bytes, 0
    };
    replacement.transfer = SDL_CreateGPUTransferBuffer(device, &transfer_info);
    if (!replacement.transfer) throw failure("create trajectory transfer buffer");
    std::swap(vertices, replacement.vertices);
    std::swap(transfer, replacement.transfer);
    capacity = bytes;
  }

  bool upload(SDL_GPUCommandBuffer *commands, std::span<const LineLayer> layers) {
    constexpr auto max_vertices = std::numeric_limits<Uint32>::max() / sizeof(TrajectoryVertex);
    std::size_t count = 0;
    for (const auto &layer : layers) {
      for (const auto &strip : layer.strips) {
        if (strip.size() < 3) continue;
        if (strip.size() > max_vertices - count)
          throw std::length_error("trajectory vertex buffer");
        count += strip.size();
      }
    }
    if (count == 0) return false;
    const auto bytes = static_cast<Uint32>(count * sizeof(TrajectoryVertex));
    reserve(bytes);

    auto *vertex =
        static_cast<TrajectoryVertex *>(SDL_MapGPUTransferBuffer(device, transfer, true));
    if (!vertex) throw failure("map trajectory transfer buffer");
    for (const auto &layer : layers) {
      for (const auto &strip : layer.strips) {
        if (strip.size() < 3) continue;
        for (const auto point : strip) {
          *vertex++ = {static_cast<float>(point.x), static_cast<float>(point.y)};
        }
      }
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);
    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy) throw failure("begin trajectory upload");
    const SDL_GPUTransferBufferLocation source{transfer, 0};
    const SDL_GPUBufferRegion destination{vertices, 0, bytes};
    SDL_UploadToGPUBuffer(copy, &source, &destination, true);
    SDL_EndGPUCopyPass(copy);
    return true;
  }

  SDL_GPUDevice *device;
  SDL_GPUBuffer *vertices{};
  SDL_GPUTransferBuffer *transfer{};
  Uint32 capacity{};
};

} // namespace

struct MapPass::Drawing {
  SDL_GPUGraphicsPipeline *body_pipeline;
  SDL_GPUGraphicsPipeline *ui_pipeline;
  SDL_GPUGraphicsPipeline *soi_pipeline;
  SDL_GPUGraphicsPipeline *trajectory_pipeline;
  SDL_GPUGraphicsPipeline *icon_pipeline;
  shader::UniformBuffer<shader::CameraUniforms> camera;
  shader::UniformBuffer<shader::CameraUniforms> trajectory_projection;
  shader::UniformBuffer<TrajectoryStyle> trajectory_style;
  shader::UniformBuffer<Shape> shape;
  shader::UniformBuffer<shader::CameraUniforms> icon_camera;
  shader::UniformBuffer<UiSprite> icon;
  shader::TextureSlot icon_slot;
  SDL_GPUSampler *icon_sampler;
  SDL_GPUTexture *icon_atlas;
  std::unique_ptr<TrajectoryBuffers> trajectory;
  std::vector<std::byte> scratch;

  void draw(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      view::Viewport viewport,
      Vec2d center,
      double radius,
      ShapeKind kind,
      shader::Float4 color
  ) {
    if (!is_finite(center) || !std::isfinite(radius) || radius <= 0) return;
    // clip the quad while the projected geometry is still in double
    const double left = std::max(0.0, center.x - radius);
    const double top = std::max(0.0, center.y - radius);
    const double right = std::min(static_cast<double>(viewport.width), center.x + radius);
    const double bottom = std::min(static_cast<double>(viewport.height), center.y + radius);
    if (right <= left || bottom <= top) return;
    const Shape inputs{
        {static_cast<float>(left),
         static_cast<float>(top),
         static_cast<float>(right - left),
         static_cast<float>(bottom - top)},
        {static_cast<float>(center.x),
         static_cast<float>(center.y),
         static_cast<float>(radius),
         static_cast<float>(kind)},
        color
    };
    shader::push_uniforms(commands, shape, inputs, scratch);
    SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
  }
};

MapPass::MapPass(
    SDL_GPUDevice *device,
    const shader::ShaderRegistry &shaders,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat output_format,
    SDL_GPUSampler *nearest_sampler
) :
    device_(device), planets_(
                         std::make_unique<PlanetPass>(
                             device, shaders, format, pipelines, scene_format, nearest_sampler
                         )
                     ),
    post_process_(device, shaders, pipelines, output_format, nearest_sampler) {
  const auto &shader = shaders.find("shader:map/shape");
  const auto &trajectory = shaders.find("shader:map/trajectory");
  const auto &icon = shaders.find("shader:ui/sprite");
  const auto camera_binding = [format](const shader::Shader &program) {
    return shader::prepare_uniform_buffer<shader::CameraUniforms>(
        program,
        format,
        "Camera",
        {{"pixel_to_clip",
          shader::uniform_source<shader::CameraUniforms, &shader::CameraUniforms::pixel_to_clip>()}}
    );
  };
  drawing_ = std::make_unique<Drawing>(Drawing{
      pipelines.get(shader, opaque, scene_format),
      pipelines.get(shader, opaque, output_format),
      pipelines.get(shader, alpha, output_format),
      pipelines.get(trajectory, opaque, output_format, PipelineCache::VertexLayout::position_xy),
      pipelines.get(icon, alpha, output_format),
      camera_binding(shader),
      camera_binding(trajectory),
      shader::prepare_uniform_buffer<TrajectoryStyle>(
          trajectory,
          format,
          "TrajectoryStyle",
          {{"trajectory_color", shader::uniform_source<TrajectoryStyle, &TrajectoryStyle::color>()}}
      ),
      shader::prepare_uniform_buffer<Shape>(
          shader,
          format,
          "MapShape",
          {{"bounds", shader::uniform_source<Shape, &Shape::bounds>()},
           {"silhouette", shader::uniform_source<Shape, &Shape::silhouette>()},
           {"shape_color", shader::uniform_source<Shape, &Shape::color>()}}
      ),
      camera_binding(icon),
      shader::prepare_uniform_buffer<UiSprite>(
          icon,
          format,
          "UiSprite",
          {{"bounds", shader::uniform_source<UiSprite, &UiSprite::bounds>()},
           {"uv_rect", shader::uniform_source<UiSprite, &UiSprite::uv_rect>()},
           {"tint", shader::uniform_source<UiSprite, &UiSprite::tint>()}}
      ),
      shader::find_texture_slot(icon, format, "atlas"),
      nearest_sampler,
      nullptr,
      std::make_unique<TrajectoryBuffers>(device),
      {}
  });
}

MapPass::~MapPass() {
  if (scene_) SDL_ReleaseGPUTexture(device_, scene_);
}

void MapPass::prepare(
    TextureCache &textures,
    const view::MapDrawData &map,
    std::span<const config::BodyVisualConfig> visuals
) {
  post_process_.prepare(textures);
  planets_->prepare(textures, map, visuals);
  if (!drawing_->icon_atlas)
    drawing_->icon_atlas = textures.get("assets/shared/ui/icons.png", ColorSpace::srgb);
}

void MapPass::resize(view::Viewport viewport) {
  if (scene_ && extent_.width == viewport.width && extent_.height == viewport.height) return;
  SDL_GPUTextureCreateInfo info{};
  info.type = SDL_GPU_TEXTURETYPE_2D;
  info.format = scene_format;
  info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
  info.width = static_cast<Uint32>(viewport.width);
  info.height = static_cast<Uint32>(viewport.height);
  info.layer_count_or_depth = info.num_levels = 1;
  info.sample_count = SDL_GPU_SAMPLECOUNT_1;
  auto *replacement = SDL_CreateGPUTexture(device_, &info);
  if (!replacement) throw failure("create map scene texture");
  if (scene_) SDL_ReleaseGPUTexture(device_, scene_);
  scene_ = replacement;
  extent_ = viewport;
}

void MapPass::record(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *output,
    const view::MapDrawData &map,
    const view::MapViewport &viewport,
    const view::PostProcessSettings &settings
) {
  resize(map.viewport);
  SDL_GPUColorTargetInfo target{};
  target.texture = scene_;
  target.clear_color = {0.0005f, 0.0005f, 0.0005f, 1.0f};
  target.load_op = SDL_GPU_LOADOP_CLEAR;
  target.store_op = SDL_GPU_STOREOP_STORE;
  auto *body_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!body_pass) throw failure("begin map body pass");
  std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> bodies{
      body_pass, SDL_EndGPURenderPass
  };
  SDL_BindGPUGraphicsPipeline(body_pass, drawing_->body_pipeline);
  shader::push_uniforms(
      commands, drawing_->camera, camera_uniforms(map.viewport), drawing_->scratch
  );
  for (const auto &body : map.bodies) {
    if (planets_->can_draw(body)) continue;
    const shader::Float4 color = body.root ? shader::Float4{2.0f, 1.35f, 0.53f, 1.0f}
                                           : shader::Float4{
                                                 0.14f * body.sun_intensity,
                                                 0.32f * body.sun_intensity,
                                                 0.52f * body.sun_intensity,
                                                 1.0f
                                             };
    drawing_->draw(
        commands,
        body_pass,
        map.viewport,
        body.center_pixels,
        body.radius_pixels,
        ShapeKind::disc,
        color
    );
  }
  bodies.reset();
  planets_->record(commands, scene_, map);

  post_process_.record(
      commands,
      scene_,
      output,
      static_cast<Uint32>(extent_.width),
      static_cast<Uint32>(extent_.height),
      settings
  );
  const std::array layers{
      LineLayer{map.body_orbit_strips, {0.29f, 0.39f, 0.51f, 1.0f}},
      LineLayer{map.trajectory_strips, craft_trajectory_color},
  };
  const bool has_trajectory = drawing_->trajectory->upload(commands, layers);
  if (!has_trajectory && map.spheres_of_influence.empty() && map.craft_symbols.empty() &&
      map.orbit_markers.empty())
    return;

  target.texture = output;
  target.load_op = SDL_GPU_LOADOP_LOAD;
  auto *ui_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!ui_pass) throw failure("begin map overlay pass");
  const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> overlay{
      ui_pass, SDL_EndGPURenderPass
  };
  const auto &destination = viewport.destination;
  const SDL_Rect clip{destination.x, destination.y, destination.width, destination.height};
  SDL_SetGPUScissor(ui_pass, &clip);
  const auto projection = map_camera(viewport);
  if (!map.spheres_of_influence.empty()) {
    SDL_BindGPUGraphicsPipeline(ui_pass, drawing_->soi_pipeline);
    shader::push_uniforms(commands, drawing_->camera, projection, drawing_->scratch);
    for (const auto &soi : map.spheres_of_influence) {
      drawing_->draw(
          commands,
          ui_pass,
          map.viewport,
          soi.center_pixels,
          soi.radius_pixels,
          ShapeKind::disc,
          {1.0f, 1.0f, 1.0f, soi_opacity * static_cast<float>(soi.visibility)}
      );
    }
  }
  if (has_trajectory) {
    SDL_BindGPUGraphicsPipeline(ui_pass, drawing_->trajectory_pipeline);
    shader::push_uniforms(commands, drawing_->trajectory_projection, projection, drawing_->scratch);
    const SDL_GPUBufferBinding binding{drawing_->trajectory->vertices, 0};
    SDL_BindGPUVertexBuffers(ui_pass, 0, &binding, 1);
    Uint32 first = 0;
    for (const auto &layer : layers) {
      if (layer.strips.empty()) continue;
      shader::push_uniforms(
          commands, drawing_->trajectory_style, TrajectoryStyle{layer.color}, drawing_->scratch
      );
      for (const auto &strip : layer.strips) {
        if (strip.size() < 3) continue;
        const auto count = static_cast<Uint32>(strip.size());
        SDL_DrawGPUPrimitives(ui_pass, count, 1, first, 0);
        first += count;
      }
    }
  }
  const auto drawable_camera = camera_uniforms(viewport.drawable);
  if (!map.orbit_markers.empty()) {
    SDL_BindGPUGraphicsPipeline(ui_pass, drawing_->icon_pipeline);
    shader::push_uniforms(commands, drawing_->icon_camera, drawable_camera, drawing_->scratch);
    shader::bind_texture(
        ui_pass, drawing_->icon_slot, drawing_->icon_atlas, drawing_->icon_sampler
    );
    const float icon_extent =
        icon_tile_size *
        std::ceil(std::min(viewport.drawable.width / 1000.0f, viewport.drawable.height / 800.0f));
    const auto draw_icon = [&](float x, float y, float tile_x, shader::Float4 tint) {
      // Unity's POI row is y=208 from the bottom of the 256-pixel atlas.
      constexpr float row = (icon_atlas_size - 208.0f - icon_tile_size) / icon_atlas_size;
      constexpr float span = icon_tile_size / icon_atlas_size;
      const UiSprite sprite{
          {x, y, icon_extent, icon_extent}, {tile_x / icon_atlas_size, row, span, span}, tint
      };
      shader::push_uniforms(commands, drawing_->icon, sprite, drawing_->scratch);
      SDL_DrawGPUPrimitives(ui_pass, 4, 1, 0, 0);
    };
    for (const auto &marker : map.orbit_markers) {
      const auto display = viewport.to_drawable(marker.anchor_pixels);
      if (!display) continue;
      const float left = static_cast<float>(std::round(display->x)) - icon_extent * 0.5f;
      const float y = static_cast<float>(std::round(display->y));
      switch (marker.kind) {
      case view::OrbitMarkerKind::periapsis:
      case view::OrbitMarkerKind::apoapsis: {
        const float top = y - icon_extent;
        const float tile_x = marker.kind == view::OrbitMarkerKind::periapsis ? 16.0f : 32.0f;
        draw_icon(left, top, 0.0f, craft_trajectory_color);
        draw_icon(left, top, tile_x, {1.0f, 1.0f, 1.0f, 1.0f});
        break;
      }
      case view::OrbitMarkerKind::soi_capture:
        draw_icon(left, y - icon_extent * 0.5f, 48.0f, craft_trajectory_color);
        break;
      case view::OrbitMarkerKind::soi_escape:
        draw_icon(left, y - icon_extent * 0.5f, 64.0f, craft_trajectory_color);
        break;
      }
    }
  }
  SDL_BindGPUGraphicsPipeline(ui_pass, drawing_->ui_pipeline);
  shader::push_uniforms(commands, drawing_->camera, drawable_camera, drawing_->scratch);
  const SDL_Rect full{0, 0, viewport.drawable.width, viewport.drawable.height};
  SDL_SetGPUScissor(ui_pass, &full);
  for (const auto pixels : map.craft_symbols) {
    const auto display = viewport.to_drawable(pixels);
    if (!display) continue;
    const Vec2d center{std::floor(display->x) + 0.5, std::floor(display->y) + 0.5};
    drawing_->draw(
        commands,
        ui_pass,
        viewport.drawable,
        center,
        4.5,
        ShapeKind::diamond,
        {0.55f, 0.93f, 1.0f, 1.0f}
    );
  }
}

} // namespace flop::render
