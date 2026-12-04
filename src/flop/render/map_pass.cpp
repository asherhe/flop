#include "flop/render/map_pass.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/map_viewport.hpp"

namespace flop::render {
namespace {

constexpr auto scene_format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr material::BlendState opaque{{}, {}, false};

struct Shape {
  shader::Float4 bounds;
  shader::Float4 silhouette;
  shader::Float4 color;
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

} // namespace

struct MapPass::Drawing {
  SDL_GPUGraphicsPipeline *body_pipeline;
  SDL_GPUGraphicsPipeline *ui_pipeline;
  shader::UniformBuffer<shader::CameraUniforms> camera;
  shader::UniformBuffer<Shape> shape;
  std::vector<std::byte> scratch;

  void draw(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      view::Viewport viewport,
      Vec2d center,
      double radius,
      bool diamond,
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
         diamond ? 1.0f : 0.0f},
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
) : device_(device), post_process_(device, shaders, pipelines, output_format, nearest_sampler) {
  const auto &shader = shaders.find("shader:map/shape");
  drawing_ = std::make_unique<Drawing>(Drawing{
      pipelines.get(shader, opaque, scene_format),
      pipelines.get(shader, opaque, output_format),
      shader::prepare_uniform_buffer<shader::CameraUniforms>(
          shader,
          format,
          "Camera",
          {{"pixel_to_clip",
            shader::uniform_source<
                shader::CameraUniforms,
                &shader::CameraUniforms::pixel_to_clip>()}}
      ),
      shader::prepare_uniform_buffer<Shape>(
          shader,
          format,
          "MapShape",
          {{"bounds", shader::uniform_source<Shape, &Shape::bounds>()},
           {"silhouette", shader::uniform_source<Shape, &Shape::silhouette>()},
           {"shape_color", shader::uniform_source<Shape, &Shape::color>()}}
      ),
      {}
  });
}

MapPass::~MapPass() {
  if (scene_) SDL_ReleaseGPUTexture(device_, scene_);
}

void MapPass::prepare(TextureCache &textures) {
  post_process_.prepare(textures);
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
  target.clear_color = {0.005f, 0.009f, 0.018f, 1.0f};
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
    const shader::Float4 color = body.root ? shader::Float4{2.0f, 1.35f, 0.53f, 1.0f}
                                           : shader::Float4{0.14f, 0.32f, 0.52f, 1.0f};
    drawing_->draw(
        commands, body_pass, map.viewport, body.center_pixels, body.radius_pixels, false, color
    );
  }
  bodies.reset();

  post_process_.record(
      commands,
      scene_,
      output,
      static_cast<Uint32>(extent_.width),
      static_cast<Uint32>(extent_.height),
      settings
  );
  if (map.craft_symbols.empty()) return;

  target.texture = output;
  target.load_op = SDL_GPU_LOADOP_LOAD;
  auto *ui_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!ui_pass) throw failure("begin map overlay pass");
  const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> overlay{
      ui_pass, SDL_EndGPURenderPass
  };
  SDL_BindGPUGraphicsPipeline(ui_pass, drawing_->ui_pipeline);
  shader::push_uniforms(
      commands, drawing_->camera, camera_uniforms(viewport.drawable), drawing_->scratch
  );
  for (const auto pixels : map.craft_symbols) {
    const auto display = viewport.to_drawable(pixels);
    if (!display) continue;
    const Vec2d center{std::floor(display->x) + 0.5, std::floor(display->y) + 0.5};
    drawing_->draw(
        commands, ui_pass, viewport.drawable, center, 4.5, true, {0.55f, 0.93f, 1.0f, 1.0f}
    );
  }
}

} // namespace flop::render
