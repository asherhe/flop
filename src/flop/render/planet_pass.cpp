#include "flop/render/planet_pass.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

#include "flop/config/body_visual_config.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/planet_grid.hpp"

namespace flop::render {
namespace {

constexpr material::BlendState opaque{.enabled = false};
constexpr material::BlendState alpha{
    {material::BlendFactor::src_alpha, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};

struct Surface {
  shader::Float4 disc;
  shader::Float4 sun_direction;
  float albedo_gain;
  shader::Float4 surface_axes;
};

struct Composite {
  shader::Float4 bounds;
  shader::Float4 source_extent;
};

constexpr material::BlendState atmosphere_blend{
    {material::BlendFactor::one, material::BlendFactor::one},
    {material::BlendFactor::zero, material::BlendFactor::one}
};

struct Atmosphere {
  shader::Float4 disc;    // center in pixels, inverse pixel radius, normalized atmosphere radius
  shader::Float4 grid;    // surface target origin and extent in texels
  shader::Float4 sun;     // xy direction, intensity, display pixels per texel
  shader::Float4 density; // normalized inverse scale heights and Mie asymmetry
  shader::Float4 rayleigh;
  shader::Float4 mie;
};

struct Scattering {
  double height;
  float rayleigh_height, mie_height, mie_g;
  shader::Float4 rayleigh, mie;
};

Scattering scattering(const config::AtmosphereVisualConfig &config) {
  const auto number = [&](const char *name, float fallback) {
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return fallback;
    const float value = YAML::Load(field->second.value).as<float>();
    if (!std::isfinite(value)) throw std::runtime_error(std::string("invalid atmosphere ") + name);
    return value;
  };
  const auto coefficient = [&](const char *name) {
    shader::Float4 result{};
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return result;
    const auto values = YAML::Load(field->second.value);
    if (!values.IsSequence() || values.size() < 3)
      throw std::runtime_error(std::string("expected three atmosphere coefficients for ") + name);
    for (int i = 0; i < 3; ++i) {
      const auto value = values[i].as<float>();
      if (!std::isfinite(value) || value < 0.0f)
        throw std::runtime_error(std::string("invalid atmosphere coefficient for ") + name);
      result[i] = static_cast<float>(value * config.sea_level_pressure_atm);
    }
    return result;
  };
  return {
      config.height_meters,
      std::max(
          1.0f, number("_RayleighScaleHeight", static_cast<float>(config.scale_height_meters))
      ),
      std::max(1.0f, number("_MieScaleHeight", static_cast<float>(config.scale_height_meters))),
      std::clamp(number("_MiePhaseG", 0.0f), -0.99f, 0.99f),
      coefficient("_RayleighScatteringCoeff"),
      coefficient("_MieScatteringCoeff")
  };
}

struct SurfaceMaterial {
  SDL_GPUTexture *albedo;
  SDL_GPUTexture *normal;
  SDL_GPUTexture *specular;
  SDL_GPUTexture *night_lights;
  float albedo_gain;
  std::optional<Scattering> atmosphere;
};

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

} // namespace

struct PlanetPass::Drawing {
  SDL_GPUDevice *device;
  SDL_GPUTextureFormat format;
  SDL_GPUSampler *sampler;
  SDL_GPUGraphicsPipeline *surface_pipeline;
  SDL_GPUGraphicsPipeline *composite_pipeline;
  shader::UniformBuffer<Surface> surface;
  shader::UniformBuffer<shader::CameraUniforms> camera;
  shader::UniformBuffer<Composite> composite;
  shader::TextureSlot albedo;
  shader::TextureSlot normal;
  shader::TextureSlot specular;
  shader::TextureSlot night_lights;
  shader::TextureSlot layer;
  std::unordered_map<std::string, SurfaceMaterial> materials{};
  std::vector<std::byte> scratch{};
  SDL_GPUTexture *target{};
  SDL_GPUGraphicsPipeline *atmosphere_pipeline{};
  shader::UniformBuffer<Atmosphere> atmosphere;
  shader::TextureSlot atmosphere_layer;
  view::Viewport target_extent{};
  bool prepared{};

  void resize(view::Viewport scene_extent) {
    // Allow a partly visible texel at both ends of a fractional crop.
    const auto capacity = [](int pixels) {
      return static_cast<int>(std::ceil(pixels / view::PlanetGrid::pixels_per_texel)) + 1;
    };
    const view::Viewport extent{capacity(scene_extent.width), capacity(scene_extent.height)};
    if (target && target_extent.width == extent.width && target_extent.height == extent.height)
      return;
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = format;
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    info.width = static_cast<Uint32>(extent.width);
    info.height = static_cast<Uint32>(extent.height);
    info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    auto *replacement = SDL_CreateGPUTexture(device, &info);
    if (!replacement) throw failure("create planet target");
    if (target) SDL_ReleaseGPUTexture(device, target);
    target = replacement;
    target_extent = extent;
  }
};

PlanetPass::PlanetPass(
    SDL_GPUDevice *device,
    const shader::ShaderRegistry &shaders,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat scene_format,
    SDL_GPUSampler *nearest_sampler
) {
  const auto &surface = shaders.find("shader:planet/surface");
  const auto &composite = shaders.find("shader:planet/composite");
  drawing_ = std::make_unique<Drawing>(Drawing{
      device,
      scene_format,
      nearest_sampler,
      pipelines.get(surface, opaque, scene_format),
      pipelines.get(composite, alpha, scene_format),
      shader::prepare_uniform_buffer<Surface>(
          surface,
          format,
          "PlanetSurface",
          {{"disc", shader::uniform_source<Surface, &Surface::disc>()},
           {"sun_direction", shader::uniform_source<Surface, &Surface::sun_direction>()},
           {"albedo_gain", shader::uniform_source<Surface, &Surface::albedo_gain>()},
           {"surface_axes", shader::uniform_source<Surface, &Surface::surface_axes>()}}
      ),
      shader::prepare_uniform_buffer<shader::CameraUniforms>(
          composite,
          format,
          "Camera",
          {{"pixel_to_clip",
            shader::uniform_source<
                shader::CameraUniforms,
                &shader::CameraUniforms::pixel_to_clip>()}}
      ),
      shader::prepare_uniform_buffer<Composite>(
          composite,
          format,
          "PlanetComposite",
          {{"bounds", shader::uniform_source<Composite, &Composite::bounds>()},
           {"source_extent", shader::uniform_source<Composite, &Composite::source_extent>()}}
      ),
      shader::find_texture_slot(surface, format, "albedo"),
      shader::find_texture_slot(surface, format, "normal_map"),
      shader::find_texture_slot(surface, format, "specular"),
      shader::find_texture_slot(surface, format, "night_lights"),
      shader::find_texture_slot(composite, format, "planet_layer")
  });
  const auto &haze = shaders.find("shader:planet/atmosphere");
  drawing_->atmosphere_pipeline = pipelines.get(haze, atmosphere_blend, scene_format);
  drawing_->atmosphere = shader::prepare_uniform_buffer<Atmosphere>(
      haze,
      format,
      "Atmosphere",
      {{"disc", shader::uniform_source<Atmosphere, &Atmosphere::disc>()},
       {"grid", shader::uniform_source<Atmosphere, &Atmosphere::grid>()},
       {"sun", shader::uniform_source<Atmosphere, &Atmosphere::sun>()},
       {"density", shader::uniform_source<Atmosphere, &Atmosphere::density>()},
       {"rayleigh", shader::uniform_source<Atmosphere, &Atmosphere::rayleigh>()},
       {"mie", shader::uniform_source<Atmosphere, &Atmosphere::mie>()}}
  );
  drawing_->atmosphere_layer = shader::find_texture_slot(haze, format, "ground");
}

PlanetPass::~PlanetPass() {
  if (drawing_->target) SDL_ReleaseGPUTexture(drawing_->device, drawing_->target);
}

void PlanetPass::prepare(
    TextureCache &textures, std::span<const config::BodyVisualConfig> visuals
) {
  if (drawing_->prepared) return;
  for (const auto &visual : visuals) {
    const auto &properties = visual.surface_material.properties;
    const auto albedo = properties.find("_MainTex");
    if (albedo == properties.end()) continue;
    const auto optional_texture = [&](const char *name, ColorSpace space, Color fallback) {
      const auto found = properties.find(name);
      if (found != properties.end()) return textures.get(found->second.value, space);
      return textures.get_solid(fallback, space);
    };
    drawing_->materials.emplace(
        visual.name,
        SurfaceMaterial{
            textures.get(albedo->second.value, ColorSpace::srgb),
            optional_texture("_NormalMap", ColorSpace::linear, {0.5f, 0.5f, 1.0f, 1.0f}),
            optional_texture("_SpecularTex", ColorSpace::linear, {}),
            optional_texture("_LightTex", ColorSpace::srgb, {}),
            visual.albedo_gain,
            visual.atmosphere ? std::optional{scattering(*visual.atmosphere)} : std::nullopt
        }
    );
  }
  drawing_->prepared = true;
}

bool PlanetPass::can_draw(const view::MapDiscDraw &body) const {
  return !body.root && body.radius_pixels >= view::PlanetGrid::pixels_per_texel &&
         drawing_->materials.contains(body.name);
}

void PlanetPass::record(
    SDL_GPUCommandBuffer *commands, SDL_GPUTexture *scene, const view::MapDrawData &map
) {
  auto &drawing = *drawing_;
  for (const auto &body : map.bodies) {
    if (!can_draw(body)) continue;
    const auto &material = drawing.materials.at(body.name);
    const auto atmosphere =
        material.atmosphere && body.radius_meters > 0.0 ? &*material.atmosphere : nullptr;
    const double padding =
        atmosphere ? atmosphere->height * body.radius_pixels / body.radius_meters : 0.0;
    const auto grid =
        view::PlanetGrid::visible(body.center_pixels, body.radius_pixels, map.viewport, padding);
    if (!grid) continue;
    drawing.resize(map.viewport);
    const float width = static_cast<float>(grid->extent.width);
    const float height = static_cast<float>(grid->extent.height);

    SDL_GPUColorTargetInfo surface_target{};
    surface_target.texture = drawing.target;
    surface_target.load_op = SDL_GPU_LOADOP_CLEAR;
    surface_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *surface_pass = SDL_BeginGPURenderPass(commands, &surface_target, 1, nullptr);
    if (!surface_pass) throw failure("begin planet surface pass");
    std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> surface_scope{
        surface_pass, SDL_EndGPURenderPass
    };
    const SDL_GPUViewport crop{0, 0, width, height, 0, 1};
    SDL_SetGPUViewport(surface_pass, &crop);
    SDL_BindGPUGraphicsPipeline(surface_pass, drawing.surface_pipeline);
    const Surface surface{
        {static_cast<float>(grid->normalized_origin.x),
         static_cast<float>(grid->normalized_origin.y),
         static_cast<float>(grid->normalized_step),
         0.0f},
        {static_cast<float>(body.sun_direction.x),
         static_cast<float>(body.sun_direction.y),
         0,
         body.sun_intensity},
        material.albedo_gain,
        {static_cast<float>(std::cos(body.surface_angle_rad)),
         static_cast<float>(std::sin(body.surface_angle_rad)),
         0,
         0}
    };
    shader::push_uniforms(commands, drawing.surface, surface, drawing.scratch);
    shader::bind_texture(surface_pass, drawing.albedo, material.albedo, drawing.sampler);
    shader::bind_texture(surface_pass, drawing.normal, material.normal, drawing.sampler);
    shader::bind_texture(surface_pass, drawing.specular, material.specular, drawing.sampler);
    shader::bind_texture(
        surface_pass, drawing.night_lights, material.night_lights, drawing.sampler
    );
    SDL_DrawGPUPrimitives(surface_pass, 4, 1, 0, 0);
    surface_scope.reset();

    SDL_GPUColorTargetInfo scene_target{};
    scene_target.texture = scene;
    scene_target.load_op = SDL_GPU_LOADOP_LOAD;
    scene_target.store_op = SDL_GPU_STOREOP_STORE;
    auto *composite_pass = SDL_BeginGPURenderPass(commands, &scene_target, 1, nullptr);
    if (!composite_pass) throw failure("begin planet composite pass");
    const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> composite_scope{
        composite_pass, SDL_EndGPURenderPass
    };
    SDL_BindGPUGraphicsPipeline(composite_pass, drawing.composite_pipeline);
    const shader::CameraUniforms camera{
        {2.0f / map.viewport.width, -2.0f / map.viewport.height, -1.0f, 1.0f}
    };
    const Composite composite{
        {static_cast<float>(grid->origin_pixels.x),
         static_cast<float>(grid->origin_pixels.y),
         width * static_cast<float>(view::PlanetGrid::pixels_per_texel),
         height * static_cast<float>(view::PlanetGrid::pixels_per_texel)},
        {width / drawing.target_extent.width, height / drawing.target_extent.height, 0, 0}
    };
    shader::push_uniforms(commands, drawing.camera, camera, drawing.scratch);
    shader::push_uniforms(commands, drawing.composite, composite, drawing.scratch);
    shader::bind_texture(composite_pass, drawing.layer, drawing.target, drawing.sampler);
    SDL_DrawGPUPrimitives(composite_pass, 4, 1, 0, 0);
    if (atmosphere) {
      auto rayleigh = atmosphere->rayleigh;
      auto mie = atmosphere->mie;
      const auto radius = static_cast<float>(body.radius_meters);
      for (int channel = 0; channel < 3; ++channel) {
        rayleigh[channel] *= radius;
        mie[channel] *= radius;
      }
      const Atmosphere haze{
          {static_cast<float>(body.center_pixels.x),
           static_cast<float>(body.center_pixels.y),
           static_cast<float>(1.0 / body.radius_pixels),
           static_cast<float>(1.0 + atmosphere->height / body.radius_meters)},
          composite.bounds,
          {surface.sun_direction[0],
           surface.sun_direction[1],
           surface.sun_direction[3],
           static_cast<float>(view::PlanetGrid::pixels_per_texel)},
          {radius / atmosphere->rayleigh_height,
           radius / atmosphere->mie_height,
           atmosphere->mie_g,
           0},
          rayleigh,
          mie
      };
      SDL_BindGPUGraphicsPipeline(composite_pass, drawing.atmosphere_pipeline);
      shader::push_uniforms(commands, drawing.atmosphere, haze, drawing.scratch);
      shader::bind_texture(
          composite_pass, drawing.atmosphere_layer, drawing.target, drawing.sampler
      );
      SDL_DrawGPUPrimitives(composite_pass, 4, 1, 0, 0);
    }
  }
}

} // namespace flop::render
