#include "flop/render/planet_pass.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

#include "flop/config/body_visual_config.hpp"
#include "flop/render/atmosphere_common.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/planet_grid.hpp"

#include "blue_noise_lookup.hpp"

namespace flop::render {
namespace {

struct Surface {
  shader::Float4 disc;
  shader::Float4 sun_direction;
  float albedo_gain;
  shader::Float4 surface_axes;
};

std::optional<view::PlanetGrid> visible_planet_grid(
    const view::MapDiscDraw &body,
    view::Viewport viewport,
    const Scattering *atmosphere,
    double focal_length_pixels = 0
) {
  if (atmosphere && focal_length_pixels > 0) {
    return view::PlanetGrid::visible_perspective(
        body.center_pixels,
        body.radius_pixels,
        1.0 + atmosphere->height / body.radius_meters,
        viewport,
        focal_length_pixels
    );
  }
  const double padding =
      atmosphere ? atmosphere->height * body.radius_pixels / body.radius_meters : 0.0;
  return view::PlanetGrid::visible(body.center_pixels, body.radius_pixels, viewport, padding);
}

struct SurfaceMaterial {
  SDL_GPUTexture *albedo;
  SDL_GPUTexture *normal;
  SDL_GPUTexture *specular;
  SDL_GPUTexture *night_lights;
  float albedo_gain;
  std::optional<Scattering> atmosphere;
  SDL_GPUTexture *transmittance{};
  SDL_GPUTexture *sun_transmittance{};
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
  shader::TextureSlot surface_sun_transmittance;
  shader::TextureSlot layer;
  SDL_GPUTexture *clear_sun_transmittance{};
  std::unordered_map<std::string, SurfaceMaterial> materials{};
  std::vector<std::byte> scratch{};
  SDL_GPUTexture *target{};
  SDL_GPUGraphicsPipeline *surface_depth_pipeline{};
  SDL_GPUGraphicsPipeline *atmosphere_pipeline{};
  SDL_GPUGraphicsPipeline *attenuation_pipeline{};
  shader::UniformBuffer<Atmosphere> atmosphere;
  shader::TextureSlot transmittance;
  shader::TextureSlot sun_transmittance;
  shader::TextureSlot scene_depth;
  shader::TextureSlot blue_noise;
  SDL_GPUTexture *blue_noise_texture{};
  SDL_GPUSampler *transmittance_sampler{};
  SDL_GPUSampler *blue_noise_sampler{};
  view::Viewport target_extent{};
  bool prepared{};

  void resize(view::Viewport scene_extent, double pixels_per_texel) {
    // Allow a partly visible texel at both ends of a fractional crop.
    const auto capacity = [pixels_per_texel](int pixels) {
      return static_cast<int>(std::ceil(pixels / pixels_per_texel)) + 1;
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
      pipelines.get(composite, planet_blend, scene_format),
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
      shader::find_texture_slot(surface, format, "sun_transmittance_lut"),
      shader::find_texture_slot(composite, format, "planet_layer")
  });
  const auto &depth_composite = shaders.find("shader:planet/surface_composite");
  drawing_->surface_depth_pipeline = pipelines.get(
      depth_composite, planet_blend, scene_format, PipelineCache::VertexLayout::procedural, true
  );
  const auto &haze = shaders.find("shader:planet/atmosphere");
  drawing_->atmosphere_pipeline = pipelines.get(haze, opaque, scene_format);
  drawing_->attenuation_pipeline = pipelines.get(composite, attenuation, scene_format);
  drawing_->atmosphere = shader::prepare_uniform_buffer<Atmosphere>(
      haze,
      format,
      "Atmosphere",
      {{"disc", shader::uniform_source<Atmosphere, &Atmosphere::disc>()},
       {"sun", shader::uniform_source<Atmosphere, &Atmosphere::sun>()},
       {"density", shader::uniform_source<Atmosphere, &Atmosphere::density>()},
       {"rayleigh", shader::uniform_source<Atmosphere, &Atmosphere::rayleigh>()},
       {"mie", shader::uniform_source<Atmosphere, &Atmosphere::mie>()},
       {"mie_absorption", shader::uniform_source<Atmosphere, &Atmosphere::mie_absorption>()},
       {"show_sample_count", shader::uniform_source<Atmosphere, &Atmosphere::show_sample_count>()},
       {"output_transmittance",
        shader::uniform_source<Atmosphere, &Atmosphere::output_transmittance>()},
       {"eye", shader::uniform_source<Atmosphere, &Atmosphere::eye>()},
       {"ray", shader::uniform_source<Atmosphere, &Atmosphere::ray>()},
       {"depth_uv", shader::uniform_source<Atmosphere, &Atmosphere::depth_uv>()}}
  );
  drawing_->transmittance = shader::find_texture_slot(haze, format, "transmittance_lut");
  drawing_->sun_transmittance = shader::find_texture_slot(haze, format, "sun_transmittance_lut");
  drawing_->scene_depth = shader::find_texture_slot(haze, format, "scene_depth");
  drawing_->blue_noise = shader::find_texture_slot(haze, format, "blue_noise");
  SDL_GPUSamplerCreateInfo sampler{};
  sampler.min_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
  sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  drawing_->transmittance_sampler = SDL_CreateGPUSampler(device, &sampler);
  if (!drawing_->transmittance_sampler) throw failure("create planet transmittance sampler");
  sampler.min_filter = SDL_GPU_FILTER_NEAREST;
  sampler.mag_filter = SDL_GPU_FILTER_NEAREST;
  sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  drawing_->blue_noise_sampler = SDL_CreateGPUSampler(device, &sampler);
  if (!drawing_->blue_noise_sampler) throw failure("create planet blue noise sampler");
}

PlanetPass::~PlanetPass() {
  SDL_ReleaseGPUSampler(drawing_->device, drawing_->transmittance_sampler);
  SDL_ReleaseGPUSampler(drawing_->device, drawing_->blue_noise_sampler);
  if (drawing_->target) SDL_ReleaseGPUTexture(drawing_->device, drawing_->target);
}

void PlanetPass::prepare(
    TextureCache &textures,
    const view::MapDrawData &map,
    std::span<const config::BodyVisualConfig> visuals
) {
  if (!drawing_->prepared) {
    drawing_->clear_sun_transmittance = textures.get_solid({1, 1, 1, 1}, ColorSpace::linear);
    drawing_->blue_noise_texture =
        textures.get_embedded("blue noise", blue_noise::texture, sizeof(blue_noise::texture));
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
  for (const auto &body : map.bodies) {
    if (!can_draw(body) || body.radius_meters <= 0.0) continue;
    auto &material = drawing_->materials.at(body.name);
    if (!material.atmosphere || material.atmosphere->height <= 0.0) continue;
    if (material.transmittance && material.sun_transmittance) continue;
    if (!visible_planet_grid(
            body, map.viewport, &*material.atmosphere, map.virtual_focal_length_pixels
        ))
      continue;
    if (!material.transmittance)
      material.transmittance =
          prepare_transmittance(textures, body.name, *material.atmosphere, body.radius_meters);
    if (!material.sun_transmittance)
      material.sun_transmittance =
          prepare_sun_transmittance(textures, body.name, *material.atmosphere, body.radius_meters);
  }
}

bool PlanetPass::can_draw(const view::MapDiscDraw &body) const {
  return !body.root && body.radius_pixels >= view::PlanetGrid::pixels_per_texel &&
         drawing_->materials.contains(body.name);
}

void PlanetPass::record(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *scene,
    const view::MapDrawData &map,
    Layer layer,
    SDL_GPUTexture *depth
) {
  auto &drawing = *drawing_;
  for (const auto &body : map.bodies) {
    if (!can_draw(body)) continue;
    const auto &material = drawing.materials.at(body.name);
    const auto atmosphere =
        material.transmittance && material.sun_transmittance && body.radius_meters > 0.0
            ? &*material.atmosphere
            : nullptr;
    auto grid =
        visible_planet_grid(body, map.viewport, atmosphere, map.virtual_focal_length_pixels);
    if (!grid) continue;
    const bool flight_haze = map.virtual_focal_length_pixels > 0 && layer == Layer::atmosphere;
    const double texel_pixels = flight_haze ? 1.0 : view::PlanetGrid::pixels_per_texel;
    if (flight_haze) {
      grid = view::PlanetGrid{
          {0, 0}, -body.center_pixels / body.radius_pixels, 1.0 / body.radius_pixels, map.viewport
      };
    }
    drawing.resize(map.viewport, map.virtual_focal_length_pixels > 0 ? 1.0 : texel_pixels);
    const float width = static_cast<float>(grid->extent.width);
    const float height = static_cast<float>(grid->extent.height);

    const SDL_GPUViewport crop{0, 0, width, height, 0, 1};
    const shader::CameraUniforms camera{
        {2.0f / map.viewport.width, -2.0f / map.viewport.height, -1.0f, 1.0f}
    };
    const Composite composite{
        {static_cast<float>(grid->origin_pixels.x),
         static_cast<float>(grid->origin_pixels.y),
         width * static_cast<float>(texel_pixels),
         height * static_cast<float>(texel_pixels)},
        {width / drawing.target_extent.width, height / drawing.target_extent.height, 0, 0}
    };
    // Each layer is consumed before the cropped target is cleared for the next one.
    const auto draw_layer = [&](SDL_GPUGraphicsPipeline *layer_pipeline,
                                SDL_GPUGraphicsPipeline *scene_pipeline,
                                auto bind) {
      SDL_GPUColorTargetInfo layer_target{};
      layer_target.texture = drawing.target;
      layer_target.load_op = SDL_GPU_LOADOP_CLEAR;
      layer_target.store_op = SDL_GPU_STOREOP_STORE;
      auto *layer_pass = SDL_BeginGPURenderPass(commands, &layer_target, 1, nullptr);
      if (!layer_pass) throw failure("begin planet layer pass");
      std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> layer_scope{
          layer_pass, SDL_EndGPURenderPass
      };
      SDL_SetGPUViewport(layer_pass, &crop);
      SDL_BindGPUGraphicsPipeline(layer_pass, layer_pipeline);
      bind(layer_pass);
      SDL_DrawGPUPrimitives(layer_pass, 4, 1, 0, 0);
      layer_scope.reset();

      SDL_GPUColorTargetInfo scene_target{};
      scene_target.texture = scene;
      scene_target.load_op = SDL_GPU_LOADOP_LOAD;
      scene_target.store_op = SDL_GPU_STOREOP_STORE;
      SDL_GPUDepthStencilTargetInfo depth_target{};
      depth_target.texture = depth;
      depth_target.load_op = SDL_GPU_LOADOP_LOAD;
      depth_target.store_op = SDL_GPU_STOREOP_STORE;
      auto *composite_pass = SDL_BeginGPURenderPass(
          commands,
          &scene_target,
          1,
          scene_pipeline == drawing.surface_depth_pipeline ? &depth_target : nullptr
      );
      if (!composite_pass) throw failure("begin planet composite pass");
      const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> composite_scope{
          composite_pass, SDL_EndGPURenderPass
      };
      SDL_BindGPUGraphicsPipeline(composite_pass, scene_pipeline);
      shader::push_uniforms(commands, drawing.camera, camera, drawing.scratch);
      shader::push_uniforms(commands, drawing.composite, composite, drawing.scratch);
      shader::bind_texture(composite_pass, drawing.layer, drawing.target, drawing.sampler);
      SDL_DrawGPUPrimitives(composite_pass, 4, 1, 0, 0);
    };

    const auto shell_radius =
        atmosphere ? static_cast<float>(1.0 + atmosphere->height / body.radius_meters) : 1.0f;
    const Surface surface{
        {static_cast<float>(grid->normalized_origin.x),
         static_cast<float>(grid->normalized_origin.y),
         static_cast<float>(grid->normalized_step),
         shell_radius},
        {static_cast<float>(body.sun_direction.x),
         static_cast<float>(body.sun_direction.y),
         sun_depth,
         body.sun_intensity},
        material.albedo_gain,
        {static_cast<float>(std::cos(body.surface_angle_rad)),
         static_cast<float>(std::sin(body.surface_angle_rad)),
         0,
         0}
    };
    const bool show_sample_count = atmosphere && map.show_atmosphere_sample_count;
    if (!show_sample_count && layer != Layer::atmosphere) {
      draw_layer(
          drawing.surface_pipeline,
          depth ? drawing.surface_depth_pipeline : drawing.composite_pipeline,
          [&](SDL_GPURenderPass *pass) {
            shader::push_uniforms(commands, drawing.surface, surface, drawing.scratch);
            shader::bind_texture(pass, drawing.albedo, material.albedo, drawing.sampler);
            shader::bind_texture(pass, drawing.normal, material.normal, drawing.sampler);
            shader::bind_texture(pass, drawing.specular, material.specular, drawing.sampler);
            shader::bind_texture(
                pass, drawing.night_lights, material.night_lights, drawing.sampler
            );
            shader::bind_texture(
                pass,
                drawing.surface_sun_transmittance,
                atmosphere ? material.sun_transmittance : drawing.clear_sun_transmittance,
                drawing.transmittance_sampler
            );
          }
      );
    }
    if (atmosphere && layer != Layer::surface) {
      auto rayleigh = atmosphere->rayleigh;
      auto mie = atmosphere->mie;
      auto mie_absorption = atmosphere->mie_absorption;
      const auto radius = static_cast<float>(body.radius_meters);
      for (int channel = 0; channel < 3; ++channel) {
        rayleigh[channel] *= radius;
        mie[channel] *= radius;
        mie_absorption[channel] *= radius;
      }
      Atmosphere haze{
          {surface.disc[0], surface.disc[1], surface.disc[2], shell_radius},
          surface.sun_direction,
          {radius / atmosphere->rayleigh_height,
           radius / atmosphere->mie_height,
           atmosphere->mie_g,
           static_cast<float>(transmittance_samples)},
          rayleigh,
          mie,
          mie_absorption,
          show_sample_count ? 1.0f : 0.0f,
          0.0f,
          {},
          {},
          {},
      };
      const auto focal = map.virtual_focal_length_pixels;
      if (focal > 0) {
        const Vec2d screen_center{map.viewport.width * 0.5, map.viewport.height * 0.5};
        const auto eye = (screen_center - body.center_pixels) / body.radius_pixels;
        const auto eye_depth = focal / body.radius_pixels;
        const auto ray = (grid->origin_pixels - screen_center) / focal;
        haze.eye = {
            static_cast<float>(eye.x),
            static_cast<float>(-eye.y),
            static_cast<float>(eye_depth),
            static_cast<float>(eye.dot(eye) + eye_depth * eye_depth - 1.0)
        };
        haze.depth_uv = {
            static_cast<float>(grid->origin_pixels.x / map.viewport.width),
            static_cast<float>(grid->origin_pixels.y / map.viewport.height),
            static_cast<float>(texel_pixels / map.viewport.width),
            static_cast<float>(texel_pixels / map.viewport.height)
        };
        haze.ray = {
            static_cast<float>(ray.x),
            static_cast<float>(ray.y),
            static_cast<float>(texel_pixels / focal),
            0
        };
      }
      const auto bind_atmosphere = [&](SDL_GPURenderPass *pass) {
        shader::push_uniforms(commands, drawing.atmosphere, haze, drawing.scratch);
        shader::bind_texture(
            pass,
            drawing.scene_depth,
            depth ? depth : drawing.clear_sun_transmittance,
            drawing.sampler
        );
        shader::bind_texture(
            pass, drawing.transmittance, material.transmittance, drawing.transmittance_sampler
        );
        shader::bind_texture(
            pass,
            drawing.sun_transmittance,
            material.sun_transmittance,
            drawing.transmittance_sampler
        );
        shader::bind_texture(
            pass, drawing.blue_noise, drawing.blue_noise_texture, drawing.blue_noise_sampler
        );
      };
      if (!show_sample_count) {
        haze.output_transmittance = 1.0f;
        draw_layer(drawing.atmosphere_pipeline, drawing.attenuation_pipeline, bind_atmosphere);
        haze.output_transmittance = 0.0f;
      }
      // The scattering pass adds light; attenuation already contributed opacity.
      draw_layer(drawing.atmosphere_pipeline, drawing.composite_pipeline, bind_atmosphere);
    }
  }
}

} // namespace flop::render
