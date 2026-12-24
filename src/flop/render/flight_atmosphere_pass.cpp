#include "flop/render/flight_atmosphere_pass.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "flop/render/atmosphere_common.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/planet_grid.hpp"

#include "blue_noise_lookup.hpp"

namespace flop::render {
namespace {
std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}
} // namespace

struct FlightAtmospherePass::Drawing {
  struct Material {
    Scattering atmosphere;
    SDL_GPUTexture *transmittance{};
    SDL_GPUTexture *sun_transmittance{};
  };
  SDL_GPUDevice *device;
  SDL_GPUTextureFormat format;
  SDL_GPUSampler *sampler;
  SDL_GPUSampler *transmittance_sampler{};
  SDL_GPUSampler *blue_noise_sampler{};
  SDL_GPUTexture *blue_noise_texture{};
  SDL_GPUGraphicsPipeline *atmosphere_pipeline;
  SDL_GPUGraphicsPipeline *attenuation_pipeline;
  SDL_GPUGraphicsPipeline *composite_pipeline;
  shader::UniformBuffer<Atmosphere> atmosphere;
  shader::UniformBuffer<shader::CameraUniforms> camera;
  shader::UniformBuffer<Composite> composite;
  shader::TextureSlot transmittance;
  shader::TextureSlot sun_transmittance;
  shader::TextureSlot scene_depth;
  shader::TextureSlot blue_noise;
  shader::TextureSlot layer;
  std::unordered_map<std::string, Material> materials;
  std::vector<std::byte> scratch;
  SDL_GPUTexture *target{};
  view::Viewport extent{};

  void resize(view::Viewport viewport) {
    if (target && extent.width == viewport.width && extent.height == viewport.height) return;
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = format;
    info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
    info.width = static_cast<Uint32>(viewport.width);
    info.height = static_cast<Uint32>(viewport.height);
    info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    auto *replacement = SDL_CreateGPUTexture(device, &info);
    if (!replacement) throw failure("create flight atmosphere target");
    if (target) SDL_ReleaseGPUTexture(device, target);
    target = replacement;
    extent = viewport;
  }
};

FlightAtmospherePass::FlightAtmospherePass(
    SDL_GPUDevice *device,
    const shader::ShaderRegistry &shaders,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat scene_format,
    SDL_GPUSampler *nearest_sampler
) {
  const auto &haze = shaders.find("shader:planet/atmosphere");
  const auto &composite = shaders.find("shader:planet/composite");
  drawing_ = std::make_unique<Drawing>(Drawing{
      device,
      scene_format,
      nearest_sampler,
      nullptr,
      nullptr,
      nullptr,
      pipelines.get(haze, opaque, scene_format),
      pipelines.get(composite, attenuation, scene_format),
      pipelines.get(composite, planet_blend, scene_format),
      shader::prepare_uniform_buffer<Atmosphere>(
          haze,
          format,
          "Atmosphere",
          {{"disc", shader::uniform_source<Atmosphere, &Atmosphere::disc>()},
           {"sun", shader::uniform_source<Atmosphere, &Atmosphere::sun>()},
           {"density", shader::uniform_source<Atmosphere, &Atmosphere::density>()},
           {"rayleigh", shader::uniform_source<Atmosphere, &Atmosphere::rayleigh>()},
           {"mie", shader::uniform_source<Atmosphere, &Atmosphere::mie>()},
           {"mie_absorption", shader::uniform_source<Atmosphere, &Atmosphere::mie_absorption>()},
           {"show_sample_count",
            shader::uniform_source<Atmosphere, &Atmosphere::show_sample_count>()},
           {"output_transmittance",
            shader::uniform_source<Atmosphere, &Atmosphere::output_transmittance>()},
           {"eye", shader::uniform_source<Atmosphere, &Atmosphere::eye>()},
           {"ray", shader::uniform_source<Atmosphere, &Atmosphere::ray>()},
           {"depth_uv", shader::uniform_source<Atmosphere, &Atmosphere::depth_uv>()}}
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
      shader::find_texture_slot(haze, format, "transmittance_lut"),
      shader::find_texture_slot(haze, format, "sun_transmittance_lut"),
      shader::find_texture_slot(haze, format, "scene_depth"),
      shader::find_texture_slot(haze, format, "blue_noise"),
      shader::find_texture_slot(composite, format, "planet_layer")
  });
  SDL_GPUSamplerCreateInfo sampler{};
  sampler.min_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
  sampler.address_mode_u = sampler.address_mode_v = sampler.address_mode_w =
      SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  drawing_->transmittance_sampler = SDL_CreateGPUSampler(device, &sampler);
  if (!drawing_->transmittance_sampler) throw failure("create flight transmittance sampler");
  sampler.min_filter = SDL_GPU_FILTER_NEAREST;
  sampler.mag_filter = SDL_GPU_FILTER_NEAREST;
  sampler.address_mode_u = sampler.address_mode_v = sampler.address_mode_w =
      SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  drawing_->blue_noise_sampler = SDL_CreateGPUSampler(device, &sampler);
  if (!drawing_->blue_noise_sampler) throw failure("create flight blue noise sampler");
}

FlightAtmospherePass::~FlightAtmospherePass() {
  SDL_ReleaseGPUSampler(drawing_->device, drawing_->transmittance_sampler);
  SDL_ReleaseGPUSampler(drawing_->device, drawing_->blue_noise_sampler);
  if (drawing_->target) SDL_ReleaseGPUTexture(drawing_->device, drawing_->target);
}

void FlightAtmospherePass::prepare(
    TextureCache &textures, std::span<const view::PlanetDraw> bodies, view::Viewport viewport
) {
  if (!drawing_->blue_noise_texture)
    drawing_->blue_noise_texture =
        textures.get_embedded("blue noise", blue_noise::texture, sizeof(blue_noise::texture));
  const double focal =
      std::min(viewport.width, viewport.height) / (2 * std::tan(view::flight_virtual_fov_rad / 2));
  for (const auto &body : bodies) {
    if (body.root || body.radius_meters <= 0 || !body.visual.atmosphere) continue;
    auto it = drawing_->materials.find(body.name);
    if (it == drawing_->materials.end())
      it = drawing_->materials
               .emplace(body.name, Drawing::Material{scattering(*body.visual.atmosphere)})
               .first;
    auto &material = it->second;
    if (material.atmosphere.height <= 0 ||
        !view::PlanetGrid::visible_perspective(
            body.center_pixels,
            body.radius_pixels,
            1.0 + material.atmosphere.height / body.radius_meters,
            viewport,
            focal
        ))
      continue;
    if (!material.transmittance)
      material.transmittance =
          prepare_transmittance(textures, body.name, material.atmosphere, body.radius_meters);
    if (!material.sun_transmittance)
      material.sun_transmittance =
          prepare_sun_transmittance(textures, body.name, material.atmosphere, body.radius_meters);
  }
}

void FlightAtmospherePass::record(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *scene,
    SDL_GPUTexture *depth,
    std::span<const view::PlanetDraw> bodies,
    view::Viewport viewport
) {
  auto &drawing = *drawing_;
  const double focal =
      std::min(viewport.width, viewport.height) / (2 * std::tan(view::flight_virtual_fov_rad / 2));
  for (const auto &body : bodies) {
    const auto it = drawing.materials.find(body.name);
    if (body.root || body.radius_meters <= 0 || !body.visual.atmosphere ||
        it == drawing.materials.end())
      continue;
    const auto &material = it->second;
    const auto &atmosphere = material.atmosphere;
    if (!material.transmittance || !material.sun_transmittance ||
        !view::PlanetGrid::visible_perspective(
            body.center_pixels,
            body.radius_pixels,
            1.0 + atmosphere.height / body.radius_meters,
            viewport,
            focal
        ))
      continue;
    drawing.resize(viewport);
    const float width = static_cast<float>(viewport.width),
                height = static_cast<float>(viewport.height);
    const shader::CameraUniforms camera{{2.0f / width, -2.0f / height, -1.0f, 1.0f}};
    const Composite composite{{0, 0, width, height}, {1, 1, 0, 0}};
    const Vec2d center{viewport.width * 0.5, viewport.height * 0.5};
    const auto eye = (center - body.center_pixels) / body.radius_pixels;
    const auto eye_depth = focal / body.radius_pixels;
    const auto ray = -center / focal;
    auto rayleigh = atmosphere.rayleigh, mie = atmosphere.mie,
         mie_absorption = atmosphere.mie_absorption;
    const float radius = static_cast<float>(body.radius_meters);
    for (int channel = 0; channel < 3; ++channel) {
      rayleigh[channel] *= radius;
      mie[channel] *= radius;
      mie_absorption[channel] *= radius;
    }
    Atmosphere haze{
        {static_cast<float>(-body.center_pixels.x / body.radius_pixels),
         static_cast<float>(-body.center_pixels.y / body.radius_pixels),
         static_cast<float>(1.0 / body.radius_pixels),
         static_cast<float>(1.0 + atmosphere.height / body.radius_meters)},
        {static_cast<float>(body.sun_direction.x),
         static_cast<float>(body.sun_direction.y),
         sun_depth,
         body.sun_intensity},
        {radius / atmosphere.rayleigh_height,
         radius / atmosphere.mie_height,
         atmosphere.mie_g,
         static_cast<float>(transmittance_samples)},
        rayleigh,
        mie,
        mie_absorption,
        0,
        0,
        {static_cast<float>(eye.x),
         static_cast<float>(-eye.y),
         static_cast<float>(eye_depth),
         static_cast<float>(eye.dot(eye) + eye_depth * eye_depth - 1.0)},
        {static_cast<float>(ray.x), static_cast<float>(ray.y), static_cast<float>(1.0 / focal), 0},
        {0, 0, 1.0f / width, 1.0f / height}
    };
    const auto draw_layer = [&](SDL_GPUGraphicsPipeline *scene_pipeline) {
      SDL_GPUColorTargetInfo layer_target{};
      layer_target.texture = drawing.target;
      layer_target.load_op = SDL_GPU_LOADOP_CLEAR;
      layer_target.store_op = SDL_GPU_STOREOP_STORE;
      auto *pass = SDL_BeginGPURenderPass(commands, &layer_target, 1, nullptr);
      if (!pass) throw failure("begin flight atmosphere pass");
      SDL_BindGPUGraphicsPipeline(pass, drawing.atmosphere_pipeline);
      shader::push_uniforms(commands, drawing.atmosphere, haze, drawing.scratch);
      shader::bind_texture(pass, drawing.scene_depth, depth, drawing.sampler);
      shader::bind_texture(
          pass, drawing.transmittance, material.transmittance, drawing.transmittance_sampler
      );
      shader::bind_texture(
          pass, drawing.sun_transmittance, material.sun_transmittance, drawing.transmittance_sampler
      );
      shader::bind_texture(
          pass, drawing.blue_noise, drawing.blue_noise_texture, drawing.blue_noise_sampler
      );
      SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      SDL_EndGPURenderPass(pass);
      SDL_GPUColorTargetInfo scene_target{};
      scene_target.texture = scene;
      scene_target.load_op = SDL_GPU_LOADOP_LOAD;
      scene_target.store_op = SDL_GPU_STOREOP_STORE;
      pass = SDL_BeginGPURenderPass(commands, &scene_target, 1, nullptr);
      if (!pass) throw failure("begin flight atmosphere composite");
      SDL_BindGPUGraphicsPipeline(pass, scene_pipeline);
      shader::push_uniforms(commands, drawing.camera, camera, drawing.scratch);
      shader::push_uniforms(commands, drawing.composite, composite, drawing.scratch);
      shader::bind_texture(pass, drawing.layer, drawing.target, drawing.sampler);
      SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
      SDL_EndGPURenderPass(pass);
    };
    haze.output_transmittance = 1;
    draw_layer(drawing.attenuation_pipeline);
    haze.output_transmittance = 0;
    draw_layer(drawing.composite_pipeline);
  }
}

} // namespace flop::render
