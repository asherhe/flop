#include "flop/render/background_pass.hpp"

#include <stdexcept>
#include <string>

#include "flop/render/material/blend_state.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/shader.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/utils/color.hpp"

namespace flop::render {
namespace {

// the scene buffer alpha is a foreground coverage mask that the composite reads,
// so the background must write color while leaving that alpha untouched. Overwrite
// rgb from the source and keep the destination alpha the geometry accumulates.
constexpr material::BlendState color_only{
    {material::BlendFactor::one, material::BlendFactor::zero},
    {material::BlendFactor::zero, material::BlendFactor::one}
};

// provisional star-field tuning, to be set by eye against the staged build.
// The grey tint keeps the Unity hue (0.412 per channel) and the brightness scale
// lifts the field so a typical deep-space exposure shows it while a sun-facing
// exposure washes it out.
constexpr float background_tint_grey = 0.412f;
constexpr float background_brightness_scale = 1.0f;

constexpr const char *star_texture_address = "assets/shared/images/space.png";

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

} // namespace

BackgroundPass::BackgroundPass(
    SDL_GPUDevice *device,
    const shader::Shader &background,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat scene_format
) :
    device_(device), pipeline_(pipelines.get(background, color_only, scene_format)),
    frame_(
        shader::prepare_uniform_buffer<Frame>(
            background,
            format,
            "BackgroundFrame",
            {{"orientation_scale", shader::uniform_source<Frame, &Frame::orientation_scale>()},
             {"extent_brightness", shader::uniform_source<Frame, &Frame::extent_brightness>()},
             {"tint", shader::uniform_source<Frame, &Frame::tint>()}}
        )
    ),
    stars_(shader::find_texture_slot(background, format, "stars")) {
  // tiling repeats the field across the screen, so the sampler wraps
  SDL_GPUSamplerCreateInfo sampler{};
  sampler.min_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_LINEAR;
  sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_REPEAT;
  sampler_ = SDL_CreateGPUSampler(device_, &sampler);
  if (!sampler_) throw failure("create background sampler");
}

BackgroundPass::~BackgroundPass() {
  if (sampler_) SDL_ReleaseGPUSampler(device_, sampler_);
}

void BackgroundPass::prepare(TextureCache &textures) {
  // sampled with sRGB decode to linear via the sRGB texture format
  if (!texture_) texture_ = textures.get(star_texture_address, ColorSpace::srgb);
}

void BackgroundPass::record(
    SDL_GPUCommandBuffer *commands, SDL_GPURenderPass *pass, const view::BackgroundFraming &framing
) {
  if (!texture_) return;
  const Frame frame{
      {static_cast<float>(framing.cos_orientation),
       static_cast<float>(framing.sin_orientation),
       static_cast<float>(framing.tiles_per_pixel),
       0.0f},
      {static_cast<float>(framing.viewport.width),
       static_cast<float>(framing.viewport.height),
       background_brightness_scale,
       0.0f},
      {background_tint_grey, background_tint_grey, background_tint_grey, 1.0f}
  };
  SDL_BindGPUGraphicsPipeline(pass, pipeline_);
  shader::push_uniforms(commands, frame_, frame, scratch_);
  shader::bind_texture(pass, stars_, texture_, sampler_);
  SDL_DrawGPUPrimitives(pass, 3, 1, 0, 0);
}

} // namespace flop::render
