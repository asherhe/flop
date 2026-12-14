#include "flop/render/post_processor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>

#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/view/flight_view.hpp"

#include "smaa_lookup.hpp"

namespace flop::render {
namespace {

constexpr auto INTERMEDIATE_FORMAT = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr material::BlendState OPAQUE{.enabled = false};

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

} // namespace

PostProcessor::PostProcessor(
    SDL_GPUDevice *device,
    const shader::ShaderRegistry &shaders,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat output_format,
    SDL_GPUSampler *nearest_sampler
) : device_(device), nearest_sampler_(nearest_sampler) {
  const auto offscreen = [&](std::string_view shader) {
    return pipelines.get(shaders.find(shader), OPAQUE, INTERMEDIATE_FORMAT);
  };
  composite_pipeline_ = pipelines.get(shaders.find("shader:post/composite"), OPAQUE, output_format);
  sanitize_pipeline_ = offscreen("shader:post/sanitize");
  bloom_pipeline_ = offscreen("shader:post/bloom");
  smaa_edge_pipeline_ = offscreen("shader:post/smaa/edge");
  smaa_weights_pipeline_ = offscreen("shader:post/smaa/weights");
  smaa_blend_pipeline_ = offscreen("shader:post/smaa/blend");

  SDL_GPUSamplerCreateInfo sampler{};
  sampler.min_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mag_filter = SDL_GPU_FILTER_LINEAR;
  sampler.mipmap_mode = SDL_GPU_SAMPLERMIPMAPMODE_NEAREST;
  sampler.address_mode_u = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  sampler.address_mode_v = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  sampler.address_mode_w = SDL_GPU_SAMPLERADDRESSMODE_CLAMP_TO_EDGE;
  linear_sampler_ = SDL_CreateGPUSampler(device_, &sampler);
  if (!linear_sampler_) throw failure("SDL_CreateGPUSampler (post)");
}

PostProcessor::~PostProcessor() {
  release_targets(targets_);
  SDL_ReleaseGPUSampler(device_, linear_sampler_);
}

void PostProcessor::prepare(TextureCache &textures) {
  if (smaa_search_) return;
  smaa_area_ = textures.get_embedded("smaa area", smaa::area, sizeof(smaa::area));
  smaa_search_ = textures.get_embedded("smaa search", smaa::search, sizeof(smaa::search));
}

void PostProcessor::release_targets(const Targets &targets) const {
  for (auto *texture :
       {targets.sanitized, targets.smaa_edges, targets.smaa_weights, targets.smaa_output})
    if (texture) SDL_ReleaseGPUTexture(device_, texture);
  for (auto *texture : targets.bloom_down)
    if (texture) SDL_ReleaseGPUTexture(device_, texture);
  for (auto *texture : targets.bloom_up)
    if (texture) SDL_ReleaseGPUTexture(device_, texture);
}

void PostProcessor::resize(Uint32 width, Uint32 height) {
  if (targets_.width == width && targets_.height == height) return;

  Targets replacement{.width = width, .height = height};
  SDL_GPUTextureCreateInfo info{};
  info.type = SDL_GPU_TEXTURETYPE_2D;
  info.format = INTERMEDIATE_FORMAT;
  info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
  info.width = width;
  info.height = height;
  info.layer_count_or_depth = info.num_levels = 1;
  info.sample_count = SDL_GPU_SAMPLECOUNT_1;
  const auto create = [&](const char *operation) {
    auto *texture = SDL_CreateGPUTexture(device_, &info);
    if (!texture) throw failure(operation);
    return texture;
  };

  try {
    replacement.sanitized = create("create sanitized texture");
    replacement.smaa_edges = create("create SMAA texture");
    replacement.smaa_weights = create("create SMAA texture");
    replacement.smaa_output = create("create SMAA texture");

    unsigned max_dimension = std::max(width >> 1, height >> 1);
    replacement.bloom_count = 1;
    while (max_dimension > 4 && replacement.bloom_count < replacement.bloom_down.size()) {
      max_dimension >>= 1;
      ++replacement.bloom_count;
    }
    info.width = std::max(1u, width >> 1);
    info.height = std::max(1u, height >> 1);
    for (unsigned i = 0; i < replacement.bloom_count; ++i) {
      replacement.bloom_down[i] = create("create bloom texture");
      replacement.bloom_up[i] = create("create bloom texture");
      info.width = std::max(1u, info.width >> 1);
      info.height = std::max(1u, info.height >> 1);
    }
  } catch (...) {
    release_targets(replacement);
    throw;
  }

  release_targets(targets_);
  targets_ = replacement;
}

void PostProcessor::record(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *scene,
    SDL_GPUTexture *output,
    Uint32 width,
    Uint32 height,
    const view::PostProcessSettings &settings
) {
  resize(width, height);

  SDL_GPUColorTargetInfo target{};
  target.texture = targets_.sanitized;
  target.load_op = SDL_GPU_LOADOP_DONT_CARE;
  target.store_op = SDL_GPU_STOREOP_STORE;

  auto *sanitize_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!sanitize_pass) {
    throw failure("begin sanitize render pass");
  }
  SDL_BindGPUGraphicsPipeline(sanitize_pass, sanitize_pipeline_);
  SDL_GPUTextureSamplerBinding scene_binding{scene, nearest_sampler_};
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
    if (!pass) return false;
    SDL_BindGPUGraphicsPipeline(pass, pipeline);
    SDL_BindGPUFragmentSamplers(pass, 0, bindings, count);
    SDL_PushGPUFragmentUniformData(commands, 0, metrics.data(), sizeof(metrics));
    SDL_DrawGPUPrimitives(pass, 3, 1, 0, 0);
    SDL_EndGPURenderPass(pass);
    return true;
  };

  SDL_GPUTexture *post_source = targets_.sanitized;
  if (settings.antialiasing) {
    SDL_GPUTextureSamplerBinding edge_inputs[]{{targets_.sanitized, nearest_sampler_}};
    SDL_GPUTextureSamplerBinding weights_inputs[]{
        {targets_.smaa_edges, linear_sampler_},
        {smaa_area_, linear_sampler_},
        {smaa_search_, linear_sampler_}
    };
    SDL_GPUTextureSamplerBinding blend_inputs[]{
        {targets_.sanitized, linear_sampler_}, {targets_.smaa_weights, linear_sampler_}
    };
    if (!smaa_pass(targets_.smaa_edges, smaa_edge_pipeline_, edge_inputs, 1) ||
        !smaa_pass(targets_.smaa_weights, smaa_weights_pipeline_, weights_inputs, 3) ||
        !smaa_pass(targets_.smaa_output, smaa_blend_pipeline_, blend_inputs, 2)) {
      throw failure("begin SMAA render pass");
    }
    post_source = targets_.smaa_output;
  }
  const float threshold = 0.87f; // linear scene brightness

  const auto bloom_pass =
      [&](SDL_GPUTexture *output, SDL_GPUTexture *source, SDL_GPUTexture *low, float mode) {
        SDL_GPUColorTargetInfo bloom_target{};
        bloom_target.texture = output;
        bloom_target.load_op = SDL_GPU_LOADOP_DONT_CARE;
        bloom_target.store_op = SDL_GPU_STOREOP_STORE;
        auto *bloom = SDL_BeginGPURenderPass(commands, &bloom_target, 1, nullptr);
        if (!bloom) return false;
        SDL_BindGPUGraphicsPipeline(bloom, bloom_pipeline_);
        SDL_GPUTextureSamplerBinding inputs[]{{source, linear_sampler_}, {low, linear_sampler_}};
        SDL_BindGPUFragmentSamplers(bloom, 0, inputs, 2);
        const std::array<float, 4> params{mode, threshold, threshold * 0.5f, 0.05f + 0.9f * 0.41f};
        SDL_PushGPUFragmentUniformData(commands, 0, params.data(), sizeof(params));
        SDL_DrawGPUPrimitives(bloom, 3, 1, 0, 0);
        SDL_EndGPURenderPass(bloom);
        return true;
      };
  bool bloom_ok = bloom_pass(targets_.bloom_down[0], post_source, post_source, 0);
  for (unsigned i = 1; bloom_ok && i < targets_.bloom_count; ++i)
    bloom_ok = bloom_pass(
        targets_.bloom_down[i], targets_.bloom_down[i - 1], targets_.bloom_down[i - 1], 1
    );
  SDL_GPUTexture *bloom_result = targets_.bloom_down[targets_.bloom_count - 1];
  for (unsigned i = targets_.bloom_count - 1; bloom_ok && i > 0; --i) {
    bloom_ok = bloom_pass(targets_.bloom_up[i - 1], targets_.bloom_down[i - 1], bloom_result, 2);
    bloom_result = targets_.bloom_up[i - 1];
  }
  if (!bloom_ok) {
    throw failure("begin bloom render pass");
  }
  target.texture = output;

  auto *post_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!post_pass) {
    throw failure("begin post-process render pass");
  }
  SDL_BindGPUGraphicsPipeline(post_pass, composite_pipeline_);
  SDL_GPUTextureSamplerBinding post_inputs[]{
      {post_source, nearest_sampler_}, {bloom_result, linear_sampler_}
  };
  SDL_BindGPUFragmentSamplers(post_pass, 0, post_inputs, 2);
  const float exposure = settings.effective_exposure_stops();
  const float white = std::isfinite(settings.white_point)
                          ? std::clamp(settings.white_point, 0.001f, 65504.0f)
                          : 11.2f;
  // Match the rational form in tonemap.hlsli and map the configured white point to one.
  constexpr float hable_quadratic = 0.14f;
  constexpr float hable_linear = 1.0f / 60.0f;
  const float hable_scale = (white * (0.15f * white + 0.50f) + 0.06f) /
                            (white * (hable_quadratic * white + hable_linear));
  const float intensity = std::isfinite(settings.vignette_intensity)
                              ? std::clamp(settings.vignette_intensity, 0.0f, 1.0f)
                              : 0.0f;
  const float smoothness = std::isfinite(settings.vignette_smoothness)
                               ? std::clamp(settings.vignette_smoothness, 0.01f, 1.0f)
                               : 0.454f;
  const std::array<float, 8> display{
      std::exp2(exposure),
      0.0f,
      intensity,
      smoothness,
      settings.tonemapping ? 1.0f : 0.0f,
      static_cast<float>(settings.tone_mapper),
      hable_quadratic * hable_scale,
      hable_linear * hable_scale
  };
  SDL_PushGPUFragmentUniformData(commands, 0, display.data(), sizeof(display));
  SDL_DrawGPUPrimitives(post_pass, 3, 1, 0, 0);
  SDL_EndGPURenderPass(post_pass);
}

} // namespace flop::render
