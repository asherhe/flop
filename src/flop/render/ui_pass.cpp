#include "flop/render/ui_pass.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "flop/render/pipeline_cache.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/font7x9.hpp"

namespace flop::render {
namespace {

constexpr auto format_rgba8 = SDL_GPU_TEXTUREFORMAT_R8G8B8A8_UNORM;
using enum material::BlendFactor;

// Atlas samples have straight alpha. Blending onto transparent black stores premultiplied RGB.
constexpr material::BlendState straight_alpha{
    {src_alpha, one_minus_src_alpha}, {one, one_minus_src_alpha}
};
constexpr material::BlendState premultiplied{
    {one, one_minus_src_alpha}, {one, one_minus_src_alpha}
};

shader::CameraUniforms pixel_camera(view::Viewport extent) {
  return {{2.0f / extent.width, -2.0f / extent.height, -1.0f, 1.0f}};
}

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

} // namespace

void append_text_sprites(
    std::vector<UiSprite> &sprites,
    SDL_GPUTexture *font,
    const view::font7x9::Layout &layout,
    Vec2d origin,
    view::Viewport extent,
    shader::Float4 tint,
    SDL_GPUTexture *symbols
) {
  using namespace view::font7x9;
  for (const auto &glyph : layout.glyphs) {
    const auto corner = origin + glyph.position;
    const auto width = glyph.from_symbols ? symbol_width : glyph_width;
    const auto texture_width = glyph.from_symbols ? symbols_atlas_size : atlas_width;
    const auto texture_height = glyph.from_symbols ? symbols_atlas_size : atlas_height;
    auto *texture = glyph.from_symbols ? symbols : font;
    if (!texture || corner.x + width <= 0 || corner.x >= extent.width ||
        corner.y + glyph_height <= 0 || corner.y >= extent.height)
      continue;
    sprites.push_back(
        {texture,
         {static_cast<float>(corner.x),
          static_cast<float>(corner.y),
          static_cast<float>(width),
          glyph_height},
         {static_cast<float>(glyph.atlas_x) / texture_width,
          static_cast<float>(glyph.atlas_y) / texture_height,
          static_cast<float>(width) / texture_width,
          static_cast<float>(glyph_height) / texture_height},
         tint}
    );
  }
}

void append_announcement_sprites(
    std::vector<UiSprite> &sprites,
    SDL_GPUTexture *font,
    view::Viewport extent,
    view::AnnouncementDraw announcement
) {
  if (announcement.text.empty() || announcement.opacity <= 0.0f) return;
  const auto run = view::font7x9::layout(announcement.text);
  // The Unity announcement is centered in a 10-texel box 50 texels below the top edge.
  const Vec2d origin{std::round((extent.width - run.extent.x) * 0.5), 45};
  append_text_sprites(
      sprites, font, run, origin + Vec2d{1, 1}, extent, {0, 0, 0, 0.85f * announcement.opacity}
  );
  append_text_sprites(sprites, font, run, origin, extent, {1, 1, 1, announcement.opacity});
}

UiPass::UiPass(
    SDL_GPUDevice *device,
    const shader::Shader &sprite,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat output_format,
    SDL_GPUSampler *nearest_sampler
) :
    device_(device), sampler_(nearest_sampler),
    sprites_(pipelines.get(sprite, straight_alpha, format_rgba8)),
    composite_(pipelines.get(sprite, premultiplied, output_format)),
    camera_(
        shader::prepare_uniform_buffer<shader::CameraUniforms>(
            sprite,
            format,
            "Camera",
            {{"pixel_to_clip",
              shader::uniform_source<
                  shader::CameraUniforms,
                  &shader::CameraUniforms::pixel_to_clip>()}}
        )
    ),
    sprite_(
        shader::prepare_uniform_buffer<UiSprite>(
            sprite,
            format,
            "UiSprite",
            {{"bounds", shader::uniform_source<UiSprite, &UiSprite::bounds>()},
             {"uv_rect", shader::uniform_source<UiSprite, &UiSprite::uv_rect>()},
             {"tint", shader::uniform_source<UiSprite, &UiSprite::tint>()},
             {"rotation_axes", shader::uniform_source<UiSprite, &UiSprite::rotation_axes>()},
             {"white_opacity", shader::uniform_source<UiSprite, &UiSprite::white_opacity>()}}
        )
    ),
    atlas_(shader::find_texture_slot(sprite, format, "atlas")) {}

UiPass::~UiPass() {
  if (target_) SDL_ReleaseGPUTexture(device_, target_);
}

void UiPass::resize(view::Viewport extent) {
  if (target_ && extent_.width == extent.width && extent_.height == extent.height) return;
  SDL_GPUTextureCreateInfo info{};
  info.type = SDL_GPU_TEXTURETYPE_2D;
  info.format = format_rgba8;
  info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
  info.width = static_cast<Uint32>(extent.width);
  info.height = static_cast<Uint32>(extent.height);
  info.layer_count_or_depth = info.num_levels = 1;
  info.sample_count = SDL_GPU_SAMPLECOUNT_1;
  auto *replacement = SDL_CreateGPUTexture(device_, &info);
  if (!replacement) throw failure("create UI overlay texture");
  if (target_) SDL_ReleaseGPUTexture(device_, target_);
  target_ = replacement;
  extent_ = extent;
}

void UiPass::rasterize(
    SDL_GPUCommandBuffer *commands,
    const view::UiGrid &grid,
    view::Viewport drawable,
    std::span<const UiSprite> sprites
) {
  // Keep the texture stable while the map rectangle animates.
  resize({drawable.width / grid.scale, drawable.height / grid.scale});
  SDL_GPUColorTargetInfo target{};
  target.texture = target_;
  target.load_op = SDL_GPU_LOADOP_CLEAR;
  target.store_op = SDL_GPU_STOREOP_STORE;
  target.cycle = true;
  auto *pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!pass) throw failure("begin UI overlay pass");
  const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> overlay{
      pass, SDL_EndGPURenderPass
  };

  const SDL_Rect clip{0, 0, grid.extent.width, grid.extent.height};
  SDL_SetGPUScissor(pass, &clip);
  SDL_BindGPUGraphicsPipeline(pass, sprites_);
  shader::push_uniforms(commands, camera_, pixel_camera(extent_), scratch_);
  SDL_GPUTexture *bound = nullptr;
  for (const auto &sprite : sprites) {
    if (bound != sprite.texture) {
      shader::bind_texture(pass, atlas_, sprite.texture, sampler_);
      bound = sprite.texture;
    }
    shader::push_uniforms(commands, sprite_, sprite, scratch_);
    SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
  }
}

void UiPass::composite(
    SDL_GPUCommandBuffer *commands,
    SDL_GPURenderPass *pass,
    const view::UiGrid &grid,
    view::Viewport drawable
) {
  const auto size = grid.drawable_extent();
  const UiSprite sprite{
      target_,
      {static_cast<float>(grid.origin.x),
       static_cast<float>(grid.origin.y),
       static_cast<float>(size.width),
       static_cast<float>(size.height)},
      {0, 0, float(grid.extent.width) / extent_.width, float(grid.extent.height) / extent_.height},
      {1, 1, 1, 1}
  };
  SDL_BindGPUGraphicsPipeline(pass, composite_);
  shader::push_uniforms(commands, camera_, pixel_camera(drawable), scratch_);
  shader::push_uniforms(commands, sprite_, sprite, scratch_);
  shader::bind_texture(pass, atlas_, sprite.texture, sampler_);
  SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
}

} // namespace flop::render
