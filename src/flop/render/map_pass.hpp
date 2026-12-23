#pragma once

#include <memory>
#include <span>
#include <vector>

#include "flop/render/post_processor.hpp"
#include "flop/render/shader/shader.hpp"
#include "flop/view/background_framing.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::config {
struct BodyVisualConfig;
}

namespace flop::view {
struct MapDrawData;
struct MapViewport;
struct ManeuverEditorLayout;
struct PresentedMapLabel;
} // namespace flop::view

namespace flop::render {

class PlanetPass;
class UiPass;
class BackgroundPass;

class MapPass {
public:
  MapPass(
      SDL_GPUDevice *device,
      const shader::ShaderRegistry &shaders,
      shader::ShaderFormat format,
      PipelineCache &pipelines,
      SDL_GPUTextureFormat output_format,
      SDL_GPUSampler *nearest_sampler
  );
  MapPass(const MapPass &) = delete;
  MapPass &operator=(const MapPass &) = delete;
  ~MapPass();

  void prepare(
      TextureCache &textures,
      const view::MapDrawData &map,
      std::span<const config::BodyVisualConfig> visuals
  );
  std::vector<view::PresentedMapLabel> record(
      SDL_GPUCommandBuffer *commands,
      SDL_GPUTexture *output,
      const view::MapDrawData &map,
      const view::MapViewport &viewport,
      const view::PostProcessSettings &settings,
      UiPass &ui,
      const view::ManeuverEditorLayout *editor = nullptr,
      BackgroundPass *background = nullptr,
      view::BackgroundFraming background_framing = {}
  );

private:
  struct Drawing;
  void resize(view::Viewport viewport);

  SDL_GPUDevice *device_;
  std::unique_ptr<Drawing> drawing_;
  std::unique_ptr<PlanetPass> planets_;
  PostProcessor post_process_;
  SDL_GPUTexture *scene_{};
  SDL_GPUTexture *orbits_{};
  SDL_GPUTexture *trajectories_{};
  SDL_GPUTexture *planet_coverage_{};
  SDL_GPUTexture *polar_grid_{};
  SDL_GPUTexture *display_{};
  view::Viewport extent_{};
};

} // namespace flop::render
