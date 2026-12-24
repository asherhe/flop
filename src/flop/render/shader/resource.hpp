#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "flop/render/shader/shader.hpp"

struct SDL_GPUTexture;
struct SDL_GPUSampler;

namespace flop::view {
struct SpriteSunlight;
struct SpritePlanetShine;
} // namespace flop::view

namespace flop::render::shader {

using Float2 = std::array<float, 2>;
using Float4 = std::array<float, 4>;

struct CameraUniforms {
  Float4 pixel_to_clip;
};

struct QuadGeometry {
  Float2 origin_pixels;
  Float4 xy_axis;
};

struct SpriteLightingInputs {
  const view::SpriteSunlight &sun;
  const view::SpritePlanetShine &planet_shine;
};

struct TerrainInputs {
  Float4 albedo;
  Float4 sun_direction;
  Float2 world_to_view;
};

struct UniformProviders {
  const QuadGeometry &quad;
  const CameraUniforms &camera;
  const SpriteLightingInputs *sprite_lighting{};
  const Float4 *particle_color{};
  const Float4 *sprite_rotation{};
  const TerrainInputs *terrain{};
};

template <class Inputs> using UniformReader = const void *(*)(const Inputs &);

template <class Inputs> struct UniformWrite {
  unsigned offset;
  std::size_t size;
  UniformReader<Inputs> read;
};

template <class Inputs> struct UniformBuffer {
  Stage stage;
  unsigned slot;
  std::vector<std::byte> bytes;
  std::vector<UniformWrite<Inputs>> writes;
};

using ShaderCBuffer = UniformBuffer<UniformProviders>;

enum class TextureSource { material, local_light, lighting };

struct ShaderTexture {
  Stage stage;
  unsigned slot;
  TextureSource source;
  SDL_GPUTexture *texture;
  SDL_GPUSampler *sampler;
};

struct ShaderResources {
  std::vector<ShaderCBuffer> cbuffers;
  std::vector<ShaderTexture> textures;
};

} // namespace flop::render::shader
