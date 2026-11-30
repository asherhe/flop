#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "flop/render/shader/shader.hpp"

struct SDL_GPUTexture;
struct SDL_GPUSampler;

namespace flop::render::shader {

using Float4 = std::array<float, 4>;

enum class UniformInput {
  origin_viewport,
  xy_axis,
  sun_direction,
  sun_color,
  planet_shine_direction_and_spread,
  planet_shine_color,
  particle_color,
  count,
};

struct DrawUniforms {
  [[nodiscard]] Float4 &operator[](UniformInput input) noexcept {
    return values[static_cast<std::size_t>(input)];
  }
  [[nodiscard]] const Float4 &operator[](UniformInput input) const noexcept {
    return values[static_cast<std::size_t>(input)];
  }

private:
  std::array<Float4, static_cast<std::size_t>(UniformInput::count)> values{};
};

struct UniformWrite {
  unsigned offset;
  UniformInput input;
};

struct ShaderCBuffer {
  Stage stage;
  unsigned slot;
  std::vector<std::byte> bytes;
  std::vector<UniformWrite> writes;
};

struct ShaderTexture {
  Stage stage;
  unsigned slot;
  // A null texture selects the current local-light attachment.
  SDL_GPUTexture *texture;
  SDL_GPUSampler *sampler;
};

struct ShaderResources {
  std::vector<ShaderCBuffer> cbuffers;
  std::vector<ShaderTexture> textures;
  // Shared by the sprite scene draw and its normal prepass.
  std::optional<Float4> origin_viewport_override, xy_axis_override;
  SDL_GPUTexture *albedo{};
  SDL_GPUTexture *normal_map{};
};

} // namespace flop::render::shader
