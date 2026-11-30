#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <variant>

#include "flop/config/asset_path.hpp"
#include "flop/utils/color.hpp"

namespace flop::render::shader {

// available uniform provider structs that can be used by shaders
enum class UniformProvider : std::uint8_t {
  sprite_geometry,
  normal_rotation,
  celestial_lighting,
};

// represents a HLSL vector or scalar
template <class T> struct HlslComponents {
  std::array<T, 4> values{};
  std::uint8_t count{1};
};

// all supported HLSL types
using HlslValue = std::variant<
    HlslComponents<float>,
    HlslComponents<std::int32_t>,
    HlslComponents<std::uint32_t>>;

// a uniform definition entry, complete with field overrides
struct ShaderCBuffer {
  std::optional<UniformProvider> provider;
  // an omitted field means to inherit default value
  std::map<std::string, HlslValue> fields;
};

struct ShaderTexture {
  std::variant<config::AssetPath, Color> source;
  ColorSpace color_space;
};

// Resource descriptions keyed by reflected name.
struct ShaderResources {
  std::map<std::string, ShaderCBuffer> cbuffers;
  std::map<std::string, ShaderTexture> textures;
};

} // namespace flop::render::shader
