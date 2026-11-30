#include "flop/render/material/uniform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "flop/config/load.hpp"
#include "flop/config/material_config.hpp"
#include "flop/render/shader/resource.hpp"
#include "flop/view/lighting.hpp"

namespace flop::render::material {
namespace {

using shader::GeometryOverride;
using shader::ScalarType;
using shader::ShaderResources;
using shader::Stage;
using shader::UniformProviders;

struct AutomaticUniform {
  shader::UniformReader read;
  ScalarType type;
  unsigned components;
  std::optional<DrawKind> draw_kind{};
  std::optional<GeometryOverride> ShaderResources::*geometry_override{};
};

template <class T> std::span<const T, 1> uniform_elements(const T &value) {
  return std::span<const T, 1>{&value, 1};
}

template <class T, std::size_t N>
std::span<const T, N> uniform_elements(const std::array<T, N> &value) {
  return std::span{value};
}

template <class T> constexpr ScalarType uniform_scalar_type() {
  if constexpr (std::is_same_v<T, float>) {
    return ScalarType::float32;
  } else if constexpr (std::is_same_v<T, std::int32_t>) {
    return ScalarType::int32;
  } else {
    static_assert(std::is_same_v<T, std::uint32_t>, "Unsupported automatic uniform scalar type");
    return ScalarType::uint32;
  }
}

template <auto Read>
AutomaticUniform automatic_uniform_from(
    std::optional<DrawKind> draw_kind,
    std::optional<GeometryOverride> ShaderResources::*geometry_override = nullptr
) {
  using Value = decltype(Read(std::declval<const UniformProviders &>()));
  using Elements = decltype(uniform_elements(std::declval<Value>()));
  using Scalar = typename Elements::value_type;
  static_assert(std::is_lvalue_reference_v<Value>);
  static_assert(Elements::extent >= 1 && Elements::extent <= 4);
  static_assert(sizeof(Scalar) == sizeof(std::uint32_t));
  return {
      [](const UniformProviders &inputs) -> const void * {
        return uniform_elements(Read(inputs)).data();
      },
      uniform_scalar_type<Scalar>(),
      Elements::extent,
      draw_kind,
      geometry_override
  };
}

std::optional<AutomaticUniform> automatic_uniform(
    Stage stage, std::string_view buffer, std::string_view field
) {
  const bool particle_geometry = stage == Stage::vertex && buffer == "ParticleGeometry";
  if (buffer == "SpriteGeometry" || particle_geometry) {
    if (field == "origin_viewport")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.quad.origin_viewport;
      }>(std::nullopt, &ShaderResources::origin_viewport_override);
    if (field == "xy_axis")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.quad.xy_axis;
      }>(std::nullopt, &ShaderResources::xy_axis_override);
  }
  if (particle_geometry && field == "color")
    return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
      return *inputs.particle_color;
    }>(DrawKind::particle);
  if (buffer == "SpriteLighting") {
    if (field == "sun_direction")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.sprite_lighting->sun.direction;
      }>(DrawKind::sprite);
    if (field == "sun_color")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.sprite_lighting->sun.color;
      }>(DrawKind::sprite);
    if (field == "planet_shine_direction_and_spread")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.sprite_lighting->planet_shine.direction_and_spread;
      }>(DrawKind::sprite);
    if (field == "planet_shine_color")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.sprite_lighting->planet_shine.color;
      }>(DrawKind::sprite);
  }
  return std::nullopt;
}

template <class T>
std::array<T, 4> decode_uniform(const config::MaterialUniformConfig &value, unsigned components) {
  const auto fail = [&](std::string_view message) {
    throw config::ConfigError(
        value.source_address, value.key_path, value.mark, std::string(message)
    );
  };
  const auto decode = [&](const std::string &text) {
    if constexpr (std::is_unsigned_v<T>) {
      if (text.starts_with('-')) fail("Expected a nonnegative integer");
    }
    try {
      const auto result = YAML::Node(text).as<T>();
      if constexpr (std::is_floating_point_v<T>) {
        if (!std::isfinite(result)) fail("Expected a finite uniform value");
      }
      return result;
    } catch (const YAML::Exception &) {
      fail("Invalid value for the reflected uniform type");
      throw;
    }
  };
  std::array<T, 4> result{};
  if (const auto *scalar = std::get_if<std::string>(&value.value)) {
    if (components != 1) fail("Expected a vector for the reflected uniform type");
    result[0] = decode(*scalar);
  } else {
    const auto &vector = std::get<std::vector<std::string>>(value.value);
    if (vector.size() != components) fail("Unexpected uniform vector length");
    std::ranges::transform(vector, result.begin(), decode);
  }
  return result;
}

} // namespace

UniformField read_uniform_field(
    const shader::ReflectedUniformMember &member, std::string_view buffer, unsigned buffer_size
) {
  if (member.components < 1 || member.components > 4 || member.offset > buffer_size ||
      member.size > buffer_size - member.offset ||
      member.size < member.components * sizeof(std::uint32_t) ||
      (member.type != ScalarType::float32 && member.type != ScalarType::int32 &&
       member.type != ScalarType::uint32)) {
    throw std::runtime_error(
        "Unsupported uniform layout for " + std::string(buffer) + "." + std::string(member.name)
    );
  }
  return {std::string(member.name), member.type, member.components, member.offset};
}

void prepare_uniform_field(
    shader::ShaderResources &resources,
    shader::ShaderCBuffer &buffer,
    std::string_view buffer_name,
    const UniformField &field,
    DrawKind draw_kind,
    const config::MaterialUniformConfig *value
) {
  const auto automatic = automatic_uniform(buffer.stage, buffer_name, field.name);
  if (!value) {
    if (!automatic) throw std::runtime_error("Missing uniform value for " + field.name);
    // The template's zero bytes supply recognized inputs absent from this draw.
    if (automatic->draw_kind && *automatic->draw_kind != draw_kind) return;
    if (automatic->type != field.type || automatic->components < field.components)
      throw std::runtime_error(
          "Automatic uniform " + field.name +
          " does not match its reflected type or component count"
      );
    buffer.writes.push_back(
        {field.offset, field.components * sizeof(std::uint32_t), automatic->read}
    );
    return;
  }
  const auto copy = [&](const auto &components) {
    std::memcpy(
        buffer.bytes.data() + field.offset,
        components.data(),
        sizeof(components.front()) * field.components
    );
    if (automatic && automatic->geometry_override) {
      GeometryOverride geometry{{}, field.components};
      std::transform(
          components.begin(),
          components.begin() + field.components,
          geometry.value.begin(),
          [](auto component) { return static_cast<float>(component); }
      );
      resources.*automatic->geometry_override = geometry;
    }
  };
  if (field.type == ScalarType::float32) {
    copy(decode_uniform<float>(*value, field.components));
  } else if (field.type == ScalarType::int32) {
    copy(decode_uniform<std::int32_t>(*value, field.components));
  } else {
    copy(decode_uniform<std::uint32_t>(*value, field.components));
  }
}

} // namespace flop::render::material
