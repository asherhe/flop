#include "flop/render/material/uniform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <variant>
#include <vector>

#include "flop/config/load.hpp"
#include "flop/config/material_config.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/view/lighting.hpp"

namespace flop::render::material {
namespace {

using shader::ScalarType;
using shader::Stage;
using shader::UniformProviders;

struct AutomaticUniform {
  shader::UniformSource<UniformProviders> source;
  std::optional<DrawKind> draw_kind{};
};

template <auto Read> AutomaticUniform automatic_uniform_from(std::optional<DrawKind> draw_kind) {
  return {shader::uniform_source<UniformProviders, Read>(), draw_kind};
}

std::optional<AutomaticUniform> automatic_uniform(
    Stage stage, std::string_view buffer, std::string_view field
) {
  if (buffer == "Camera" && field == "pixel_to_clip")
    return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
      return inputs.camera.pixel_to_clip;
    }>(std::nullopt);
  const bool particle_geometry = stage == Stage::vertex && buffer == "ParticleGeometry";
  if (buffer == "SpriteGeometry" || particle_geometry) {
    if (field == "origin_pixels")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.quad.origin_pixels;
      }>(std::nullopt);
    if (field == "xy_axis")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.quad.xy_axis;
      }>(std::nullopt);
  }
  if (particle_geometry && field == "color")
    return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
      return *inputs.particle_color;
    }>(DrawKind::particle);
  if (stage == Stage::vertex && buffer == "NormalGeometry" && field == "rotation")
    return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
      return *inputs.sprite_rotation;
    }>(DrawKind::sprite);
  if (stage == Stage::vertex && buffer == "TerrainNormal" && field == "world_to_view")
    return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
      return inputs.terrain->world_to_view;
    }>(DrawKind::terrain);
  if (buffer == "TerrainLighting") {
    if (field == "terrain_albedo")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.terrain->albedo;
      }>(DrawKind::terrain);
    if (field == "sun_direction")
      return automatic_uniform_from<[](const UniformProviders &inputs) -> const auto & {
        return inputs.terrain->sun_direction;
      }>(DrawKind::terrain);
  }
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

void prepare_uniform_field(
    shader::ShaderCBuffer &buffer,
    std::string_view buffer_name,
    const shader::ReflectedUniformMember &field,
    DrawKind draw_kind,
    const config::MaterialUniformConfig *value
) {
  const auto automatic = automatic_uniform(buffer.stage, buffer_name, field.name);
  if (!value) {
    if (!automatic)
      throw std::runtime_error("Missing uniform value for " + std::string(field.name));
    // The template's zero bytes supply recognized inputs absent from this draw.
    if (automatic->draw_kind && *automatic->draw_kind != draw_kind) return;
    const auto &source = automatic->source;
    if (source.type != field.type || source.components < field.components)
      throw std::runtime_error(
          "Automatic uniform " + std::string(field.name) +
          " does not match its reflected type or component count"
      );
    buffer.writes.push_back({field.offset, field.components * sizeof(std::uint32_t), source.read});
    return;
  }
  const auto copy = [&](const auto &components) {
    std::memcpy(
        buffer.bytes.data() + field.offset,
        components.data(),
        sizeof(components.front()) * field.components
    );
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
