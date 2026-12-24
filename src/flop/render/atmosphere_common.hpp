#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "flop/config/body_visual_config.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/texture_cache.hpp"

namespace flop::render {
namespace {
// Unity points camera depth toward the far side. Our surface normals point toward +z.
constexpr float sun_depth = -0.2f;
constexpr int transmittance_samples = 1024;
constexpr int sun_transmittance_width = 256;
constexpr int sun_transmittance_height = 64;

constexpr material::BlendState opaque{.enabled = false};
// Alpha masks the opaque surface. Scattered light also contributes outside that mask.
constexpr material::BlendState planet_blend{
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};

struct Composite {
  shader::Float4 bounds;
  shader::Float4 source_extent;
};

// Multiply world RGB by colored transmission while accumulating scalar opacity.
constexpr material::BlendState attenuation{
    {material::BlendFactor::zero, material::BlendFactor::src_color},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};

struct Atmosphere {
  shader::Float4 disc;    // normalized grid origin, texel size and atmosphere radius
  shader::Float4 sun;     // xyz direction, w intensity
  shader::Float4 density; // inverse scale heights, Mie asymmetry and LUT width
  shader::Float4 rayleigh;
  shader::Float4 mie;
  shader::Float4 mie_absorption;
  float show_sample_count;
  float output_transmittance;
  shader::Float4 eye;
  shader::Float4 ray;
  shader::Float4 depth_uv;
};

struct Scattering {
  double height;
  float rayleigh_height, mie_height, mie_g;
  shader::Float4 rayleigh, mie, mie_absorption;
};

Scattering scattering(const config::AtmosphereVisualConfig &config) {
  const auto number = [&](const char *name, float fallback) {
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return fallback;
    const float value = YAML::Load(field->second.value).as<float>();
    if (!std::isfinite(value)) throw std::runtime_error(std::string("invalid atmosphere ") + name);
    return value;
  };
  const auto coefficient = [&](const char *name) {
    shader::Float4 result{};
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return result;
    const auto values = YAML::Load(field->second.value);
    if (!values.IsSequence() || values.size() < 3)
      throw std::runtime_error(std::string("expected three atmosphere coefficients for ") + name);
    for (int i = 0; i < 3; ++i) {
      const auto value = values[i].as<float>();
      if (!std::isfinite(value) || value < 0.0f)
        throw std::runtime_error(std::string("invalid atmosphere coefficient for ") + name);
      result[i] = static_cast<float>(value * config.sea_level_pressure_atm);
    }
    return result;
  };
  return {
      config.height_meters,
      std::max(
          1.0f, number("_RayleighScaleHeight", static_cast<float>(config.scale_height_meters))
      ),
      std::max(1.0f, number("_MieScaleHeight", static_cast<float>(config.scale_height_meters))),
      std::clamp(number("_MiePhaseG", 0.0f), -0.99f, 0.99f),
      coefficient("_RayleighScatteringCoeff"),
      coefficient("_MieScatteringCoeff"),
      coefficient("_MieAbsorptionCoeff")
  };
}

struct AtmosphereColumn {
  double rayleigh{};
  double mie{};
};

AtmosphereColumn integrate_column(
    const Scattering &atmosphere, double radius, double impact_squared, double back, double front
) {
  AtmosphereColumn column;
  const double span = front - back;
  // Concentrate Gauss samples at the low end of the interval, as in the shader.
  constexpr int intervals = 32;
  const double offset = 0.5 / std::sqrt(3.0);
  for (int j = 0; j < 2 * intervals; ++j) {
    const double u = (j / 2 + 0.5 + (j % 2 ? offset : -offset)) / intervals;
    const double depth = back + span * u * u * u;
    const double height = std::max(0.0, std::sqrt(impact_squared + depth * depth) - 1.0);
    const double distance = 3.0 * span * u * u * radius / (2 * intervals);
    column.rayleigh += std::exp(-height * radius / atmosphere.rayleigh_height) * distance;
    column.mie += std::exp(-height * radius / atmosphere.mie_height) * distance;
  }
  return column;
}

void store_transmittance(
    std::span<std::uint16_t, 4> pixel, const Scattering &atmosphere, AtmosphereColumn column
) {
  for (int channel = 0; channel < 3; ++channel) {
    const double tau = atmosphere.rayleigh[channel] * column.rayleigh +
                       (atmosphere.mie[channel] + atmosphere.mie_absorption[channel]) * column.mie;
    pixel[channel] = static_cast<std::uint16_t>(std::lround(65535.0 * std::exp(-tau)));
  }
  pixel[3] = 65535;
}

SDL_GPUTexture *prepare_transmittance(
    TextureCache &textures, const std::string &name, const Scattering &atmosphere, double radius
) {
  constexpr int channels = 4;
  std::array<std::uint16_t, transmittance_samples * 2 * channels> pixels{};
  const double shell = 1.0 + atmosphere.height / radius;

  // Row zero uses the cosine at the ground so the near-tangent column is well resolved.
  // Row one uses normalized altitude of the closest point and includes both halves.
  for (int row = 0; row < 2; ++row) {
    const bool ground = row == 0;
    for (int i = 0; i < transmittance_samples; ++i) {
      const double coordinate = static_cast<double>(i) / (transmittance_samples - 1);
      const double back = ground ? coordinate : 0.0;
      const double impact_squared =
          ground ? 1.0 - back * back : std::pow(std::lerp(1.0, shell, coordinate), 2);
      const double front = std::sqrt(std::max(0.0, shell * shell - impact_squared));
      auto column = integrate_column(atmosphere, radius, impact_squared, back, front);
      if (!ground) {
        column.rayleigh *= 2;
        column.mie *= 2;
      }
      const auto texel = (row * transmittance_samples + i) * channels;
      store_transmittance(
          std::span<std::uint16_t, 4>{pixels.data() + texel, 4}, atmosphere, column
      );
    }
  }
  return textures.get_rgba16("planet transmittance " + name, transmittance_samples, 2, pixels);
}


SDL_GPUTexture *prepare_sun_transmittance(
    TextureCache &textures, const std::string &name, const Scattering &atmosphere, double radius
) {
  constexpr int width = sun_transmittance_width, height = sun_transmittance_height;
  std::vector<std::uint16_t> pixels(width * height * 4);
  const double shell = 1.0 + atmosphere.height / radius;
  const double shell_horizon = std::sqrt(shell * shell - 1.0);
  // Parameterize by distance to the outer shell and distance to the ground tangent.
  // The longest path at each altitude grazes the ground.
  for (int y = 0; y < height; ++y) {
    const double horizon = shell_horizon * y / (height - 1);
    const double r_squared = 1.0 + horizon * horizon;
    const double shortest = std::max(0.0, shell - std::sqrt(r_squared));
    const double longest = horizon + shell_horizon;
    for (int x = 0; x < width; ++x) {
      const double distance = std::lerp(shortest, longest, static_cast<double>(x) / (width - 1));
      AtmosphereColumn column;
      if (distance > 0.0) {
        const double projection =
            (shell * shell - r_squared - distance * distance) / (2 * distance);
        const double impact_squared = std::max(0.0, r_squared - projection * projection);
        column = integrate_column(
            atmosphere, radius, impact_squared, std::max(0.0, projection), projection + distance
        );
        if (projection < 0.0) {
          const auto near = integrate_column(atmosphere, radius, impact_squared, 0.0, -projection);
          column.rayleigh += near.rayleigh;
          column.mie += near.mie;
        }
      }
      const auto texel = (y * width + x) * 4;
      store_transmittance(
          std::span<std::uint16_t, 4>{pixels.data() + texel, 4}, atmosphere, column
      );
    }
  }
  return textures.get_rgba16("planet sun transmittance " + name, width, height, pixels);
}


} // namespace
} // namespace flop::render
