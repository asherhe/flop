#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <yaml-cpp/yaml.h>

#include "flop/config/body_visual_config.hpp"
#include "flop/config/decode/color.hpp"
#include "flop/config/load.hpp"

namespace flop::config {

namespace detail {

// render a material key as a value. currently MaterialConfig takes only strings for values
// (inherited from Unity). TODO: this is kinda ass, change it to read and store typed values more
// intelligently
inline std::string render_value(const ConfigView &value) {
  if (value.type() == YAML::NodeType::Sequence) {
    std::string text = "[";
    bool first = true;
    for (const auto &element : value.sequence()) {
      if (!first) {
        text += ", ";
      }
      first = false;
      text += render_value(element);
    }
    text += ']';
    return text;
  }
  return value.as<std::string>();
}

inline craft::plugin::MaterialConfig decode_visual_material(const ConfigView &value) {
  craft::plugin::MaterialConfig result;
  result.path = value.required("path").nonempty_string();
  if (const auto properties = value.optional("properties")) {
    for (const auto &entry : properties->entries()) {
      craft::plugin::MaterialPropertyConfig property;
      property.type = entry.value.required("type").nonempty_string();
      property.value = render_value(entry.value.required("value"));
      result.properties.emplace(entry.key, std::move(property));
    }
  }
  return result;
}

inline AtmosphereVisualConfig decode_atmosphere_visual(const ConfigView &atmosphere) {
  const auto height = atmosphere.required("height");
  const auto scale_height = atmosphere.required("scale_height");
  const auto material = atmosphere.required("material");
  AtmosphereVisualConfig result{
      // authored in kilometres; the renderer works in metres
      height.checked_finite(height.positive_double() * 1000),
      atmosphere.required("sea_level_pressure").positive_double(),
      scale_height.checked_finite(scale_height.positive_double() * 1000),
      decode_visual_material(material),
  };
  const auto properties = material.optional("properties");
  const auto property = [&](std::string_view name) -> std::optional<ConfigView> {
    if (!properties) return std::nullopt;
    if (const auto entry = properties->optional(name)) return entry->required("value");
    return std::nullopt;
  };
  const auto number = [&](std::string_view name, double fallback) {
    const auto field = property(name);
    if (!field) return static_cast<float>(fallback);
    const auto value = field->as<float>();
    if (!std::isfinite(value)) field->fail(field->mark(), "Expected a finite value");
    return value;
  };
  const auto coefficient = [&](std::string_view name) {
    std::array<float, 4> result_rgb{};
    const auto field = property(name);
    if (!field) return result_rgb;
    std::size_t i = 0;
    for (const auto &component : field->sequence()) {
      if (i == 3) break;
      const auto value = component.as<float>();
      const auto scaled = static_cast<float>(value * result.sea_level_pressure_atm);
      if (value < 0.0 || !std::isfinite(scaled))
        component.fail(component.mark(), "Expected a finite nonnegative atmosphere coefficient");
      result_rgb[i++] = scaled;
    }
    if (i < 3) field->fail(field->mark(), "Expected three atmosphere coefficients");
    return result_rgb;
  };
  result.scattering = {
      std::max(1.0f, number("_RayleighScaleHeight", result.scale_height_meters)),
      std::max(1.0f, number("_MieScaleHeight", result.scale_height_meters)),
      std::clamp(number("_MiePhaseG", 0.0), -0.99f, 0.99f),
      coefficient("_RayleighScatteringCoeff"),
      coefficient("_MieScatteringCoeff"),
      coefficient("_MieAbsorptionCoeff")
  };
  return result;
}

inline PlanetShineConfig decode_planet_shine(const ConfigView &shine) {
  return {
      ConfigDecoder<Color>::decode(shine.required("color")).srgb_to_linear(),
      shine.required("intensity").as<double>(),
  };
}

} // namespace detail

template <> struct ConfigDecoder<BodyVisualConfig> {
  [[nodiscard]] static BodyVisualConfig decode(const ConfigView &document) {
    BodyVisualConfig result;
    result.name = document.required("name").nonempty_string();
    result.color = document.required("color").nonempty_string();
    const auto surface = document.required("surface_material");
    result.surface_material = detail::decode_visual_material(surface);
    if (const auto gain = surface.optional("albedo_gain")) {
      result.albedo_gain = gain->as<float>();
      if (result.albedo_gain < 0.0f) gain->fail(gain->mark(), "Expected a nonnegative value");
    }
    // atmosphere is a map for a body with air, or `false` for one without
    const auto atmosphere = document.required("atmosphere");
    if (atmosphere.type() == YAML::NodeType::Map) {
      result.atmosphere = detail::decode_atmosphere_visual(atmosphere);
    } else if (atmosphere.as<bool>()) {
      atmosphere.fail(atmosphere.mark(), "Atmosphere must be a mapping or false");
    }
    if (const auto shine = document.optional("planet_shine")) {
      result.planet_shine = detail::decode_planet_shine(*shine);
    }
    return result;
  }
};

} // namespace flop::config
