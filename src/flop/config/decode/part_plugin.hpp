#pragma once

#include <algorithm>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "flop/config/decode/color.hpp"
#include "flop/config/decode/key_curve.hpp"
#include "flop/config/decode/map_reader.hpp"
#include "flop/config/decode/material.hpp"
#include "flop/config/decode/range.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/plugins/config.hpp"

namespace flop::config {

[[nodiscard]] craft::plugin::PartPluginConfig decode_part_plugin(
    std::string name, const ConfigView &value
);
void apply_part_plugin_fields(craft::plugin::PartPluginConfig &config, const ConfigView &value);

namespace detail {

template <class T> std::map<std::string, T> decode_map(const ConfigView &field) {
  std::map<std::string, T> result;
  for (const auto &entry : field.entries())
    result.emplace(entry.key, entry.value.as<T>());
  return result;
}

inline Vec2d decode_vec(const ConfigView &field) {
  return {field.required("x").as<double>(), field.required("y").as<double>()};
}

inline void apply_fields(craft::plugin::CommandConfig &command, MapReader &reader) {
  reader.assign("auto_steerable", command.auto_steerable, &ConfigView::as<bool>);
  reader.assign("Kp", command.kp, &ConfigView::as<double>);
  reader.assign("Ki", command.ki, &ConfigView::as<double>);
  reader.assign("Kd", command.kd, &ConfigView::as<double>);
}

inline void apply_fields(craft::plugin::ReactionWheelConfig &wheel, MapReader &reader) {
  reader.assign(
      "torque",
      wheel.torque_newton_meters,
      [](const ConfigView &field) { return field.checked_finite(field.positive_double() * 1000); },
      Required::on_create
  );
}

inline void apply_fields(craft::plugin::EngineConfig &engine, MapReader &reader) {
  reader.assign("isp", engine.isp_sec, &ConfigView::positive_double, Required::on_create);
  reader.assign(
      "thrust",
      engine.thrust_newtons,
      [](const ConfigView &field) { return field.checked_finite(field.positive_double() * 1000); },
      Required::on_create
  );
  reader.assign("thrust_dir", engine.thrust_direction, decode_vec, Required::on_create);
  reader.assign(
      "propellant_ratio", engine.propellant_ratio, decode_map<double>, Required::on_create
  );
  reader.assign("particle_emitters", engine.particle_emitters, [](const ConfigView &field) {
    std::vector<std::string> result;
    for (const auto &item : field.sequence())
      result.push_back(item.nonempty_string());
    return result;
  });
  if (const auto field = reader.read("nozzle")) {
    MapReader nozzle(*field, reader.mode());
    nozzle.assign("position", engine.nozzle_position_meters, decode_vec);
    nozzle.assign("angle", engine.nozzle_angle_rad, [](const ConfigView &value) {
      return value.checked_finite(value.as<double>() * std::numbers::pi / 180.0);
    });
    nozzle.finish("Unknown nozzle field");
  }
  reader.ignore_mapping("plume");
  const auto nonnegative = [](const ConfigView &field) {
    const auto value = field.as<double>();
    if (value < 0.0) field.fail(field.mark(), "Expected a nonnegative value");
    return value;
  };
  reader.assign("flicker_speed", engine.flicker_speed, nonnegative);
  reader.assign("flicker_min", engine.flicker_min, nonnegative);
  reader.assign("flicker_max", engine.flicker_max, nonnegative);
}

inline void apply_fields(craft::plugin::ResourceConfig &container, MapReader &reader) {
  if (const auto field = reader.read("max_amount", Required::on_create)) {
    container.max_amount_units.clear();
    container.resource_order.clear();
    for (const auto &entry : field->entries()) {
      if (container.max_amount_units.emplace(entry.key, entry.value.as<double>()).second)
        container.resource_order.push_back(entry.key);
    }
  }
  reader.assign("amount", container.amount_units, decode_map<double>);
  reader.assign("priority", container.priority, decode_map<int>);
}

inline void apply_fields(craft::plugin::SpriteConfig &sprite, MapReader &reader) {
  if (const auto material = reader.read("material", Required::on_create)) {
    if (sprite.material.material_id.empty())
      sprite.material = ConfigDecoder<MaterialOverrideConfig>::decode(*material);
    else apply_material_override(sprite.material, *material);
  }
  reader.assign(
      "size_meters",
      sprite.size_meters,
      [](const ConfigView &field) {
        return Vec2d{field.required("x").positive_double(), field.required("y").positive_double()};
      },
      Required::on_create
  );
  reader.assign(
      "pivot",
      sprite.pivot,
      [](const ConfigView &field) {
        const auto component = [](const ConfigView &value) {
          const double result = value.as<double>();
          if (result < 0.0 || result > 1.0)
            value.fail(value.mark(), "Pivot must be between 0 and 1");
          return result;
        };
        return Vec2d{component(field.required("x")), component(field.required("y"))};
      },
      Required::on_create
  );
}

inline void apply_fields(craft::plugin::LightConfig &light, MapReader &reader) {
  const auto nonnegative = [](const ConfigView &field) {
    const auto value = field.as<double>();
    if (value < 0.0) field.fail(field.mark(), "Expected a nonnegative value");
    return value;
  };
  reader.assign("light_position", light.light_position_meters, decode_vec, Required::on_create);
  reader.assign("color", light.color, &ConfigDecoder<Color>::decode, Required::on_create);
  reader.assign("intensity", light.intensity, nonnegative, Required::on_create);
  reader.assign("z_offset", light.z_offset_meters, nonnegative, Required::on_create);
  reader.assign("inner_radius", light.inner_radius_meters, nonnegative, Required::on_create);
  reader.assign("outer_radius", light.outer_radius_meters, nonnegative, Required::on_create);
  reader.assign(
      "falloff",
      light.falloff,
      [](const ConfigView &field) {
        const auto value = field.as<double>();
        if (value < 0.0 || value > 1.0)
          field.fail(field.mark(), "Expected a value between 0 and 1");
        return value;
      },
      Required::on_create
  );
  reader.assign("strength", light.strength, [](const ConfigView &field) {
    const auto value = field.checked_finite(field.as<double>());
    if (value < 0.0) field.fail(field.mark(), "Expected a nonnegative strength");
    return value;
  });
}

inline std::array<double, 2> decode_particle_range(const ConfigView &field) {
  const auto range = decode_ordered_range(field);
  if (range[0] < 0.0) field.fail(field.mark(), "Expected a nonnegative range");
  return range;
}

inline void apply_fields(craft::plugin::ParticleConfig &particle, MapReader &reader) {
  reader.assign("behaviour", particle.behaviour, [](const ConfigView &field) {
    const auto value = field.as<std::string>();
    if (value == "particle:exhaust/core") return craft::plugin::ParticleBehaviourKind::exhaust_core;
    if (value == "particle:exhaust/trail")
      return craft::plugin::ParticleBehaviourKind::exhaust_trail;
    field.fail(field.mark(), "Unknown particle behaviour");
  });
  if (const auto material = reader.read("material")) {
    if (reader.mode() == ReadMode::create)
      particle.material = ConfigDecoder<MaterialOverrideConfig>::decode(*material);
    else apply_material_override(particle.material, *material);
  }
  reader.assign("line_pos", particle.line_position_meters, decode_vec, Required::on_create);
  reader.assign(
      "line_width", particle.line_width_meters, &ConfigView::positive_double, Required::on_create
  );

  reader.assign("line_angle", particle.line_angle_rad, [](const ConfigView &field) {
    return field.checked_finite(field.as<double>() * std::numbers::pi / 180.0);
  });
  reader.assign(
      "spread_angle",
      particle.spread_angle_rad,
      [](const ConfigView &field) {
        const double angle = field.as<double>();
        if (angle < 0 || angle > 180)
          field.fail(field.mark(), "Spread angle must be between 0 and 180 degrees");
        return angle * std::numbers::pi / 180.0;
      },
      Required::on_create
  );
  reader.assign(
      "lifetime",
      particle.lifetime_sec,
      [](const ConfigView &field) {
        const auto value = decode_particle_range(field);
        if (!(value[0] > 0)) field.fail(field.mark(), "Particle lifetime must be positive");
        return value;
      },
      Required::on_create
  );

  reader.assign("rate", particle.rate_per_sec, decode_particle_range, Required::on_create);

  auto start = std::pair{particle.start_size_meters, particle.start_speed_m_per_s};
  reader.assign(
      "start",
      start,
      [](const ConfigView &field) {
        return std::pair{
            decode_particle_range(field.required("size")),
            decode_particle_range(field.required("speed"))
        };
      },
      Required::on_create
  );
  particle.start_size_meters = start.first;
  particle.start_speed_m_per_s = start.second;

  auto life = particle;
  reader.assign(
      "life",
      life,
      [](const ConfigView &field) {
        craft::plugin::ParticleConfig result;
        const auto color = field.required("color");
        const auto normalized = [](double key, const ConfigView &source) {
          if (key < 0.0 || key > 1.0)
            source.fail(source.mark(), "Curve key must be between 0 and 1");
        };
        result.color = decode_key_curve<Color>(
            color.required("color"), &ConfigDecoder<Color>::decode, normalized
        );
        result.alpha =
            decode_key_curve<double>(color.required("alpha"), &ConfigView::as<double>, normalized);
        result.intensity = decode_key_curve<double>(
            color.required("intensity"), &ConfigView::as<double>, normalized
        );
        result.size = decode_key_curve<double, SmoothInterpolation>(
            field.required("size"), &ConfigView::as<double>, normalized
        );
        return result;
      },
      Required::on_create
  );

  particle.color = std::move(life.color);
  particle.alpha = std::move(life.alpha);
  particle.intensity = std::move(life.intensity);
  particle.size = std::move(life.size);
}

inline void apply_fields(
    craft::plugin::PartPluginConfig &config, const ConfigView &value, ReadMode mode
) {
  MapReader reader(value, mode);
  static_cast<void>(reader.read("id"));
  if (mode == ReadMode::create) static_cast<void>(reader.read("type"));
  else static_cast<void>(reader.read("definition"));
  reader.assign("enabled", config.enabled, &ConfigView::as<bool>);
  std::visit([&reader](auto &values) { apply_fields(values, reader); }, config.values);
  reader.finish("Unknown plugin field");
  if (const auto *light = std::get_if<craft::plugin::LightConfig>(&config.values);
      light && light->inner_radius_meters > light->outer_radius_meters) {
    const auto field =
        value.optional("inner_radius").value_or(value.optional("outer_radius").value_or(value));
    field.fail(field.mark(), "Inner radius must not exceed outer radius");
  }
  if (const auto *engine = std::get_if<craft::plugin::EngineConfig>(&config.values);
      engine && engine->flicker_min > engine->flicker_max) {
    const auto field =
        value.optional("flicker_min").value_or(value.optional("flicker_max").value_or(value));
    field.fail(field.mark(), "Flicker minimum must not exceed maximum");
  }
}

} // namespace detail

inline craft::plugin::PartPluginConfig decode_part_plugin(
    std::string name, const ConfigView &value
) {
  craft::plugin::PartPluginConfig result{std::move(name)};
  if (result.name == "CommandPlugin") {
    result.values = craft::plugin::CommandConfig{};
  } else if (result.name == "ReactionWheelPlugin") {
    result.values = craft::plugin::ReactionWheelConfig{};
  } else if (result.name == "EnginePlugin") {
    result.values = craft::plugin::EngineConfig{};
  } else if (result.name == "ResourceContainerPlugin") {
    result.values = craft::plugin::ResourceConfig{};
  } else if (result.name == "SpritePlugin") {
    result.values = craft::plugin::SpriteConfig{};
  } else if (result.name == "LightPlugin") {
    result.values = craft::plugin::LightConfig{};
  } else if (result.name == "ParticlePlugin") {
    result.values = craft::plugin::ParticleConfig{};
  } else {
    value.fail(value.mark(), "Unknown part plugin");
  }
  detail::apply_fields(result, value, detail::ReadMode::create);
  return result;
}

inline void apply_part_plugin_fields(
    craft::plugin::PartPluginConfig &config, const ConfigView &value
) {
  detail::apply_fields(config, value, detail::ReadMode::override);
}

} // namespace flop::config
