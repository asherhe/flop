#pragma once

#include <algorithm>
#include <cmath>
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

inline void apply_fields(craft::plugin::DecouplerConfig &decoupler, MapReader &reader) {
  reader.assign(
      "detach_node", decoupler.detach_node, &ConfigView::nonempty_string, Required::on_create
  );
  reader.assign(
      "impulse",
      decoupler.impulse_kg_m_per_s,
      [](const ConfigView &field) {
        const double value = field.as<double>();
        if (value < 0) field.fail(field.mark(), "Expected a nonnegative impulse");
        return value;
      },
      Required::on_create
  );
  reader.assign(
      "direction",
      decoupler.direction,
      [](const ConfigView &field) {
        const auto direction = decode_vec(field);
        const double length = std::hypot(direction.x, direction.y);
        if (!std::isfinite(length) || length == 0)
          field.fail(field.mark(), "Invalid impulse direction");
        return direction / length;
      },
      Required::on_create
  );
  if (reader.mode() == ReadMode::override)
    reader.assign("consumed", decoupler.consumed, &ConfigView::as<bool>);
}

inline void apply_fields(craft::plugin::EngineConfig &engine, MapReader &reader) {
  reader.assign("isp", engine.isp_sec, &ConfigView::positive_double, Required::on_create);
  reader.assign(
      "thrust",
      engine.thrust_newtons,
      [](const ConfigView &field) { return field.checked_finite(field.positive_double() * 1000); },
      Required::on_create
  );
  reader.assign(
      "propellant_ratio", engine.propellant_ratio, decode_map<double>, Required::on_create
  );
  if (const auto field = reader.read("particle_emitters")) {
    MapReader bindings(*field, reader.mode());
    bindings.assign("core", engine.particle_emitters[0], &ConfigView::nonempty_string);
    bindings.assign("trail", engine.particle_emitters[1], &ConfigView::nonempty_string);
    bindings.finish("Unknown particle emitter role");
  }
  if (const auto field = reader.read("nozzle")) {
    MapReader nozzle(*field, reader.mode());
    nozzle.assign("position", engine.nozzle_position_meters, decode_vec);
    nozzle.assign("angle", engine.nozzle_angle_rad, [](const ConfigView &value) {
      return value.checked_finite(value.as<double>() * std::numbers::pi / 180.0);
    });
    nozzle.finish("Unknown nozzle field");
  }
  const auto nonnegative = [](const ConfigView &field) {
    const auto value = field.as<double>();
    if (value < 0.0) field.fail(field.mark(), "Expected a nonnegative value");
    return field.checked_finite(value);
  };
  // presence of the gimbal key means the engine has a gimbal
  if (const auto field = reader.read("gimbal")) {
    if (reader.mode() == ReadMode::create) engine.gimbal.emplace();
    if (!engine.gimbal)
      field->fail(field->mark(), "Cannot override a gimbal the engine does not define");
    MapReader gimbal(*field, reader.mode());
    gimbal.assign(
        "angle",
        engine.gimbal->max_angle_rad,
        [](const ConfigView &value) {
          const double degrees = value.as<double>();
          if (degrees < 0.0) value.fail(value.mark(), "Gimbal angle must be nonnegative");
          return value.checked_finite(degrees * std::numbers::pi / 180.0);
        },
        Required::on_create
    );
    gimbal.assign(
        "max_rate",
        engine.gimbal->max_rate_rad_per_s,
        [](const ConfigView &value) {
          // zero is authored instantaneous slew, not an error
          const double degrees = value.as<double>();
          if (degrees < 0.0) value.fail(value.mark(), "Gimbal max rate must be nonnegative");
          return value.checked_finite(degrees * std::numbers::pi / 180.0);
        },
        Required::on_create
    );
    gimbal.assign(
        "max_rate_time",
        engine.gimbal->max_rate_time_sec,
        nonnegative,
        Required::on_create
    );
    if (const auto sprite = gimbal.read("nozzle_sprite", Required::on_create)) {
      MapReader nozzle_sprite(*sprite, reader.mode());
      nozzle_sprite.assign(
          "id", engine.gimbal->nozzle_sprite_id, &ConfigView::nonempty_string, Required::on_create
      );
      nozzle_sprite.assign("pivot", engine.gimbal->pivot_meters, decode_vec, Required::on_create);
      nozzle_sprite.finish("Unknown gimbal nozzle sprite field");
    }
    gimbal.finish("Unknown gimbal field");
  }
  if (const auto field = reader.read("screen_shake")) {
    MapReader shake(*field, reader.mode());
    shake.assign("factor", engine.screen_shake_factor, nonnegative);
    shake.assign("frequency_hz", engine.screen_shake_frequency_hz, nonnegative);
    shake.finish("Unknown engine screen shake field");
  }
  if (const auto field = reader.read("flicker")) {
    MapReader flicker(*field, reader.mode());
    flicker.assign("light", engine.flicker_light_id, &ConfigView::nonempty_string);
    flicker.assign("speed", engine.flicker_speed, nonnegative);
    flicker.assign("min_strength", engine.flicker_min, nonnegative);
    flicker.assign("max_strength", engine.flicker_max, nonnegative);
    flicker.finish("Unknown engine flicker field");
  }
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
  if (const auto field = reader.read("quad", Required::on_create)) {
    MapReader quad(*field, reader.mode());
    quad.assign("center", sprite.quad.center_meters, decode_vec, Required::on_create);
    quad.assign(
        "size",
        sprite.quad.size_meters,
        [](const ConfigView &value) {
          return Vec2d{value.required("x").positive_double(), value.required("y").positive_double()};
        },
        Required::on_create
    );
    quad.assign("angle", sprite.quad.angle_rad, [](const ConfigView &value) {
      return value.checked_finite(value.as<double>() * std::numbers::pi / 180.0);
    });
    quad.assign("z_layer", sprite.quad.z_layer, &ConfigView::as<int>);
    quad.finish("Unknown sprite quad field");
  }
}

inline void apply_fields(craft::plugin::LightConfig &light, MapReader &reader) {
  const auto nonnegative = [](const ConfigView &field) {
    const auto value = field.as<double>();
    if (value < 0.0) field.fail(field.mark(), "Expected a nonnegative value");
    return field.checked_finite(value);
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
  if (const auto field = reader.read("emitter", Required::on_create)) {
    MapReader emitter(*field, reader.mode());
    emitter.assign("line_pos", particle.line_position_meters, decode_vec, Required::on_create);
    emitter.assign(
        "line_width", particle.line_width_meters, &ConfigView::positive_double, Required::on_create
    );
    emitter.assign("line_angle", particle.line_angle_rad, [](const ConfigView &v) {
      return v.checked_finite(v.as<double>() * std::numbers::pi / 180.0);
    });
    emitter.assign(
        "spread_angle",
        particle.spread_angle_rad,
        [](const ConfigView &v) {
          const double angle = v.as<double>();
          if (angle < 0 || angle > 180)
            v.fail(v.mark(), "Spread angle must be between 0 and 180 degrees");
          return angle * std::numbers::pi / 180.0;
        },
        Required::on_create
    );
    emitter.assign("rate", particle.rate_per_sec, decode_particle_range, Required::on_create);
    emitter.assign(
        "speed", particle.start_speed_m_per_s, decode_particle_range, Required::on_create
    );
    emitter.assign("spin", particle.spin_rad_per_s, [](const ConfigView &v) {
      auto spin = decode_ordered_range(v);
      for (auto &value : spin)
        value = v.checked_finite(value * std::numbers::pi / 180.0);
      return spin;
    });
    emitter.finish("Unknown particle emitter field");
  }
  if (const auto field = reader.read("particle", Required::on_create)) {
    MapReader properties(*field, reader.mode());
    properties.assign("behaviour", particle.behaviour, [](const ConfigView &v) {
      if (v.as<std::string>() == "particle:linear-quad")
        return craft::plugin::ParticleBehaviourKind::linear_quad;
      v.fail(v.mark(), "Unknown particle behaviour");
    });
    properties.assign(
        "lifetime",
        particle.lifetime_sec,
        [](const ConfigView &v) {
          const auto range = decode_particle_range(v);
          if (!(range[0] > 0)) v.fail(v.mark(), "Particle lifetime must be positive");
          return range;
        },
        Required::on_create
    );
    if (const auto size = properties.read("size", Required::on_create)) {
      MapReader size_reader(*size, reader.mode());
      size_reader.assign(
          "start", particle.start_size_meters, decode_particle_range, Required::on_create
      );
      size_reader.assign(
          "lifetime",
          particle.size,
          [](const ConfigView &v) {
            return decode_key_curve<double, SmoothInterpolation>(
                v, &ConfigView::as<double>, [](double key, const ConfigView &source) {
                  if (key < 0 || key > 1)
                    source.fail(source.mark(), "Curve key must be between 0 and 1");
                }
            );
          },
          Required::on_create
      );
      size_reader.finish("Unknown particle size field");
    }
    if (const auto color = properties.read("color", Required::on_create)) {
      MapReader color_reader(*color, reader.mode());
      if (const auto life = color_reader.read("lifetime", Required::on_create)) {
        MapReader curves(*life, reader.mode());
        const auto normalized = [](double key, const ConfigView &source) {
          if (key < 0 || key > 1) source.fail(source.mark(), "Curve key must be between 0 and 1");
        };
        curves.assign(
            "color",
            particle.color,
            [&](const ConfigView &v) {
              return decode_key_curve<Color>(v, &ConfigDecoder<Color>::decode, normalized);
            },
            Required::on_create
        );
        curves.assign(
            "alpha",
            particle.alpha,
            [&](const ConfigView &v) {
              return decode_key_curve<double>(v, &ConfigView::as<double>, normalized);
            },
            Required::on_create
        );
        curves.assign(
            "intensity",
            particle.intensity,
            [&](const ConfigView &v) {
              return decode_key_curve<double>(v, &ConfigView::as<double>, normalized);
            },
            Required::on_create
        );
        curves.finish("Unknown particle color curve");
      }
      color_reader.finish("Unknown particle color field");
    }
    if (const auto material = properties.read("material")) {
      if (reader.mode() == ReadMode::create)
        particle.material = ConfigDecoder<MaterialOverrideConfig>::decode(*material);
      else apply_material_override(particle.material, *material);
    }
    properties.finish("Unknown particle field");
  }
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
    const auto flicker = value.optional("flicker");
    const auto field = flicker ? flicker->optional("min_strength")
                                     .value_or(flicker->optional("max_strength").value_or(*flicker))
                               : value;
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
  } else if (result.name == "DecouplerPlugin") {
    result.values = craft::plugin::DecouplerConfig{};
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
