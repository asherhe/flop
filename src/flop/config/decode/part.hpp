#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <string_view>

#include "flop/config/decode/part_plugin.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/parts/config.hpp"

namespace flop::config {

namespace detail {

inline Vec2d decode_part_position(const ConfigView &value) {
  return {value.required("x").as<double>(), value.required("y").as<double>()};
}

inline craft::AeroConfig decode_aero(const ConfigView &aero) {
  const auto axis_field = aero.required("axis");
  const auto axis = decode_part_position(axis_field);
  const auto length = axis.length();
  if (!std::isfinite(length) || length <= 0)
    axis_field.fail(axis_field.mark(), "Expected a finite, nonzero aerodynamic axis");

  const auto point_field = aero.required("application_point");
  const auto point = decode_part_position(point_field);
  if (!is_finite(point))
    point_field.fail(point_field.mark(), "Expected a finite aerodynamic application point");

  const auto nonnegative = [&](const char *key) {
    const auto field = aero.required(key);
    const auto value = field.checked_finite(field.as<double>());
    if (value < 0) field.fail(field.mark(), "Expected a nonnegative aerodynamic coefficient");
    return value;
  };
  return {
      axis / length,
      nonnegative("axial_front"),
      nonnegative("axial_rear"),
      nonnegative("transverse"),
      point,
      nonnegative("angular_damping"),
  };
}

} // namespace detail

template <> struct ConfigDecoder<craft::PartConfig> {
  [[nodiscard]] static craft::PartConfig decode(const ConfigView &document) {
    const auto pose = document.required("transform");
    craft::PartConfig result{
        document.required("type").nonempty_string(),
        document.required("id").nonempty_string(),
        document.required("name").nonempty_string(),
        detail::decode_part_position(pose.required("pos")),
        pose.required("rot").as<double>(),
        {},
        {},
    };
    for (const auto &attachment : document.required("attachments").sequence()) {
      const auto mode = attachment.required("mode");
      if (mode.as<std::string>() != "Node") mode.fail(mode.mark(), "Unsupported attachment mode");
      result.attachments.push_back({
          attachment.required("node").nonempty_string(),
          attachment.required("attach_part").nonempty_string(),
          attachment.required("attach_node").nonempty_string(),
      });
    }
    static_cast<void>(document.required("plugins").sequence());
    return result;
  }
};

template <> struct ConfigDecoder<craft::PartTypeConfig> {
  [[nodiscard]] static craft::PartTypeConfig decode(const ConfigView &document) {
    const auto mass = document.required("mass");
    craft::PartTypeConfig result{
        {},
        document.required("name").nonempty_string(),
        mass.checked_finite(mass.positive_double() * 1000),
        document.required("crossfeed").as<bool>(),
        {},
        {},
    };
    if (const auto aero = document.optional("aero")) result.aero = detail::decode_aero(*aero);
    if (const auto friction = document.optional("friction")) {
      const auto value = friction->checked_finite(friction->as<float>());
      if (value < 0) friction->fail(friction->mark(), "Expected nonnegative friction");
      result.colliders.friction = static_cast<float>(value);
    }
    if (const auto restitution = document.optional("restitution")) {
      const auto value = restitution->checked_finite(restitution->as<float>());
      if (value < 0 || value > 1)
        restitution->fail(restitution->mark(), "Expected restitution between 0 and 1");
      result.colliders.restitution = static_cast<float>(value);
    }
    if (const auto shapes = document.optional("colliders")) {
      for (const auto &polygon : shapes->sequence()) {
        auto &vertices = result.colliders.polygons.emplace_back();
        for (const auto &point : polygon.sequence()) {
          const auto [x, y] = point.as<std::array<double, 2>>();
          vertices.emplace_back(point.checked_finite(x), point.checked_finite(y));
        }
        try {
          physics::validate_collider_polygon(vertices);
        } catch (const std::invalid_argument &error) {
          polygon.fail(polygon.mark(), error.what());
        }
      }
      if (result.colliders.polygons.empty())
        shapes->fail(shapes->mark(), "Expected at least one collider polygon");
    }
    for (const auto &node : document.required("attachment_nodes").sequence()) {
      result.attachment_nodes.push_back({
          node.required("name").nonempty_string(),
          detail::decode_part_position(node.required("pos")),
      });
    }
    for (const auto &entry : document.required("plugins").sequence()) {
      auto plugin = decode_part_plugin(entry.required("type").nonempty_string(), entry);
      plugin.id = entry.required("id").nonempty_string();
      if (std::ranges::any_of(result.plugins, [&](const auto &other) {
            return other.id == plugin.id;
          }))
        entry.required("id").fail(entry.required("id").mark(), "Duplicate plugin ID");
      result.plugins.push_back(std::move(plugin));
    }
    std::vector<std::string> claimed;
    const auto entries = document.required("plugins");
    for (std::size_t i = 0; i < result.plugins.size(); ++i) {
      const auto *engine = std::get_if<craft::plugin::EngineConfig>(&result.plugins[i].values);
      if (!engine) continue;
      for (const auto &id : engine->particle_emitters) {
        if (id.empty()) continue;
        const auto found =
            std::ranges::find(result.plugins, id, &craft::plugin::PartPluginConfig::id);
        const auto source = entries.at(i).required("particle_emitters");
        if (found == result.plugins.end() ||
            !std::holds_alternative<craft::plugin::ParticleConfig>(found->values))
          source.fail(source.mark(), "Unknown or non-particle emitter ID: " + id);
        if (std::ranges::find(claimed, id) != claimed.end())
          source.fail(source.mark(), "Particle emitter referenced more than once: " + id);
        claimed.push_back(id);
      }
    }
    return result;
  }
};

// the authored part type is its asset folder name, not a duplicated YAML field
[[nodiscard]] inline craft::PartTypeConfig load_part_type(
    const AssetResolver &resolver, std::string_view type_id
) {
  const std::string id(type_id);
  if (id.empty() || id.find('/') != std::string::npos || id.find('\\') != std::string::npos)
    throw std::invalid_argument("Invalid part type ID");
  auto result = load_config<craft::PartTypeConfig>(
      resolver, AssetPath("assets/parts/" + id + "/" + id + ".yaml")
  );
  result.type_id = id;
  return result;
}

} // namespace flop::config
