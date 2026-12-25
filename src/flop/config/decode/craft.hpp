#pragma once

#include <algorithm>
#include <cstddef>
#include <span>
#include <variant>

#include "flop/config/decode/part.hpp"
#include "flop/config/decode/part_plugin.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/config.hpp"

namespace flop::config {

namespace detail {

// a save instance seeds the craft from cartesian state. a template omits the
// orbit block entirely and leaves CraftConfig::orbit absent.
inline craft::CraftOrbitState decode_craft_orbit(const ConfigView &orbit) {
  return {
      orbit.required("parent").nonempty_string(),
      {decode_vec(orbit.required("pos")), decode_vec(orbit.required("vel"))},
      orbit.required("t0").as<double>(),
  };
}

} // namespace detail

template <> struct ConfigDecoder<craft::CraftConfig> {
  [[nodiscard]] static craft::CraftConfig decode(const ConfigView &document) {
    const auto rotation = document.required("rotation");
    craft::CraftConfig result{
        document.required("name").nonempty_string(),
        std::nullopt,
        {rotation.required("angle").as<double>(), rotation.required("momentum").as<double>()},
        {},
    };
    if (const auto orbit = document.optional("orbit")) {
      result.orbit = detail::decode_craft_orbit(*orbit);
    }
    for (const auto &part : document.required("parts").sequence())
      result.parts.push_back(ConfigDecoder<craft::PartConfig>::decode(part));
    if (const auto stages = document.optional("stages")) {
      for (const auto &stage : stages->sequence()) {
        std::vector<std::string> actions;
        for (const auto &action : stage.sequence())
          actions.push_back(action.nonempty_string());
        if (!actions.empty()) result.stages.push_back(std::move(actions));
      }
    }
    return result;
  }
};

// resolve each part's plugin configuration against its part type: copy the
// type's plugin list onto the part, then apply the craft document's per-plugin
// overrides. `craft_view` is the ConfigView of one craft mapping (its `parts`
// sequence is read for override entries and error locations). mutates `config`
// in place and marks its plugins resolved.
inline void resolve_craft_plugins(
    craft::CraftConfig &config,
    const ConfigView &craft_view,
    std::span<const craft::PartTypeConfig> part_types
) {
  const auto parts = craft_view.required("parts");
  std::vector<std::string> part_ids, plugin_ids;
  for (std::size_t index = 0; index < config.parts.size(); ++index) {
    auto &part = config.parts[index];
    if (std::ranges::find(part_ids, part.id) != part_ids.end())
      parts.at(index).required("id").fail(parts.at(index).mark(), "Duplicate part ID");
    part_ids.push_back(part.id);
    const auto type = std::ranges::find(part_types, part.type_id, &craft::PartTypeConfig::type_id);
    if (type == part_types.end())
      parts.at(index).required("type").fail(
          parts.at(index).required("type").mark(), "Unknown part type"
      );
    const auto entries = parts.at(index).required("plugins");
    std::map<std::string, std::string> instance_ids;
    for (const auto &entry : entries.sequence()) {
      const auto definition = entry.required("definition").nonempty_string();
      const auto id = entry.required("id").nonempty_string();
      if (std::ranges::find(plugin_ids, id) != plugin_ids.end())
        entry.required("id").fail(entry.mark(), "Duplicate plugin ID");
      plugin_ids.push_back(id);
      const auto source =
          std::ranges::find(type->plugins, definition, &craft::plugin::PartPluginConfig::id);
      if (source == type->plugins.end())
        entry.required("definition").fail(entry.mark(), "Unknown plugin definition");
      if (!instance_ids.emplace(definition, id).second)
        entry.required("definition").fail(entry.mark(), "Duplicate plugin definition");
      if (std::ranges::any_of(part.plugins, [&](const auto &p) { return p.id == id; }))
        entry.required("id").fail(entry.mark(), "Duplicate plugin ID");
      part.plugins.push_back(*source);
      part.plugins.back().id = id;
    }
    if (part.plugins.size() != type->plugins.size())
      entries.fail(entries.mark(), "Missing plugin instance");
    for (auto &plugin : part.plugins) {
      if (auto *engine = std::get_if<craft::plugin::EngineConfig>(&plugin.values)) {
        for (auto &target : engine->particle_emitters) {
          if (target.empty()) continue;
          const auto found = instance_ids.find(target);
          if (found == instance_ids.end())
            entries.fail(entries.mark(), "Unknown particle emitter definition");
          target = found->second;
        }
        if (engine->gimbal && !engine->gimbal->nozzle_sprite_id.empty()) {
          const auto found = instance_ids.find(engine->gimbal->nozzle_sprite_id);
          if (found == instance_ids.end())
            entries.fail(entries.mark(), "Unknown gimbal nozzle sprite definition");
          engine->gimbal->nozzle_sprite_id = found->second;
        }
        if (!engine->flicker_light_id.empty()) {
          const auto found = instance_ids.find(engine->flicker_light_id);
          if (found == instance_ids.end())
            entries.fail(entries.mark(), "Unknown flicker light definition");
          engine->flicker_light_id = found->second;
        }
      }
    }
    std::size_t plugin_index = 0;
    for (const auto &entry : entries.sequence())
      apply_part_plugin_fields(part.plugins[plugin_index++], entry);
    std::vector<std::string> claimed;
    for (std::size_t p = 0; p < part.plugins.size(); ++p) {
      const auto *engine = std::get_if<craft::plugin::EngineConfig>(&part.plugins[p].values);
      if (!engine) continue;
      for (const auto &target : engine->particle_emitters) {
        if (target.empty()) continue;
        const auto found =
            std::ranges::find(part.plugins, target, &craft::plugin::PartPluginConfig::id);
        if (found == part.plugins.end() ||
            !std::holds_alternative<craft::plugin::ParticleConfig>(found->values))
          entries.at(p).fail(entries.at(p).mark(), "Unknown or non-particle emitter ID: " + target);
        if (std::ranges::find(claimed, target) != claimed.end())
          entries.at(p).fail(
              entries.at(p).mark(), "Particle emitter referenced more than once: " + target
          );
        claimed.push_back(target);
      }
      if (engine->gimbal && !engine->gimbal->nozzle_sprite_id.empty()) {
        const auto &target = engine->gimbal->nozzle_sprite_id;
        const auto found =
            std::ranges::find(part.plugins, target, &craft::plugin::PartPluginConfig::id);
        if (found == part.plugins.end() ||
            !std::holds_alternative<craft::plugin::SpriteConfig>(found->values))
          entries.at(p).fail(
              entries.at(p).mark(), "Unknown or non-sprite nozzle sprite ID: " + target
          );
        if (std::ranges::find(claimed, target) != claimed.end())
          entries.at(p).fail(
              entries.at(p).mark(), "Nozzle sprite referenced more than once: " + target
          );
        claimed.push_back(target);
      }
      if (!engine->flicker_light_id.empty()) {
        const auto &target = engine->flicker_light_id;
        const auto found =
            std::ranges::find(part.plugins, target, &craft::plugin::PartPluginConfig::id);
        if (found == part.plugins.end() ||
            !std::holds_alternative<craft::plugin::LightConfig>(found->values))
          entries.at(p).fail(
              entries.at(p).mark(), "Unknown or non-light flicker light ID: " + target
          );
        if (std::ranges::find(claimed, target) != claimed.end())
          entries.at(p).fail(
              entries.at(p).mark(), "Flicker light referenced more than once: " + target
          );
        claimed.push_back(target);
      }
    }
  }
  config.plugins_resolved = true;
}

// resolve part templates while the craft YAML is still available for overrides
[[nodiscard]] inline craft::CraftConfig load_craft_config(
    const AssetResolver &resolver,
    const AssetPath &path,
    std::span<const craft::PartTypeConfig> part_types
) {
  const auto document = detail::read_config(resolver, path);
  const ConfigView root(document, path.address());
  root.validate_unique_keys();
  auto result = ConfigDecoder<craft::CraftConfig>::decode(root);
  resolve_craft_plugins(result, root, part_types);
  result.instantiate_ids = true;
  for (const auto &part : result.parts) {
    for (const auto &plugin : part.plugins) {
      const auto *sprite = std::get_if<craft::plugin::SpriteConfig>(&plugin.values);
      if (!sprite) continue;
      for (const auto &[name, texture] : sprite->material.settings.resources.textures) {
        if (const auto *path = std::get_if<AssetReference>(&texture.source))
          static_cast<void>(path->resolve(resolver));
      }
    }
  }
  return result;
}

} // namespace flop::config
