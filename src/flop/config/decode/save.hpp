#pragma once

#include <algorithm>
#include <cstddef>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "flop/config/decode/craft.hpp"
#include "flop/config/decode/part.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/config.hpp"
#include "flop/craft/parts/config.hpp"

namespace flop::config {

namespace detail {

template <class ResolveParts>
[[nodiscard]] std::vector<craft::CraftConfig> decode_saved_crafts(
    const AssetResolver &resolver, const AssetPath &path, ResolveParts resolve_parts
) {
  const auto document = read_config(resolver, path);
  const ConfigView root(document, path.address());
  root.validate_unique_keys();

  const auto craft_field = root.required("craft");
  std::vector<craft::CraftConfig> result;
  std::vector<std::string> part_ids, plugin_ids;
  for (const auto &craft_view : craft_field.sequence()) {
    craft_view.validate_unique_keys();
    auto config = ConfigDecoder<craft::CraftConfig>::decode(craft_view);
    if (!config.orbit.has_value()) {
      craft_view.fail(
          craft_view.mark(), "A saved craft must state its orbit; templates cannot be placed"
      );
    }
    resolve_parts(config, craft_view);
    config.persistent_instance = true;
    for (std::size_t i = 0; i < config.parts.size(); ++i) {
      const auto &part = config.parts[i];
      const auto part_view = craft_view.required("parts").at(i);
      if (std::ranges::find(part_ids, part.id) != part_ids.end())
        part_view.required("id").fail(part_view.mark(), "Duplicate part ID in save");
      part_ids.push_back(part.id);
      for (std::size_t j = 0; j < part.plugins.size(); ++j) {
        const auto &id = part.plugins[j].id;
        const auto entry = part_view.required("plugins").at(j);
        if (std::ranges::find(plugin_ids, id) != plugin_ids.end())
          entry.required("id").fail(entry.mark(), "Duplicate plugin ID in save");
        plugin_ids.push_back(id);
      }
    }
    result.push_back(std::move(config));
  }
  return result;
}

} // namespace detail

struct LoadedSave {
  std::vector<craft::CraftConfig> crafts;
  std::vector<craft::PartTypeConfig> part_types;
};

// Saves carry placed craft in document order, including each orbit and live balance.
// Load part definitions on first use and apply overrides to each installed part.
[[nodiscard]] inline LoadedSave load_save(const AssetResolver &resolver, const AssetPath &path) {
  LoadedSave save;
  save.crafts = detail::decode_saved_crafts(
      resolver, path, [&](craft::CraftConfig &config, const ConfigView &craft_view) {
        for (std::size_t index = 0; index < config.parts.size(); ++index) {
          const auto &id = config.parts[index].type_id;
          const auto existing =
              std::ranges::find(save.part_types, id, &craft::PartTypeConfig::type_id);
          if (existing != save.part_types.end()) continue;
          try {
            save.part_types.push_back(load_part_type(resolver, id));
          } catch (const std::invalid_argument &error) {
            const auto field = craft_view.required("parts").at(index).required("type");
            field.fail(field.mark(), error.what());
          }
        }
        resolve_craft_plugins(config, craft_view, save.part_types);
      }
  );
  return save;
}

// Decode against a caller-supplied catalog when the part definitions are already available.
[[nodiscard]] inline std::vector<craft::CraftConfig> load_save(
    const AssetResolver &resolver,
    const AssetPath &path,
    std::span<const craft::PartTypeConfig> part_types
) {
  return detail::decode_saved_crafts(
      resolver, path, [&](craft::CraftConfig &config, const ConfigView &craft_view) {
        resolve_craft_plugins(config, craft_view, part_types);
      }
  );
}

} // namespace flop::config
