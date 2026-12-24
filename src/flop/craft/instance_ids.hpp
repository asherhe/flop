#pragma once

#include <array>
#include <random>
#include <string>
#include <unordered_map>
#include <variant>

#include "flop/craft/config.hpp"

namespace flop::craft {

// Generate persistent instance IDs independently of the runtime handle allocator.
inline std::string new_instance_id(const std::string &source) {
  std::string prefix = source;
  if (source.size() > 37 && source[source.size() - 37] == '-') prefix.resize(source.size() - 37);
  std::random_device random;
  std::array<unsigned char, 16> bytes{};
  for (auto &byte : bytes)
    byte = static_cast<unsigned char>(random());
  bytes[6] = static_cast<unsigned char>((bytes[6] & 0x0f) | 0x40);
  bytes[8] = static_cast<unsigned char>((bytes[8] & 0x3f) | 0x80);
  constexpr char hex[] = "0123456789abcdef";
  std::string result = prefix + '-';
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    if (i == 4 || i == 6 || i == 8 || i == 10) result += '-';
    result += hex[bytes[i] >> 4];
    result += hex[bytes[i] & 15];
  }
  return result;
}

// Copying a craft design creates new identities and rewrites all internal
// references. Save loading does not call this: saved identities are retained.
inline void instantiate_craft_ids(CraftConfig &config) {
  std::unordered_map<std::string, std::string> parts, plugins;
  for (const auto &part : config.parts) {
    parts.emplace(part.id, new_instance_id(part.id));
    for (const auto &plugin : part.plugins)
      plugins.emplace(plugin.id, new_instance_id(plugin.id));
  }
  for (auto &part : config.parts) {
    part.id = parts.at(part.id);
    for (auto &attachment : part.attachments)
      attachment.attach_part_id = parts.at(attachment.attach_part_id);
    for (auto &plugin : part.plugins) {
      plugin.id = plugins.at(plugin.id);
      if (auto *engine = std::get_if<plugin::EngineConfig>(&plugin.values))
        for (auto &id : engine->particle_emitters)
          if (!id.empty()) id = plugins.at(id);
    }
  }
  for (auto &stage : config.stages)
    for (auto &action : stage)
      action = plugins.at(action);
  config.instantiate_ids = false;
  config.persistent_instance = true;
}
} // namespace flop::craft
