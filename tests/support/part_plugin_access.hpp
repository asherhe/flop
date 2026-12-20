#pragma once

#include <memory>
#include <utility>

#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/part_plugin.hpp"

namespace flop::craft::test {
struct PartPluginAccess {
  static void install(Part &part, std::unique_ptr<plugin::PartPlugin> plugin) {
    part.installed_plugins_.push_back(std::move(plugin));
  }
};
} // namespace flop::craft::test
