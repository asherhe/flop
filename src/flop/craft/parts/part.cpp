#include "flop/craft/parts/part.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugin_factory.hpp"
#include "flop/craft/plugins/plugins.hpp"

namespace flop::craft {

Part::Part() = default;
Part::Part(Part &&other) noexcept : Part() {
  *this = std::move(other);
}
Part &Part::operator=(Part &&other) noexcept {
  if (this == &other) return *this;
  type_id = std::move(other.type_id);
  id = std::move(other.id);
  runtime_id_ = other.runtime_id_;
  name = std::move(other.name);
  position_meters = other.position_meters;
  angle_rad = other.angle_rad;
  dry_mass_kg = other.dry_mass_kg;
  crossfeed = other.crossfeed;
  attachment_nodes = std::move(other.attachment_nodes);
  colliders = std::move(other.colliders);
  aero = other.aero;
  attachments = std::move(other.attachments);
  plugins = std::move(other.plugins);
  installed_plugins_ = std::move(other.installed_plugins_);
  for (const auto &plugin : installed_plugins_)
    plugin->bind_part(*this);
  return *this;
}
Part::~Part() = default;

void Part::install_plugins(const ResourceRegistry &registry, std::size_t part_index) {
  runtime_id_ = PartId(id);
  installed_plugins_.clear();
  installed_plugins_.reserve(plugins.size());
  for (const auto &plugin_config : plugins) {
    // Directly constructed configurations may omit the ID; YAML requires one.
    PluginId plugin_id(plugin_config.id.empty() ? plugin_config.name : plugin_config.id);
    if (plugin_id.empty()) {
      throw std::invalid_argument("Part '" + id + "' has a plugin with an empty id");
    }
    if (std::ranges::any_of(installed_plugins_, [&](const auto &installed) {
          return installed->id() == plugin_id;
        })) {
      throw std::invalid_argument(
          "Part '" + id + "' has duplicate plugin id '" + plugin_id.value() + "'"
      );
    }
    auto plugin = plugin::make_plugin(plugin_config, registry);
    plugin->bind_part(*this);
    plugin->set_part_index(part_index);
    plugin->set_id(std::move(plugin_id));
    installed_plugins_.push_back(std::move(plugin));
  }
  for (const auto &installed : installed_plugins_) {
    const auto *decoupler = dynamic_cast<const plugin::DecouplerPlugin *>(installed.get());
    if (!decoupler) continue;
    const auto &config = decoupler->config();
    if (std::ranges::find(attachment_nodes, config.detach_node, &AttachmentNodeConfig::name) ==
        attachment_nodes.end())
      throw std::invalid_argument("Unknown decoupler attachment node: " + config.detach_node);
    if (!std::isfinite(config.impulse_kg_m_per_s) || config.impulse_kg_m_per_s < 0 ||
        !is_finite(config.direction) || !std::isfinite(config.direction.length()) ||
        config.direction.length() == 0)
      throw std::invalid_argument("Invalid decoupler impulse");
  }
  // every declared reference must resolve to a plugin of the bound type on
  // this part, claimed by at most one reference, so a stale or mistyped
  // binding fails at installation instead of silently doing nothing
  std::vector<PluginId> claimed;
  for (auto &config : plugins) {
    for (const auto reference : plugin::plugin_references(config.values)) {
      const std::string &target = *reference.id;
      if (target.empty()) continue;
      const PluginId id(target);
      plugin::PartPlugin *bound = find_plugin(id);
      const bool type_matches = [&] {
        switch (reference.kind) {
        case plugin::PluginReferenceKind::particle_emitter:
          return dynamic_cast<plugin::ParticlePlugin *>(bound) != nullptr;
        case plugin::PluginReferenceKind::nozzle_sprite:
          return dynamic_cast<plugin::SpritePlugin *>(bound) != nullptr;
        case plugin::PluginReferenceKind::flicker_light:
          return dynamic_cast<plugin::LightPlugin *>(bound) != nullptr;
        }
        return false;
      }();
      if (!type_matches)
        throw std::invalid_argument("Unknown or mistyped plugin reference ID: " + target);
      if (std::ranges::find(claimed, id) != claimed.end())
        throw std::invalid_argument("Plugin referenced more than once: " + target);
      claimed.push_back(id);
    }
  }
}

const plugin::PartPlugin *Part::find_plugin(const PluginId &plugin_id) const {
  const auto found = std::ranges::find_if(installed_plugins_, [&](const auto &installed) {
    return installed->id() == plugin_id;
  });
  return found == installed_plugins_.end() ? nullptr : found->get();
}

plugin::PartPlugin *Part::find_plugin(const PluginId &plugin_id) {
  const auto found = std::ranges::find_if(installed_plugins_, [&](const auto &installed) {
    return installed->id() == plugin_id;
  });
  return found == installed_plugins_.end() ? nullptr : found->get();
}

void Part::step_phase(CraftContext &ctx, const plugin::StepState &step, plugin::TickPhase phase) {
  for (const auto &plugin : installed_plugins_) {
    if (plugin->enabled() && plugin->tick_phase() == phase) {
      plugin->tick(ctx, step);
    }
  }
}

} // namespace flop::craft
