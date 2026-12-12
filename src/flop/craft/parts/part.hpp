#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "flop/craft/ids.hpp"
#include "flop/craft/parts/config.hpp"
#include "flop/craft/plugins/part_plugin.hpp"

namespace flop::craft {

namespace plugin {
class PartPlugin;
enum class TickPhase : std::uint8_t;
} // namespace plugin
class CraftContext;
class ResourceRegistry;

// the motion of the authored part origin in the sampled frame
struct PartState {
  Vec2d position_meters;
  Vec2d velocity_m_per_s;
  double angle_rad;
  double angular_velocity_rad_per_s;
};

// one installed part. the geometry and dry properties are a read-only
// description fixed at assembly; the part additionally owns the runtime plugin
// objects built from its authored plugin configuration and drives their
// per-step behavior. move-only: it owns its runtime plugins.
class Part {
public:
  Part();
  Part(const Part &) = delete;
  Part(Part &&) noexcept;
  Part &operator=(const Part &) = delete;
  Part &operator=(Part &&) noexcept;
  ~Part();

  // read-only description fixed at assembly
  std::string type_id;
  std::string id;
  std::string name;
  Vec2d position_meters;
  double angle_rad{};
  double dry_mass_kg{};
  bool crossfeed{};
  std::vector<AttachmentNodeConfig> attachment_nodes;
  std::vector<PartAttachmentConfig> attachments;
  std::vector<plugin::PartPluginConfig> plugins;

  // build the runtime plugin objects from this part's authored plugin
  // configuration, binding each to this part's index within its craft. the
  // registry validates resource containers. each installed plugin is assigned a
  // stable id defaulting to its authored plugin name; a part may not install
  // two plugins that resolve to the same nonempty id.
  void install_plugins(const ResourceRegistry &registry, std::size_t part_index);

  // strong view of this part's authored id
  [[nodiscard]] PartId part_id() const { return PartId(id); }

  // the installed plugin with the given id, or nullptr if this part has none
  [[nodiscard]] const plugin::PartPlugin *find_plugin(const PluginId &plugin_id) const;
  [[nodiscard]] plugin::PartPlugin *find_plugin(const PluginId &plugin_id);

  // return the first plugin of the requested type, including derived types
  template <typename T> [[nodiscard]] T *get_plugin() {
    for (const auto &plugin : installed_plugins_)
      if (auto *match = dynamic_cast<T *>(plugin.get())) return match;
    return nullptr;
  }
  template <typename T> [[nodiscard]] const T *get_plugin() const {
    for (const auto &plugin : installed_plugins_)
      if (const auto *match = dynamic_cast<const T *>(plugin.get())) return match;
    return nullptr;
  }

  // advance this part by one simulation step, ticking the enabled plugins whose
  // tick phase matches. the craft drives each phase across all parts in turn.
  void step_phase(CraftContext &ctx, const plugin::StepState &step, plugin::TickPhase phase);

  [[nodiscard]] std::span<const std::unique_ptr<plugin::PartPlugin>>
  installed_plugins() const noexcept {
    return installed_plugins_;
  }

  // mutable view of the installed plugins, for callers that drive a plugin's
  // own inputs (e.g. a command plugin's throttle/steering)
  [[nodiscard]] std::span<const std::unique_ptr<plugin::PartPlugin>> installed_plugins() noexcept {
    return installed_plugins_;
  }

private:
  std::vector<std::unique_ptr<plugin::PartPlugin>> installed_plugins_;
};

} // namespace flop::craft
