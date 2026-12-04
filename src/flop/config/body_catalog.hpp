#pragma once

#include <vector>

#include "flop/config/asset_path.hpp"
#include "flop/config/body_visual_config.hpp"
#include "flop/world/body_config.hpp"

namespace flop::config {

struct BodyDefinition {
  world::BodyConfig physical;
  BodyVisualConfig visual;
};

// Read <folder>/<folder>.yaml for each immediate body folder. Keep the root first
// for the initial camera focus, and order the other bodies by folder address.
[[nodiscard]] std::vector<BodyDefinition> load_body_catalog(const AssetResolver &resolver);

} // namespace flop::config
