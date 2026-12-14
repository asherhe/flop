#pragma once

#include <utility>
#include <vector>

#include "flop/craft/resource_registry.hpp"
#include "flop/orbit/origin.hpp"
#include "flop/world/universe_context.hpp"

namespace flop::testing {

// minimal UniverseContext for tests that need a craft without a full Universe.
// owns an orbital origin hierarchy and a resource registry and hands out
// read-only references to them, exactly as Universe does in production.
class StubUniverseContext : public world::UniverseContext {
public:
  explicit StubUniverseContext(
      orbit::OriginHierarchy origins, std::vector<craft::ResourceTypeConfig> resources = {}
  ) : origins_(std::move(origins)), resources_(std::move(resources)) {}

  [[nodiscard]] double ut_sec() const override { return 0.0; }
  [[nodiscard]] const craft::ResourceRegistry &resources() const override { return resources_; }
  [[nodiscard]] const orbit::OriginHierarchy &orbital_origins() const override { return origins_; }

private:
  orbit::OriginHierarchy origins_;
  craft::ResourceRegistry resources_;
};

} // namespace flop::testing
