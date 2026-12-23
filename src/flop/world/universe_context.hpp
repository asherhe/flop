#pragma once

// self-contained accessor interface for the shared managers a craft needs from
// its world. kept free of includes (only forward declarations) so that lower
// layers such as flop::craft can depend on it without pulling in flop::world,
// which would otherwise be a dependency cycle. flop::world::Universe implements
// this interface; callers that use the returned references include the concrete
// manager headers themselves.

#include "flop/orbit/origin_id.hpp"

namespace flop::orbit {
class OriginHierarchy;
}

namespace flop::craft {
class ResourceRegistry;
}

namespace flop::world {

class UniverseContext {
public:
  UniverseContext() = default;
  UniverseContext(const UniverseContext &) = default;
  UniverseContext(UniverseContext &&) = default;
  UniverseContext &operator=(const UniverseContext &) = default;
  UniverseContext &operator=(UniverseContext &&) = default;
  virtual ~UniverseContext() = default;

  [[nodiscard]] virtual double ut_sec() const = 0;
  [[nodiscard]] virtual double body_rotation_rate_rad_per_s(orbit::OriginId) const noexcept {
    return 0.0;
  }

  [[nodiscard]] virtual const craft::ResourceRegistry &resources() const = 0;
  [[nodiscard]] virtual const orbit::OriginHierarchy &orbital_origins() const = 0;
};

} // namespace flop::world
