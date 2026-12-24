#pragma once

#include <span>

#include "flop/world/control_session.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::craft {
class Craft;
}

namespace flop::world {
enum class StageResult { applied, unsupported, pilot_locked, admission_failed };

// narrow access to world-owned craft for external control operations
class CraftAccess {
public:
  virtual ~CraftAccess() = default;
  virtual StageResult activate_stage(CraftId id) = 0;
  [[nodiscard]] virtual std::span<const CraftId> craft_order() const noexcept = 0;
  [[nodiscard]] virtual const craft::Craft *find_craft(CraftId id) const noexcept = 0;
  [[nodiscard]] virtual craft::Craft *mutable_craft(CraftId id) noexcept = 0;
  // the craft a session controls, or CraftId::invalid if the session has ended
  [[nodiscard]] virtual CraftId session_craft(ControlSessionId id) const noexcept = 0;
};
} // namespace flop::world
