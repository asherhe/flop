#pragma once

#include "flop/world/command_router.hpp"

namespace flop::input {

struct PilotActions {
  double throttle_rate{};
  double steering{};
};

// one per source. a controller may exist without a window or an assignment
class PilotController {
public:
  explicit PilotController(world::CraftId craft = world::CraftId::invalid) : craft_(craft) {}
  [[nodiscard]] world::CraftId craft() const noexcept { return craft_; }
  void assign(world::CommandRouter &router, world::CraftId craft);
  void release(world::CommandRouter &router);
  void hold(PilotActions actions) { held_ = actions; }
  [[nodiscard]] world::PilotSample sample(double real_dt_sec) const;

private:
  world::CraftId craft_;
  PilotActions held_{};
};
} // namespace flop::input
