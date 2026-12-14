#pragma once

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "flop/craft/autosteer.hpp"
#include "flop/math/vec2.hpp"
#include "flop/world/craft_access.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/plugin_target.hpp"


namespace flop::world {

// routes external commands and held pilot input through narrow craft access
class CommandRouter {
public:
  struct SetThrottle {
    CraftId craft;
    double throttle;
  };
  // enable or disable one specific installed plugin instance
  struct SetPluginEnabled {
    PluginTarget target;
    bool enabled;
  };

  struct ToggleAutoSteer {
    CraftId craft;
  };
  struct AimAutoSteer {
    CraftId craft;
    double angle_rad;
  };
  struct SelectAutoSteerHold {
    CraftId craft;
    craft::AutoSteerMode mode;
    double angle_rad;
  };

  // a typed external command. no opaque payloads: each alternative names its
  // own data and the exact craft or plugin it affects.
  using Command = std::
      variant<SetThrottle, SetPluginEnabled, ToggleAutoSteer, AimAutoSteer, SelectAutoSteerHold>;

  // outcome of executing one command, in submit order
  enum class Status : std::uint8_t {
    // the command applied to its intended target
    applied,
    // the command named a craft or plugin that does not exist in the world
    missing_target,
    // the command cannot apply in the current state (e.g. a locked throttle command)
    unsupported,
  };
  struct Result {
    Command command;
    Status status;
  };

  explicit CommandRouter(CraftAccess &access) : access_(&access) {}

  // queue a command for the next apply_commands(). commands are copied or moved
  // into the queue and resolve their targets only at execution, preserving
  // submit order.
  void submit(Command command) { pending_.push_back(std::move(command)); }

  void set_pilot_locked(bool locked) noexcept;
  void advance_auto_steer(double real_dt_sec);
  void track_maneuver(CraftId id, std::optional<Vec2d> direction);
  void end_maneuver_hold(CraftId id);
  [[nodiscard]] bool pilot_locked() const noexcept { return pilot_locked_; }

  [[nodiscard]] bool has_pending() const noexcept { return !pending_.empty(); }

  // drain commands in submission order, including while the simulation is paused
  std::vector<Result> apply_commands();
  Status apply_pilot_sample(const PilotSample &sample);
  void release_steering(CraftId craft);

private:
  CraftAccess *access_;
  std::vector<Command> pending_;
  bool pilot_locked_{};
};

} // namespace flop::world
