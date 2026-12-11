#pragma once

#include <cstdint>
#include <variant>
#include <vector>

#include "flop/craft/autosteer.hpp"
#include "flop/world/craft_access.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/plugin_target.hpp"


namespace flop::world {

// routes external commands and held pilot input through narrow craft access
class ControlManager {
public:
  // select which craft receives held pilot input and pilot throttle commands
  struct SelectCraft {
    CraftId craft;
  };
  // set the active craft's persistent throttle
  struct SetThrottle {
    double throttle;
  };
  // enable or disable one specific installed plugin instance
  struct SetPluginEnabled {
    PluginTarget target;
    bool enabled;
  };

  struct ToggleAutoSteer {};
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
  using Command = std::variant<
      SelectCraft,
      SetThrottle,
      SetPluginEnabled,
      ToggleAutoSteer,
      AimAutoSteer,
      SelectAutoSteerHold>;

  // outcome of executing one command, in submit order
  enum class Status : std::uint8_t {
    // the command applied to its intended target
    applied,
    // the command named a craft or plugin that does not exist in the world
    missing_target,
    // the command cannot apply in the current state (e.g. a pilot throttle
    // command with no craft selected)
    unsupported,
  };
  struct Result {
    Command command;
    Status status;
  };

  explicit ControlManager(CraftAccess &access) : access_(&access) {}

  // queue a command for the next apply_commands(). commands are copied or moved
  // into the queue and resolve their targets only at execution, preserving
  // submit order.
  void submit(Command command) { pending_.push_back(std::move(command)); }

  // high time warp disables piloting and clears the active craft's inputs.
  void set_pilot_locked(bool locked);
  [[nodiscard]] bool pilot_locked() const noexcept { return pilot_locked_; }

  // replace the held sample; apply it explicitly before each world step
  void set_pilot_sample(const PilotSample &sample) noexcept {
    if (!pilot_locked_) pilot_sample_ = sample;
  }
  [[nodiscard]] PilotSample pilot_sample() const noexcept { return pilot_sample_; }

  // the craft currently receiving held pilot input, or CraftId::invalid when no
  // craft is selected
  [[nodiscard]] CraftId active_craft_id() const noexcept { return active_craft_; }

  [[nodiscard]] bool has_pending() const noexcept { return !pending_.empty(); }

  // drain commands in submission order, including while the simulation is paused
  std::vector<Result> apply_commands();
  void apply_pilot_sample();
  void advance_auto_steer(double real_dt_sec);

private:
  void clear_active_pilot_input();
  CraftAccess *access_;
  std::vector<Command> pending_;
  CraftId active_craft_{CraftId::invalid};
  PilotSample pilot_sample_{};
  bool pilot_locked_{};
};

} // namespace flop::world
