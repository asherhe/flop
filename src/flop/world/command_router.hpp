#pragma once

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "flop/craft/autosteer.hpp"
#include "flop/math/vec2.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/craft_access.hpp"
#include "flop/world/craft_id.hpp"


namespace flop::world {

class ControlSession;

// routes craft commands and held pilot input through narrow craft access. commands enter only
// through a ControlSession, which tags each with its session id; the router resolves the
// session's craft at drain time, so a command never follows a controller to another craft.
class CommandRouter {
public:
  // outcome of executing one command, in submit order
  enum class Status : std::uint8_t {
    // the command applied to its intended target
    applied,
    // the command's session or its craft no longer exists in the world
    missing_target,
    // the command cannot apply in the current state (e.g. a locked throttle command)
    unsupported,
  };
  struct Result {
    ControlSessionId session;
    CraftCommand command;
    Status status;
  };

  explicit CommandRouter(CraftAccess &access) : access_(&access) {}

  void set_pilot_locked(bool locked) noexcept;
  void advance_auto_steer(double real_dt_sec);
  void track_maneuver(CraftId id, std::optional<Vec2d> direction);
  void end_maneuver_hold(CraftId id);
  [[nodiscard]] bool pilot_locked() const noexcept { return pilot_locked_; }

  [[nodiscard]] bool has_pending() const noexcept { return !pending_.empty(); }

  // drain commands in submission order, including while the simulation is paused
  std::vector<Result> apply_commands();
  // apply one session's latched held input to its craft. returns the outcome for the throttle
  // and steering write. no-op result when the session's craft is gone or input is locked.
  Status apply_held_input(ControlSessionId session, const HeldInput &input);
  void release_steering(CraftId craft);

private:
  friend class ControlSession;
  struct PendingCommand {
    ControlSessionId session;
    CraftCommand command;
  };
  // queue a session's command for the next apply_commands(), preserving submit order
  void submit(ControlSessionId session, CraftCommand command) {
    pending_.push_back({session, std::move(command)});
  }

  CraftAccess *access_;
  std::vector<PendingCommand> pending_;
  bool pilot_locked_{};
};

} // namespace flop::world
