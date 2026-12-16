#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "flop/craft/autosteer.hpp"
#include "flop/math/vec2.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/craft_access.hpp"
#include "flop/world/craft_id.hpp"


namespace flop::world {

class ControlSession;
class Universe;

struct StepWarp {
  int steps;
};
struct CancelWarp {};
struct TogglePause {};
struct SingleStep {};
using WorldCommand = std::variant<StepWarp, CancelWarp, TogglePause, SingleStep>;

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
    std::variant<CraftCommand, WorldCommand> command;
    Status status;
    struct WarpSelection {
      double requested;
      double effective;
    };
    std::optional<WarpSelection> warp;
  };

  explicit CommandRouter(CraftAccess &access) : access_(&access) {}

  void submit(WorldCommand command) {
    pending_.push_back({ControlSessionId::invalid, std::move(command)});
  }

  void set_pilot_locked(bool locked) noexcept;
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
  friend class Universe;

  std::vector<Result> drain(bool include_world_commands);
  struct PendingCommand {
    ControlSessionId session;
    std::variant<CraftCommand, WorldCommand> command;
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
