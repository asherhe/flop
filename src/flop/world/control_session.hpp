#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <variant>

#include "flop/craft/autosteer.hpp"
#include "flop/craft/ids.hpp"
#include "flop/math/vec2.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {

class Universe;

// The nominal step is the 1/60 s real-time step controllers sample and the scheduler paces.
inline constexpr double NOMINAL_STEP_SEC = 1.0 / 60.0;

// Lifetime handle for controlling one craft. Assigned in increasing order and never
// reused, like CraftId. Zero is invalid.
enum class ControlSessionId : std::uint64_t { invalid = 0 };

// A plugin instance within the session's craft. The craft is supplied by the session,
// so a craft command never carries one and cannot follow a controller to another craft.
struct PluginRef {
  craft::PartId part;
  craft::PluginId plugin;

  friend bool operator==(const PluginRef &, const PluginRef &) = default;
};

// A craft command: today's command alternatives without the craft field. Reachable only
// through a ControlSession, so a craft without a session cannot change its controls.
struct SetThrottle {
  double throttle;
};
struct SetPluginEnabled {
  PluginRef target;
  bool enabled;
};
struct ActivateStage {};
struct ToggleAutoSteer {};
struct ToggleVelocityReference {};
struct ToggleAltitudeReference {};
struct BeginAutoSteerAim {
  double angle_rad;
};
struct CancelAutoSteerAim {};
struct CommitAutoSteerAim {
  double angle_rad;
};
struct AimAutoSteer {
  double angle_rad;
};
struct SelectAutoSteerHold {
  craft::AutoSteerMode mode;
  double angle_rad;
};
// Maneuver guidance supplied by the planner. The direction aims autosteer in maneuver mode;
// an absent direction holds the current target. Guidance never changes throttle, autosteer
// enablement or autosteer mode.
struct SetManeuverGuidance {
  std::optional<Vec2d> direction;
};
// Clears maneuver guidance only. Autosteer in maneuver mode holds its current target until
// the session changes mode.
struct EndManeuverGuidance {};

using CraftCommand = std::variant<
    SetThrottle,
    SetPluginEnabled,
    ActivateStage,
    ToggleAutoSteer,
    ToggleVelocityReference,
    ToggleAltitudeReference,
    BeginAutoSteerAim,
    CancelAutoSteerAim,
    CommitAutoSteerAim,
    AimAutoSteer,
    SelectAutoSteerHold,
    SetManeuverGuidance,
    EndManeuverGuidance>;

// The held piloting axes for one universe step, latched by the session and applied once per
// advancing step. These are not authoritative: CraftControl holds the craft's actual throttle
// and steering, and the UI reads those. The struct is intentionally asymmetric because throttle
// is persistent and steering is per-step: throttle_set is an absolute target (full/cut), applied
// with precedence for one step; throttle_delta is a per-step increment to the persistent throttle;
// steering is a per-step manual level the command pod may override.
struct HeldInput {
  std::optional<double> throttle_set;
  double throttle_delta{};
  double steering{};
};

// The only path for craft commands and held input. A session wraps the universe's single ordered
// command queue and adds lifecycle tracking. The universe owns session lifetimes and outlives
// every other system. A borrowed pointer is valid until the session closes or expires.
class ControlSession {
public:
  ControlSession(const ControlSession &) = delete;
  ControlSession &operator=(const ControlSession &) = delete;
  ControlSession(ControlSession &&) = delete;
  ControlSession &operator=(ControlSession &&) = delete;

  [[nodiscard]] ControlSessionId id() const noexcept { return id_; }
  [[nodiscard]] CraftId craft() const noexcept { return craft_; }
  [[nodiscard]] bool attached() const noexcept { return attached_; }
  [[nodiscard]] std::uint64_t attachment_revision() const noexcept { return attachment_revision_; }
  // the latched held input awaiting the next advancing step (read-only; the session owns it)
  [[nodiscard]] const HeldInput &held() const noexcept { return held_; }

  void set_attached(bool attached) noexcept;
  // Discard pending pilot input and neutralize manual steering.
  void clear_held_input() noexcept;
  // Queue a command on the universe's command router, tagged with this session.
  void submit(CraftCommand command);
  // Latch the held axes applied on the next advancing step. Overwrites throttle_delta and
  // steering; latches throttle_set when present.
  void hold(HeldInput input) noexcept;

private:
  friend class Universe;
  ControlSession(ControlSessionId id, CraftId craft, Universe &universe) :
      id_(id), craft_(craft), universe_(&universe) {}

  ControlSessionId id_;
  CraftId craft_;
  Universe *universe_;
  bool attached_{true};
  std::uint64_t attachment_revision_{};
  HeldInput held_{};
};

} // namespace flop::world

template <> struct std::hash<flop::world::ControlSessionId> {
  [[nodiscard]] std::size_t operator()(flop::world::ControlSessionId id) const noexcept {
    return std::hash<std::uint64_t>{}(static_cast<std::uint64_t>(id));
  }
};
