#pragma once

// runtime behavior object for one installed part plugin. each installed plugin
// becomes one polymorphic PartPlugin owned by its part; the craft ticks the
// enabled ones each simulation step. there is a single per-step cadence: tick.
// a render/per-frame cadence is not modeled here and would be introduced with
// the presentation layer when it exists.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

#include "flop/craft/craft_context.hpp"
#include "flop/craft/ids.hpp"
#include "flop/orbit/state.hpp"

namespace flop::craft {
class Part;

// Control channels available from a plugin or from the craft as a whole.
struct ActuationCapability {
  bool can_actuate_throttle{};
  bool can_actuate_steering{};
};
} // namespace flop::craft

namespace flop::craft::plugin {

// when during a step a plugin ticks. control plugins produce the shared control
// state (throttle/steering); actuation plugins consume it to apply forces and
// torques. the craft runs all control-phase plugins before any actuation-phase
// plugin so a reader never observes stale control within a step.
enum class TickPhase : std::uint8_t { control, actuation };

// Orbital state for steering at the motion solver's actuation time.
struct StepState {
  double ut_sec;
  double dt_sec;
  orbit::OriginId origin_id{};
  orbit::StateVectors state{};
  bool pilot_locked{};
  // Sign of angular momentum in the supplied orbital frame.
  int orbital_orientation{};
  // Derived by the world for this craft and tick; does not alter stored settings.
  bool autosteer_actuation_permitted{true};
  // optional velocity reference for hold modes; the motion state remains unchanged
  std::optional<orbit::StateVectors> steering_reference{};
};

class PartPlugin {
public:
  PartPlugin(const PartPlugin &) = delete;
  PartPlugin(PartPlugin &&) = delete;
  PartPlugin &operator=(const PartPlugin &) = delete;
  PartPlugin &operator=(PartPlugin &&) = delete;
  virtual ~PartPlugin() = default;

  // advance this plugin by one simulation step. only called for enabled
  // plugins. the plugin reads and mutates craft state through the context.
  virtual void tick(CraftContext &ctx, const StepState &step) = 0;

  [[nodiscard]] virtual ActuationCapability available_actuation(const CraftContext &) const {
    return {};
  }

  // steering torque and thrust this plugin can deliver at the present moment,
  // at current throttle and aerodynamic state. plugins without actuation
  // authority report zero
  [[nodiscard]] virtual ActuationCapacity actuation_capacity(const CraftContext &) const {
    return {};
  }

  // prospective full-throttle burn performance for maneuver estimation,
  // independent of current throttle. plugins that do not burn report zero
  [[nodiscard]] virtual BurnEstimate burn_estimate(const CraftContext &) const { return {}; }

  // clear per-step outputs even when this plugin is disabled
  virtual void reset_step() {}

  // mass this plugin contributes to its part, and its current rate of change
  // under prepared actuation. storage plugins override both; a plugin that
  // only declares demand (an engine) contributes neither.
  [[nodiscard]] virtual double mass_kg() const noexcept { return 0.0; }
  [[nodiscard]] virtual double mass_rate_kg_per_s() const noexcept { return 0.0; }

  // settle prepared consumption for a committed duration. evaluation records
  // a rate without draining; settlement drains rate * committed duration
  // exactly once, so a blocked or checkpointed interval never charges for
  // time that did not advance and a retry never charges twice.
  virtual void settle_prepared(CraftContext & /*ctx*/, double /*committed_dt_sec*/) {}

  // the phase in which this plugin ticks. actuation by default; a plugin that
  // writes control state overrides this to run in the control phase.
  [[nodiscard]] virtual TickPhase tick_phase() const noexcept { return TickPhase::actuation; }

  // index of the part that owns this plugin within its craft's part list, set
  // when the owning part installs its plugins. a plugin uses it to address its
  // own part for resource draws and force application.
  [[nodiscard]] std::size_t part_index() const noexcept { return part_index_; }
  void set_part_index(std::size_t part_index) noexcept { part_index_ = part_index; }

  // numeric runtime handle translated from the plugin's persistent ID when the
  // part installs its plugins. callers address it without retaining a pointer.
  [[nodiscard]] const PluginId &id() const noexcept { return id_; }
  void set_id(PluginId id) noexcept { id_ = std::move(id); }

  [[nodiscard]] bool enabled() const noexcept { return enabled_; }
  void set_enabled(bool enabled) noexcept {
    if (enabled_ == enabled) return;
    enabled_ = enabled;
    if (enabled_) on_enabled();
    else on_disabled();
  }

  // assigned by the owning part on installation and after a part move
  [[nodiscard]] Part &part() const noexcept { return *part_; }

protected:
  explicit PartPlugin(bool enabled) noexcept : enabled_(enabled) {}
  [[nodiscard]] bool has_part() const noexcept { return part_ != nullptr; }
  virtual void on_enabled() noexcept {}
  virtual void on_disabled() noexcept {}

private:
  friend class ::flop::craft::Part;
  void bind_part(Part &part) noexcept { part_ = &part; }
  bool enabled_;
  Part *part_{};
  std::size_t part_index_{};
  PluginId id_;
};

} // namespace flop::craft::plugin
