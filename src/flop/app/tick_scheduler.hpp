#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "flop/world/craft_id.hpp"

namespace flop::app {

// input actions for TickScheduler
struct SchedulerActions {
  // toggle pause state in this frame?
  bool toggle_pause{false};
  // advance exactly one fixed step while paused
  std::uint8_t single_steps{0};
  // requested changes in the warp ladder
  std::int8_t warp_steps{0};
  // return to 1x warp
  bool warp_cancel{false};
};

enum class WarpStopReason { collision_warning, physics_required, incomplete_forecast };

struct WarpStop {
  world::CraftId neighbor;
  double ut_sec;
  WarpStopReason reason;
  std::optional<double> entry_ut_sec{};
};

// requests to tick scheduler after handling frame inputs
struct TickSchedule {
  int fixed_step_count{0};
  // warp selected when this frame was scheduled
  double warp{1.0};
  bool paused{false};
  // a requested warp increase reached a limit
  bool warp_limited{};
  std::optional<world::CraftId> limiting_craft{};
  std::optional<WarpStop> stop{};
  // real time seconds dropped this frame because the catch-up cap was hit. reported
  // for telemetry
  double discarded_real_time_sec{0.0};
};

// directs the flow of simulation time
class TickScheduler {
public:
  // real seconds per fixed step, without warp
  static constexpr int SIMULATION_HZ = 60;
  static constexpr double REAL_TIME_STEP_SEC = 1.0 / SIMULATION_HZ;
  // most fixed steps run in one frame. excess time debt is dropped in case of extreme lag spikes
  static constexpr int MAX_CATCHUP_STEPS = 8;

  TickScheduler() = default;

  // the warp factors, lowest first. index 0 is 1x
  [[nodiscard]] static std::span<const double> warp_ladder() noexcept;

  // advance one frame. real_dt is the elapsed time since the last advance() call.
  // max_warp caps increases. the current selection only drops on user input
  TickSchedule advance(double real_dt, SchedulerActions actions, double max_warp);

  // wall-clock pacing for callers that resolve pause and warp at the simulation boundary.
  [[nodiscard]] int due_steps(double real_dt);
  void clear_debt() noexcept { real_time_accumulator_sec_ = 0.0; }
  [[nodiscard]] double discarded_real_time_sec() const noexcept { return discarded_real_time_sec_; }

  [[nodiscard]] double requested_warp(SchedulerActions actions) const noexcept;

  // end an accelerated interval without consuming more real time
  void cancel_warp() noexcept { warp_index_ = 0; }

  [[nodiscard]] bool paused() const noexcept { return paused_; }
  [[nodiscard]] double warp() const noexcept;
  [[nodiscard]] std::size_t warp_index() const noexcept { return warp_index_; }

private:
  [[nodiscard]] std::size_t requested_warp_index(SchedulerActions actions) const noexcept;
  bool paused_{false};
  std::size_t warp_index_{0};
  // real time seconds not yet consumed by a fixed step
  double real_time_accumulator_sec_{0.0};
  double discarded_real_time_sec_{};
};

} // namespace flop::app
