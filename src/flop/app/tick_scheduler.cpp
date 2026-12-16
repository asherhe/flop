#include "flop/app/tick_scheduler.hpp"

#include <algorithm>
#include <array>

namespace flop::app {
namespace {

// clang-format off

// time warp factor ladder
constexpr std::array<double, 19> WARP_LADDER{
    1,   2,   5,   10,  20,  50,  100, 300,
    1e3, 3e3, 1e4, 3e4, 1e5, 3e5, 1e6, 3e6,
    1e7, 3e7, 1e8,
};

// clang-format on

} // namespace

std::span<const double> TickScheduler::warp_ladder() noexcept {
  return WARP_LADDER;
}

double TickScheduler::warp() const noexcept {
  return WARP_LADDER.at(warp_index_);
}

std::size_t TickScheduler::requested_warp_index(SchedulerActions actions) const noexcept {
  const int starting_index = actions.warp_cancel ? 0 : static_cast<int>(warp_index_);
  return static_cast<std::size_t>(
      std::clamp(starting_index + actions.warp_steps, 0, static_cast<int>(WARP_LADDER.size()) - 1)
  );
}

double TickScheduler::requested_warp(SchedulerActions actions) const noexcept {
  return WARP_LADDER[requested_warp_index(actions)];
}

TickSchedule TickScheduler::advance(double real_dt, SchedulerActions actions, double max_warp) {
  // apply one-off actions first
  if (actions.toggle_pause) {
    paused_ = !paused_;
  }
  if (actions.warp_cancel) {
    warp_index_ = 0;
  }
  const auto requested = requested_warp_index(actions);
  auto allowed = requested;
  while (allowed > warp_index_ && WARP_LADDER[allowed] > max_warp)
    --allowed;
  warp_index_ = allowed;

  TickSchedule schedule;
  schedule.warp_limited = allowed != requested;
  schedule.warp = warp();
  schedule.paused = paused_;

  if (paused_) {
    // the accumulator does not run while paused
    real_time_accumulator_sec_ = 0.0;
    schedule.fixed_step_count = actions.single_steps;
    return schedule;
  }

  // accumulate elapsed real time
  if (real_dt > 0.0) {
    real_time_accumulator_sec_ += real_dt;
  }
  // schedule steps until accumulated time debt is resolved
  // step count is capped to prevent gigalag from evil unexpected frame delays
  const double steps_due = real_time_accumulator_sec_ / REAL_TIME_STEP_SEC;
  if (steps_due >= MAX_CATCHUP_STEPS + 1.0) {
    // drop extra time to avoid accumulating massive time debt
    const double capped_consumption = MAX_CATCHUP_STEPS * REAL_TIME_STEP_SEC;
    const double excess = real_time_accumulator_sec_ - capped_consumption;
    real_time_accumulator_sec_ = 0.0;
    schedule.discarded_real_time_sec = excess;
    schedule.fixed_step_count = MAX_CATCHUP_STEPS;
  } else {
    schedule.fixed_step_count = static_cast<int>(steps_due);
    real_time_accumulator_sec_ -= schedule.fixed_step_count * REAL_TIME_STEP_SEC;
  }
  return schedule;
}

} // namespace flop::app
