#include "flop/app/tick_scheduler.hpp"

namespace flop::app {

int TickScheduler::due_steps(double real_dt) {
  discarded_real_time_sec_ = 0.0;
  if (real_dt > 0.0) {
    real_time_accumulator_sec_ += real_dt;
  }
  const double steps_due = real_time_accumulator_sec_ / REAL_TIME_STEP_SEC;
  if (steps_due >= MAX_CATCHUP_STEPS + 1.0) {
    const double capped_consumption = MAX_CATCHUP_STEPS * REAL_TIME_STEP_SEC;
    discarded_real_time_sec_ = real_time_accumulator_sec_ - capped_consumption;
    clear_debt();
    return MAX_CATCHUP_STEPS;
  }
  const int steps = static_cast<int>(steps_due);
  real_time_accumulator_sec_ -= steps * REAL_TIME_STEP_SEC;
  return steps;
}

} // namespace flop::app
