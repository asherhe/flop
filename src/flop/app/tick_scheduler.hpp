#pragma once

#include "flop/world/control_session.hpp"

namespace flop::app {

class TickScheduler {
public:
  static constexpr int SIMULATION_HZ = 60;
  static constexpr double REAL_TIME_STEP_SEC = world::NOMINAL_STEP_SEC;
  static constexpr int MAX_CATCHUP_STEPS = 8;

  [[nodiscard]] int due_steps(double real_dt);
  void clear_debt() noexcept { real_time_accumulator_sec_ = 0.0; }
  [[nodiscard]] double discarded_real_time_sec() const noexcept { return discarded_real_time_sec_; }

private:
  double real_time_accumulator_sec_{};
  double discarded_real_time_sec_{};
};

} // namespace flop::app
