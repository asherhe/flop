// wall-clock pacing at the nominal simulation rate

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/tick_scheduler.hpp"

namespace {
using Catch::Approx;
using flop::app::TickScheduler;
constexpr double STEP = TickScheduler::REAL_TIME_STEP_SEC;
} // namespace

TEST_CASE("Leftover real time carries into the next frame") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(3 * STEP) == 3);
  CHECK(scheduler.discarded_real_time_sec() == 0);
  CHECK(scheduler.due_steps(2.5 * STEP) == 2);
  CHECK(scheduler.due_steps(0.6 * STEP) == 1);
  CHECK(scheduler.due_steps(0.9 * STEP) == 1);
  CHECK(scheduler.discarded_real_time_sec() == 0);
}

TEST_CASE("The catch-up cap bounds steps and reports discarded real time") {
  constexpr int cap = TickScheduler::MAX_CATCHUP_STEPS;
  SECTION("Fractional debt immediately below the threshold carries forward") {
    TickScheduler scheduler;
    constexpr double fraction = 1e-6;
    CHECK(scheduler.due_steps((cap + 1.0 - fraction) * STEP) == cap);
    CHECK(scheduler.discarded_real_time_sec() == 0);
    CHECK(scheduler.due_steps(2 * fraction * STEP) == 1);
  }
  SECTION("The threshold discards accumulated debt") {
    TickScheduler scheduler;
    CHECK(scheduler.due_steps((cap + 1.0) * STEP) == cap);
    CHECK(scheduler.discarded_real_time_sec() == Approx(STEP));
    CHECK(scheduler.due_steps(0.5 * STEP) == 0);
    CHECK(scheduler.due_steps(0.5 * STEP) == 1);
  }
  SECTION("A huge delay discards debt without carrying it forward") {
    TickScheduler scheduler;
    constexpr double delay = 1e100;
    CHECK(scheduler.due_steps(delay) == cap);
    CHECK(scheduler.discarded_real_time_sec() == Approx(delay));
    CHECK(scheduler.due_steps(0.5 * STEP) == 0);
    CHECK(scheduler.due_steps(0.5 * STEP) == 1);
  }
}
