// wall-clock pacing at the nominal simulation rate

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/tick_scheduler.hpp"

namespace {
using Catch::Approx;
using flop::app::TickScheduler;
constexpr double STEP = TickScheduler::REAL_TIME_STEP_SEC;
} // namespace

TEST_CASE("A frame emits one fixed step per sixtieth of a second of real time") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(3.0 / 60) == 3);
  CHECK(scheduler.discarded_real_time_sec() == 0);
}

TEST_CASE("Leftover real time carries into the next frame") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(2.5 * STEP) == 2);
  CHECK(scheduler.due_steps(0.6 * STEP) == 1);
}

TEST_CASE("The catch-up cap bounds steps and reports discarded real time") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(12 * STEP) == TickScheduler::MAX_CATCHUP_STEPS);
  CHECK(scheduler.discarded_real_time_sec() == Approx(4 * STEP));
  CHECK(scheduler.due_steps(STEP) == 1);
}

TEST_CASE("The catch-up cap preserves fractional debt below the discard threshold") {
  TickScheduler scheduler;
  constexpr int cap = TickScheduler::MAX_CATCHUP_STEPS;
  CHECK(scheduler.due_steps((cap + 0.75) * STEP) == cap);
  CHECK(scheduler.discarded_real_time_sec() == 0.0);
  CHECK(scheduler.due_steps(0.5 * STEP) == 1);
}

TEST_CASE("The catch-up cap discards debt at the threshold and for huge frame delays") {
  TickScheduler scheduler;
  constexpr int cap = TickScheduler::MAX_CATCHUP_STEPS;
  CHECK(scheduler.due_steps((cap + 1) * STEP) == cap);
  CHECK(scheduler.discarded_real_time_sec() == Approx(STEP));
  constexpr double huge_delay = 1e100;
  CHECK(scheduler.due_steps(huge_delay) == cap);
  CHECK(scheduler.discarded_real_time_sec() == Approx(huge_delay));
  CHECK(scheduler.due_steps(0.5 * STEP) == 0);
}

TEST_CASE("Wall-clock pacing can clear partial debt before counting a resume frame") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(0.5 * STEP) == 0);
  scheduler.clear_debt();
  CHECK(scheduler.due_steps(0.5 * STEP) == 0);
  CHECK(scheduler.due_steps(0.5 * STEP) == 1);
  CHECK(scheduler.discarded_real_time_sec() == 0);
}
