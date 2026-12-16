// TickScheduler: pause, single-step, the warp ladder and ceiling, the 60 Hz
// fixed-step accumulator, and the eight-step catch-up cap. The scheduler has no
// SDL or Universe dependency; these drive it with plain real time, actions, and
// a warp ceiling.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/tick_scheduler.hpp"

namespace {

using Catch::Approx;
using flop::app::SchedulerActions;
using flop::app::TickScheduler;

constexpr double STEP = TickScheduler::REAL_TIME_STEP_SEC;
constexpr double NO_CEILING = 1e18;

} // namespace

TEST_CASE("A frame emits one fixed step per sixtieth of a second of real time") {
  TickScheduler scheduler;
  // exactly three steps' worth of real time
  const auto schedule = scheduler.advance(3.0 / 60, {}, NO_CEILING);
  CHECK(schedule.fixed_step_count == 3);
  CHECK(schedule.warp == 1.0);
  CHECK_FALSE(schedule.paused);
  CHECK(schedule.discarded_real_time_sec == 0.0);
}

TEST_CASE("Leftover real time carries into the next frame") {
  TickScheduler scheduler;
  // 2.5 steps: two now, half a step retained
  CHECK(scheduler.advance(2.5 * STEP, {}, NO_CEILING).fixed_step_count == 2);
  // another 0.6 steps brings the remainder to 1.1 steps: one more now
  CHECK(scheduler.advance(0.6 * STEP, {}, NO_CEILING).fixed_step_count == 1);
}

TEST_CASE("Pause halts stepping and clears the accumulator") {
  TickScheduler scheduler;
  SchedulerActions pause;
  pause.toggle_pause = true;
  auto schedule = scheduler.advance(5 * STEP, pause, NO_CEILING);
  CHECK(schedule.paused);
  CHECK(schedule.fixed_step_count == 0);

  // while paused, real time does not accumulate into later steps
  CHECK(scheduler.advance(10 * STEP, {}, NO_CEILING).fixed_step_count == 0);

  SchedulerActions unpause;
  unpause.toggle_pause = true;
  // resuming does not replay the real time spent paused
  CHECK(scheduler.advance(0.0, unpause, NO_CEILING).fixed_step_count == 0);
}

TEST_CASE("Single-step runs exactly one step while paused") {
  TickScheduler scheduler;
  SchedulerActions pause;
  pause.toggle_pause = true;
  (void)scheduler.advance(0.0, pause, NO_CEILING);

  SchedulerActions step;
  step.single_steps = 1;
  const auto schedule = scheduler.advance(0.0, step, NO_CEILING);
  CHECK(schedule.paused);
  CHECK(schedule.fixed_step_count == 1);

  // single-step does not consume or depend on real time
  CHECK(scheduler.advance(0.0, {}, NO_CEILING).fixed_step_count == 0);
}

TEST_CASE("The catch-up cap bounds steps and reports discarded real time") {
  TickScheduler scheduler;
  // twelve steps' worth of real time, capped at eight
  const auto schedule = scheduler.advance(12 * STEP, {}, NO_CEILING);
  CHECK(schedule.fixed_step_count == TickScheduler::MAX_CATCHUP_STEPS);
  CHECK(schedule.discarded_real_time_sec == Approx(4 * STEP));
  // the accumulator was cleared, so the next frame starts fresh
  CHECK(scheduler.advance(STEP, {}, NO_CEILING).fixed_step_count == 1);
}

TEST_CASE("The catch-up cap preserves fractional debt below the discard threshold") {
  TickScheduler scheduler;
  constexpr int cap = TickScheduler::MAX_CATCHUP_STEPS;
  const auto schedule = scheduler.advance((cap + 0.75) * STEP, {}, NO_CEILING);
  CHECK(schedule.fixed_step_count == cap);
  CHECK(schedule.discarded_real_time_sec == 0.0);
  CHECK(scheduler.advance(0.5 * STEP, {}, NO_CEILING).fixed_step_count == 1);
}

TEST_CASE("The catch-up cap discards debt at the threshold and for huge frame delays") {
  TickScheduler scheduler;
  constexpr int cap = TickScheduler::MAX_CATCHUP_STEPS;
  const auto threshold = scheduler.advance((cap + 1) * STEP, {}, NO_CEILING);
  CHECK(threshold.fixed_step_count == cap);
  CHECK(threshold.discarded_real_time_sec == Approx(STEP));

  constexpr double huge_delay = 1e100;
  const auto huge = scheduler.advance(huge_delay, {}, NO_CEILING);
  CHECK(huge.fixed_step_count == cap);
  CHECK(huge.discarded_real_time_sec == Approx(huge_delay));
  CHECK(scheduler.advance(0.5 * STEP, {}, NO_CEILING).fixed_step_count == 0);
}

TEST_CASE("Warp climbs and descends the ladder and cancels to 1x") {
  TickScheduler scheduler;
  SchedulerActions up;
  up.warp_steps = 1;
  CHECK(scheduler.advance(0.0, up, NO_CEILING).warp == 2.0);
  CHECK(scheduler.advance(0.0, up, NO_CEILING).warp == 5.0);
  CHECK(scheduler.advance(0.0, up, NO_CEILING).warp == 10.0);

  SchedulerActions down;
  down.warp_steps = -1;
  CHECK(scheduler.advance(0.0, down, NO_CEILING).warp == 5.0);

  SchedulerActions cancel;
  cancel.warp_cancel = true;
  CHECK(scheduler.advance(0.0, cancel, NO_CEILING).warp == 1.0);
}

TEST_CASE("Each fixed step advances simulation by the 60 Hz tick times the warp factor") {
  TickScheduler scheduler;
  SchedulerActions up;
  up.warp_steps = 1;
  for (int i = 0; i < 4; ++i) {
    (void)scheduler.advance(0.0, up, NO_CEILING); // climb to 20x.
  }
  REQUIRE(scheduler.warp() == 20.0);
  const auto schedule = scheduler.advance(STEP, {}, NO_CEILING);
  REQUIRE(schedule.fixed_step_count == 1);
  CHECK(schedule.warp * STEP == Approx(20.0 / 60));
}

TEST_CASE("Warp increases stop at the powered ceiling") {
  TickScheduler scheduler;
  SchedulerActions multiple_up;
  multiple_up.warp_steps = 6;
  const auto schedule = scheduler.advance(0.0, multiple_up, 20.0);
  CHECK(schedule.warp == 20.0);
  CHECK(schedule.warp_limited);

  SchedulerActions up;
  up.warp_steps = 1;

  // Report a rejected increase even when the effective warp doesn't change.
  const auto rejected = scheduler.advance(0.0, up, 20.0);
  CHECK(rejected.warp == 20.0);
  CHECK(rejected.warp_limited);
  CHECK_FALSE(scheduler.advance(0.0, {}, 20.0).warp_limited);

  // once the ceiling lifts, warp can climb again
  CHECK(scheduler.advance(0.0, up, NO_CEILING).warp == 50.0);
}

TEST_CASE("A powered ceiling does not lower an existing warp selection") {
  TickScheduler scheduler;
  SchedulerActions up;
  up.warp_steps = 5;
  const auto schedule = scheduler.advance(2 * STEP, up, NO_CEILING);
  REQUIRE(schedule.fixed_step_count == 2);
  REQUIRE(schedule.warp == 50.0);

  const auto unchanged = scheduler.advance(0.0, {}, 20.0);
  CHECK(unchanged.warp == 50.0);
  CHECK_FALSE(unchanged.warp_limited);
}

TEST_CASE("Wall-clock pacing can clear partial debt before counting a resume frame") {
  TickScheduler scheduler;
  CHECK(scheduler.due_steps(0.5 * STEP) == 0);
  scheduler.clear_debt();
  CHECK(scheduler.due_steps(0.5 * STEP) == 0);
  CHECK(scheduler.due_steps(0.5 * STEP) == 1);
  CHECK(scheduler.discarded_real_time_sec() == 0);
}
