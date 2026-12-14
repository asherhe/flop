#include "flop/app/game.hpp"

#include <algorithm>
#include <stdexcept>

#include "flop/app/warp_policy.hpp"

namespace flop::app {

GameUpdate Game::advance(
    double real_elapsed,
    SchedulerActions actions,
    std::span<const world::PilotSample> samples,
    std::optional<std::chrono::steady_clock::duration> accelerated_budget
) {
  auto &universe = *scene.universe;
  auto &controls = universe.controls();
  for (const auto &sample : samples)
    if (sample.craft != world::CraftId::invalid &&
        std::ranges::count(samples, sample.craft, &world::PilotSample::craft) > 1)
      throw std::invalid_argument("Two input sources assigned to the same craft");

  // A source can disappear without calling release(). Reconcile by craft before
  // the warp preview, even when this update won't run a physics tick.
  for (const auto id : piloted_craft_)
    if (std::ranges::find(samples, id, &world::PilotSample::craft) == samples.end())
      controls.release_steering(id);
  piloted_craft_.clear();
  for (const auto &sample : samples)
    if (sample.craft != world::CraftId::invalid) piloted_craft_.push_back(sample.craft);

  GameUpdate result;
  controls.advance_auto_steer(real_elapsed);
  result.schedule =
      schedule_scene_ticks(scene, scheduler, actions, real_elapsed, samples, &result.commands);
  maneuvers.update_plans(universe);
  maneuvers.update_maneuver_holds(universe);
  if (physics_blocked) return result;

  const auto batch = simulation_batch(result.schedule.warp);
  const auto start = std::chrono::steady_clock::now();
  for (int step = 0; step < result.schedule.fixed_step_count; ++step) {
    for (int tick = 0; tick < batch.tick_count; ++tick) {
      if (accelerated_budget && batch.tick_count > 1 && result.completed_ticks > 0 &&
          std::chrono::steady_clock::now() - start >= *accelerated_budget) {
        result.budget_limited = true;
        return result;
      }
      // only integrate when the first tick in this real-time step will run
      if (tick == 0 && !controls.pilot_locked())
        for (const auto &sample : samples)
          if (sample.craft != world::CraftId::invalid) controls.apply_pilot_sample(sample);
      const auto &stop = result.schedule.stop;
      const bool stopping = stop && universe.ut_sec() + batch.tick_sec >= stop->ut_sec;
      const double duration = stopping ? stop->ut_sec - universe.ut_sec() : batch.tick_sec;
      const auto burns = maneuvers.prepare_burns(universe);
      const auto outcome = universe.tick(duration);
      if (outcome.blocked) {
        physics_blocked = true;
        result.blocked = outcome.blocked;
        return result;
      }
      ++result.completed_ticks;
      maneuvers.record_burns(burns, universe, outcome);
      maneuvers.update_maneuver_holds(universe);
      if (stopping) {
        finish_warp_stop(scene, scheduler, result.schedule);
        return result;
      }
    }
  }
  return result;
}
} // namespace flop::app
