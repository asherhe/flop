#include "flop/app/game.hpp"

#include <algorithm>
#include <stdexcept>

#include "flop/app/warp_policy.hpp"

namespace flop::app {
namespace {

// Forward computed maneuver guidance through every session the app holds for a guided craft,
// attached or detached, so a detached guided burn keeps following the remaining vector.
void forward_guidance(
    world::Universe &universe,
    const ManeuverPlanner &maneuvers,
    std::span<const world::ControlSessionId> pilots
) {
  const auto guidance = maneuvers.maneuver_guidance(universe);
  if (guidance.empty()) return;
  for (const auto id : pilots) {
    auto *session = universe.control(id);
    if (!session) continue;
    for (const auto &entry : guidance)
      if (entry.craft == session->craft())
        session->submit(world::SetManeuverGuidance{entry.direction});
  }
}

} // namespace

GameUpdate Game::advance(
    double real_elapsed,
    SchedulerActions actions,
    std::span<const world::ControlSessionId> pilots,
    std::optional<std::chrono::steady_clock::duration> accelerated_budget
) {
  auto &universe = *scene.universe;
  auto &controls = universe.controls();

  // Build the warp preview from each attached session's latched held input.
  std::vector<PilotPreview> previews;
  for (const auto id : pilots) {
    const auto *session = universe.control(id);
    if (session && session->attached()) previews.push_back({session->craft(), session->held()});
  }

  GameUpdate result;
  result.schedule =
      schedule_scene_ticks(scene, scheduler, actions, real_elapsed, previews, &result.commands);
  maneuvers.update_plans(universe);
  forward_guidance(universe, maneuvers, pilots);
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
      // only apply held input when the first tick in this real-time step will run
      if (tick == 0 && !controls.pilot_locked())
        for (const auto id : pilots)
          (void)universe.apply_held_input(id);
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
      forward_guidance(universe, maneuvers, pilots);
      if (stopping) {
        finish_warp_stop(scene, scheduler, result.schedule);
        return result;
      }
    }
  }
  return result;
}
} // namespace flop::app
