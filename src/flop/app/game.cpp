#include "flop/app/game.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

namespace flop::app {
void Game::replace_scene(GameScene replacement) {
  scene = std::move(replacement);
  owned_controls_.clear();
}

void Game::own_control(world::ControlSessionId id) {
  if (scene.universe->control(id) &&
      std::ranges::find(owned_controls_, id, &OwnedControl::id) == owned_controls_.end())
    owned_controls_.push_back({id});
}

void Game::forward_guidance() {
  auto &universe = *scene.universe;
  std::erase_if(owned_controls_, [&](const auto &control) {
    return !universe.control(control.id);
  });
  const auto guidance = maneuvers.maneuver_guidance(universe);
  for (auto &control : owned_controls_) {
    auto *session = universe.control(control.id);
    const auto entry = std::ranges::find(guidance, session->craft(), &ManeuverGuidance::craft);
    if (entry != guidance.end()) {
      session->submit(world::SetManeuverGuidance{entry->direction});
      control.guiding = true;
    } else if (control.guiding) {
      session->submit(world::EndManeuverGuidance{});
      control.guiding = false;
    }
  }
}

GameUpdate Game::advance(
    double real_elapsed,
    bool toggle_pause,
    std::optional<std::chrono::steady_clock::duration> accelerated_budget
) {
  auto &universe = *scene.universe;
  GameUpdate result;
  if (toggle_pause) {
    paused = !paused;
    scheduler.clear_debt();
  }
  maneuvers.update_plans(universe);
  if (paused || physics_blocked) return result;

  result.due_steps = scheduler.due_steps(real_elapsed);
  result.discarded_real_time_sec = scheduler.discarded_real_time_sec();
  const auto start = std::chrono::steady_clock::now();

  const auto collect = [&](world::StepResult &step) {
    const bool stopped = std::ranges::any_of(step.facts, [](const auto &fact) {
      if (const auto *warning = std::get_if<world::CollisionWarning>(&fact))
        return warning->enforced;
      const auto *stop = std::get_if<world::PhysicsStop>(&fact);
      return stop && stop->enforced;
    });
    result.commands.insert(
        result.commands.end(),
        std::make_move_iterator(step.commands.begin()),
        std::make_move_iterator(step.commands.end())
    );
    result.facts.insert(
        result.facts.end(),
        std::make_move_iterator(step.facts.begin()),
        std::make_move_iterator(step.facts.end())
    );
    if (step.blocked) {
      physics_blocked = true;
      result.blocked = std::move(step.blocked);
    }
    if (stopped || physics_blocked) scheduler.clear_debt();
    return stopped || physics_blocked;
  };

  if (result.due_steps == 0) {
    forward_guidance();
    auto step = universe.step(world::StepRequest::service);
    (void)collect(step);
    return result;
  }
  const double first_ut = universe.ut_sec();
  for (int i = 0; i < result.due_steps; ++i) {
    if (i > 0 && accelerated_budget && universe.warp().warp > 1 &&
        std::chrono::steady_clock::now() - start >= *accelerated_budget) {
      result.budget_limited = true;
      break;
    }
    forward_guidance();
    const auto burns = maneuvers.prepare_burns(universe);
    auto step = universe.step();
    if (step.advanced) {
      ++result.completed_steps;
      maneuvers.record_burns(burns, universe, step.blocked.has_value());
    }
    if (collect(step)) break;
  }
  result.simulated_sec = universe.ut_sec() - first_ut;
  return result;
}
} // namespace flop::app
