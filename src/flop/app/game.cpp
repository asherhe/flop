#include "flop/app/game.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>
#include <set>
#include <utility>

#include "flop/physics/contact_settings.hpp"
#include "flop/view/view_state.hpp"

namespace flop::app {
std::vector<std::string> GameUpdate::collision_announcements(
    const world::Universe &universe,
    view::ViewMode mode,
    const view::camera::State &camera,
    view::Viewport viewport
) const {
  std::set<world::CollisionEpisodeId> episodes;
  std::vector<std::string> announcements;
  for (const auto &fact : facts) {
    if (const auto *ground = std::get_if<world::TerrainContact>(&fact)) {
      const bool crash = ground->first_impact &&
                         ground->incoming_m_per_s.length() >= physics::CRASH_SPEED_METERS_PER_SEC;
      if (!crash && !ground->sustained_support) continue;
      const auto *craft = universe.find_craft(ground->part.craft);
      const auto bodies = universe.bodies();
      const auto body = std::ranges::find(bodies, ground->terrain.body, &world::CelestialBody::id);
      if (!craft || body == bodies.end()) continue;
      const double radius_meters = body->config().radius_meters;
      const double gravity_m_per_s2 =
          body->gravitational_parameter() / radius_meters / radius_meters;
      const double airtime_gate_sec =
          std::sqrt(2 * physics::TOUCHDOWN_REFERENCE_HEIGHT_METERS / gravity_m_per_s2);
      const std::array involved{ground->part.craft};
      if (ground->controlled_at_impact && ground->airborne_sec <= airtime_gate_sec &&
          mode == view::ViewMode::flight &&
          view::collision_visible(universe, camera, viewport, involved))
        continue;
      announcements.push_back(std::format(
          "{} {} {}", craft->name(), crash ? "crashed into" : "touched down on", body->name()
      ));
      continue;
    }
    const auto *collision = std::get_if<world::PartCollision>(&fact);
    if (!collision || collision->contact_phase != world::ContactPhase::first_impact) continue;
    if (!episodes.insert(collision->episode).second) continue;
    const auto *first = universe.find_craft(collision->first.craft);
    const auto *second = universe.find_craft(collision->second.craft);
    if (!first || !second) continue;
    const std::array involved{collision->first.craft, collision->second.craft};
    if (mode == view::ViewMode::flight &&
        view::collision_visible(universe, camera, viewport, involved))
      continue;
    announcements.push_back(std::format("{} collision with {}", first->name(), second->name()));
  }
  return announcements;
}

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
  const auto guidance = maneuvers.maneuver_guidance(universe);
  for (auto &control : owned_controls_) {
    auto *session = universe.control(control.id);
    if (!session) continue;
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

  if (!paused) {
    result.due_steps = scheduler.due_steps(real_elapsed);
    result.discarded_real_time_sec = scheduler.discarded_real_time_sec();
  }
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
    std::erase_if(owned_controls_, [&](const auto &control) {
      return !universe.control(control.id);
    });
    if (step.blocked) result.blocked = std::move(step.blocked);
    if (stopped || result.blocked) scheduler.clear_debt();
    return stopped || result.blocked;
  };

  if (result.due_steps == 0) {
    if (!paused) forward_guidance();
    auto step = universe.step(paused ? world::StepRequest::paused : world::StepRequest::service);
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
      maneuvers.record_burns(burns, universe, false);
    }
    if (collect(step)) break;
  }
  result.simulated_sec = universe.ut_sec() - first_ut;
  return result;
}
} // namespace flop::app
