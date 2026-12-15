#include "flop/app/game_scene.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

#include "flop/app/orbital_test_physics.hpp"
#include "flop/app/warp_policy.hpp"
#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/config/load.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/world/body_config.hpp"
#include "flop/world/comoving_frame.hpp"

namespace flop::app {
namespace {
constexpr double WARNING_LEAD_SEC = 60.0;

// The first qualifying minimum (or an overlapping endpoint) brackets entry.
// Shorter queries reuse the pair's existing coverage, including across SOI changes.
std::optional<double> first_entry(
    world::Universe &universe,
    world::CraftId anchor,
    world::CraftId neighbor,
    double radius,
    const world::CraftInteraction &pair
) {
  if (pair.distance_meters <= radius) return universe.ut_sec();
  if (!pair.encounter) return {};
  double outside = universe.ut_sec();
  double inside = pair.encounter->ut_sec;
  for (;;) {
    const double mid = std::midpoint(outside, inside);
    if (mid == outside || mid == inside) return inside;
    if (universe.predict_craft_interaction(anchor, neighbor, radius, mid, 0).encounter)
      inside = mid;
    else outside = mid;
  }
}

std::optional<WarpStop> next_warp_stop(GameScene &scene, double end_ut_sec) {
  auto &universe = *scene.universe;
  if (!scene.physics_preview_craft || universe.craft_count() < 2) return {};
  const auto anchor = *scene.physics_preview_craft;
  const double now = universe.ut_sec();
  const auto radius_of = [&](world::CraftId id) {
    if (const auto radius = universe.craft_interaction_radius_meters(id)) return *radius;
    const auto &craft = universe.craft(id);
    return world::interaction_radius_meters(craft, craft.part_colliders());
  };
  const double anchor_radius = radius_of(anchor);
  std::optional<WarpStop> earliest;
  const auto consider = [&](WarpStop stop) {
    stop.ut_sec = std::max(stop.ut_sec, now);
    if (stop.ut_sec <= end_ut_sec && (!earliest || stop.ut_sec < earliest->ut_sec)) earliest = stop;
  };
  for (const auto id : universe.craft_ids()) {
    if (id == anchor) continue;
    const auto *local = universe.local_physics_world();
    if (local && local->contains(id) && !universe.can_return_to_rails(id)) {
      return WarpStop{id, now, WarpStopReason::physics_required};
    }
    const double radius = anchor_radius + radius_of(id);
    const double horizon = end_ut_sec + WARNING_LEAD_SEC;
    const auto pair = universe.predict_craft_interaction(anchor, id, radius, horizon);
    if (pair.within_baseline ||
        (pair.time_to_impact_sec && *pair.time_to_impact_sec <= world::ADMISSION_LEAD_SEC))
      return WarpStop{id, now, WarpStopReason::physics_required};
    if (!pair.complete) return WarpStop{id, now, WarpStopReason::incomplete_forecast};

    const double margin_radius = radius + world::BASELINE_MARGIN_METERS;
    const auto margin = universe.predict_craft_interaction(anchor, id, margin_radius, end_ut_sec);
    if (const auto entry = first_entry(universe, anchor, id, margin_radius, margin))
      consider({id, *entry, WarpStopReason::physics_required});

    const auto entry = first_entry(universe, anchor, id, radius, pair);
    if (!entry) continue;
    consider({id, *entry - world::ADMISSION_LEAD_SEC, WarpStopReason::physics_required});
    const auto previous = scene.warned_entries.find(std::minmax(anchor, id));
    if (previous == scene.warned_entries.end() || std::abs(previous->second - *entry) > 0.001)
      consider({id, *entry - WARNING_LEAD_SEC, WarpStopReason::collision_warning, entry});
  }
  return earliest;
}

void start_local_physics_preview(world::Universe &universe, world::CraftId id) {
  universe.enable_local_physics(
      id,
      id,
      universe.craft(id).part_colliders(),
      ORBITAL_TEST_PREVIEW_WELD,
      {100, 10},
      ORBITAL_TEST_SUBSTEPS,
      world::LocalPhysicsPolicy::event_driven
  );
  for (const auto other : universe.craft_ids()) {
    if (other == id) continue;
    universe.track_local_physics_craft(
        other, universe.craft(other).part_colliders(), ORBITAL_TEST_PREVIEW_WELD
    );
  }
}
} // namespace

GameScene load_game_scene(const config::AssetResolver &resolver, bool local_physics_preview) {
  auto body_definitions = config::load_body_catalog(resolver);
  std::vector<world::BodyConfig> bodies;
  GameScene scene;
  bodies.reserve(body_definitions.size());
  scene.body_visuals.reserve(body_definitions.size());
  for (auto &definition : body_definitions) {
    bodies.push_back(std::move(definition.physical));
    scene.body_visuals.push_back(std::move(definition.visual));
  }

  const auto resources = config::load_config<std::vector<craft::ResourceTypeConfig>>(
      resolver, config::AssetPath("assets/resources.yaml")
  );

  // construct the Universe at its final heap address before any craft, since
  // craft retain it as their UniverseContext and it is non-movable
  scene.universe = std::make_unique<world::Universe>(
      world::UniverseConfig{.bodies = std::move(bodies), .resources = resources}
  );

  auto saved = config::load_save(resolver, scene_save_path());
  scene.craft.reserve(saved.crafts.size());
  for (auto &craft : saved.crafts) {
    scene.craft.push_back(scene.universe->add_craft(std::move(craft), saved.part_types));
  }
  if (local_physics_preview) {
    if (scene.craft.empty()) {
      throw std::invalid_argument("Local physics preview requires a craft");
    }
    scene.physics_preview_craft = scene.craft.front();
    start_local_physics_preview(*scene.universe, *scene.physics_preview_craft);
  }
  return scene;
}

void finish_warp_stop(GameScene &scene, TickScheduler &scheduler, TickSchedule &schedule) {
  const auto &stop = schedule.stop.value();
  const auto anchor = scene.physics_preview_craft.value();
  auto &universe = *scene.universe;
  if (!universe.local_physics_world()) start_local_physics_preview(universe, anchor);
  if (stop.reason == WarpStopReason::collision_warning)
    scene.warned_entries[std::minmax(anchor, stop.neighbor)] = stop.entry_ut_sec.value();
  scheduler.cancel_warp();
  universe.controls().set_pilot_locked(false);
  schedule.warp = scheduler.warp();
  schedule.warp_limited = true;
  schedule.limiting_craft = stop.neighbor;
}

TickSchedule schedule_scene_ticks(
    GameScene &scene,
    TickScheduler &scheduler,
    SchedulerActions actions,
    double real_dt,
    std::span<const world::PilotSample> samples,
    std::vector<world::CommandRouter::Result> *results
) {
  auto &universe = *scene.universe;
  auto &controls = universe.controls();
  const bool was_locked = pilot_locked_at_warp(scheduler.warp());
  const double requested_warp = scheduler.requested_warp(actions);
  const bool requested_lock = pilot_locked_at_warp(requested_warp);
  const auto physics_craft = scene.physics_preview_craft;

  if (was_locked && !requested_lock) {
    if (physics_craft) start_local_physics_preview(universe, *physics_craft);
    controls.set_pilot_locked(false);
  }
  auto drained = controls.apply_commands();
  if (results) *results = std::move(drained);

  bool handoff_blocked = false;
  std::optional<world::CraftId> blocker;
  if (!was_locked && requested_lock) {
    blocker = warp_blocker(universe, samples);
    handoff_blocked = blocker.has_value();
    if (handoff_blocked) {
      actions.warp_steps = 0;
      actions.warp_cancel = false;
    }
  }

  // Preview the requested interval without consuming the clock's accumulated time.
  auto proposed = scheduler;
  auto schedule = proposed.advance(real_dt, actions, std::numeric_limits<double>::infinity());
  schedule.warp_limited = handoff_blocked;
  schedule.limiting_craft = blocker;
  const bool locked = pilot_locked_at_warp(schedule.warp);
  if (locked && physics_craft) {
    const double duration = schedule.fixed_step_count * simulation_batch(schedule.warp).tick_sec;
    schedule.stop = next_warp_stop(scene, universe.ut_sec() + duration);
    // A craft that already needs physics prevents departure. A crossing later in
    // this very first interval is still a stop, as is any stop while on rails.
    if (!was_locked && schedule.stop && schedule.stop->reason == WarpStopReason::physics_required &&
        schedule.stop->ut_sec <= universe.ut_sec()) {
      auto limited = scheduler.advance(real_dt, actions, CONTROLLABLE_WARP_LIMIT);
      limited.limiting_craft = schedule.stop->neighbor;
      return limited;
    }
  }
  scheduler = proposed;
  if (schedule.stop && schedule.stop->ut_sec <= universe.ut_sec()) {
    finish_warp_stop(scene, scheduler, schedule);
    schedule.fixed_step_count = 0;
    return schedule;
  }
  if (locked && physics_craft && !was_locked && !universe.return_to_rails_for_warp()) {
    throw std::logic_error("Local physics is not at committed UT");
  }
  controls.set_pilot_locked(locked);
  return schedule;
}

} // namespace flop::app
