#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>

#include "flop/world/warp_manager.hpp"

namespace flop::world {
namespace {

constexpr double WARNING_LEAD_SEC = 60.0;
constexpr double WARNING_ENTRY_TOLERANCE_SEC = 0.001;
constexpr physics::WeldSettings DEFAULT_WELD{8, 6, 1, 1};

std::optional<double> radius_of(const Universe &universe, CraftId id) {
  if (const auto radius = universe.craft_interaction_radius_meters(id)) return radius;
  const auto &craft = universe.craft(id);
  if (craft.parts().empty() || std::ranges::any_of(craft.parts(), [](const auto &part) {
        return part.colliders.polygons.empty();
      }))
    return {};
  return interaction_radius_meters(craft, craft.part_colliders());
}

std::optional<CraftInteraction> forecast_pair(
    Universe &universe, CraftId first, CraftId second, double radius, double end_ut_sec
) {
  try {
    return universe.predict_craft_interaction(first, second, radius, end_ut_sec);
  } catch (const std::domain_error &) {
    return {};
  } catch (const std::runtime_error &) {
    return {};
  }
}

bool needs_physics_now(const CraftInteraction &pair) {
  return pair.within_baseline ||
         (pair.time_to_impact_sec && *pair.time_to_impact_sec <= ADMISSION_LEAD_SEC);
}

// The orbit search returns a qualifying minimum or an overlapping endpoint.
std::optional<double> first_entry(
    Universe &universe,
    CraftId first,
    CraftId second,
    double radius,
    const CraftInteraction &prediction
) {
  if (prediction.distance_meters <= radius) return universe.ut_sec();
  if (!prediction.encounter) return {};
  double outside = universe.ut_sec();
  double inside = prediction.encounter->ut_sec;
  for (;;) {
    const double mid = std::midpoint(outside, inside);
    if (mid == outside || mid == inside) return inside;
    if (universe.predict_craft_interaction(first, second, radius, mid, 0).encounter) inside = mid;
    else outside = mid;
  }
}

} // namespace

std::vector<WarpManager::Boundary> WarpManager::boundaries(Universe &universe, double end_ut_sec) {
  std::vector<std::pair<CraftId, double>> radii;
  for (const auto id : universe.craft_ids()) {
    if (const auto radius = radius_of(universe, id)) radii.emplace_back(id, *radius);
  }

  const double now = universe.ut_sec();
  const auto *local = universe.local_physics_.get();
  const double lookahead_sec = status_.rails_only ? WARNING_LEAD_SEC : ADMISSION_LEAD_SEC;
  std::vector<Boundary> due;
  for (auto first = radii.begin(); first != radii.end(); ++first) {
    for (auto second = std::next(first); second != radii.end(); ++second) {
      const Pair pair{first->first, second->first};
      const double combined_radius = first->second + second->second;
      const auto forecast = forecast_pair(
          universe, pair.first, pair.second, combined_radius, end_ut_sec + lookahead_sec
      );
      if (!forecast) {
        due.push_back({pair, now, BoundaryKind::incomplete});
        continue;
      }
      const auto entry = first_entry(universe, pair.first, pair.second, combined_radius, *forecast);
      const bool immediate = needs_physics_now(*forecast);

      const double margin_radius = combined_radius + BASELINE_MARGIN_METERS;
      const auto margin =
          forecast_pair(universe, pair.first, pair.second, margin_radius, end_ut_sec);
      const auto margin_entry =
          margin ? first_entry(universe, pair.first, pair.second, margin_radius, *margin)
                 : std::optional<double>{};
      double physics_ut_sec = margin_entry.value_or(std::numeric_limits<double>::infinity());
      if (immediate) physics_ut_sec = now;
      else if (entry) physics_ut_sec = std::min(physics_ut_sec, *entry - ADMISSION_LEAD_SEC);
      physics_ut_sec = std::max(physics_ut_sec, now);
      if (physics_ut_sec > now) reported_physics_.erase(pair);
      if (physics_ut_sec <= end_ut_sec)
        due.push_back({pair, physics_ut_sec, BoundaryKind::physics});
      if (!immediate && (!forecast->complete || !margin))
        due.push_back({pair, now, BoundaryKind::incomplete});

      const auto warned = warned_entries_.find(pair);
      const bool both_live =
          local && local->world.contains(pair.first) && local->world.contains(pair.second);
      if (both_live || (!entry && forecast->complete && warned != warned_entries_.end() &&
                        forecast->searched_through_ut_sec >= warned->second)) {
        warned_entries_.erase(pair);
      } else if (
          status_.rails_only && entry &&
          (warned == warned_entries_.end() ||
           std::abs(warned->second - *entry) > WARNING_ENTRY_TOLERANCE_SEC)
      ) {
        const double warning_ut_sec = std::max(now, *entry - WARNING_LEAD_SEC);
        if (warning_ut_sec <= end_ut_sec && warning_ut_sec < physics_ut_sec)
          due.push_back({pair, warning_ut_sec, BoundaryKind::warning, *entry});
      }
    }
  }
  std::ranges::sort(due, {}, [](const Boundary &boundary) {
    return std::tuple{boundary.ut_sec, boundary.kind, boundary.pair};
  });
  return due;
}

bool WarpManager::uses_current_world(Universe &universe, Pair pair, double at_ut_sec) const {
  const auto &local = *universe.local_physics_;
  if (local.world.contains(pair.first) || local.world.contains(pair.second)) return true;

  const auto anchor_radius = radius_of(universe, local.anchor_id);
  if (!anchor_radius) return false;
  for (const auto id : {pair.first, pair.second}) {
    if (id == local.anchor_id) return true;
    const auto prediction = forecast_pair(
        universe,
        local.anchor_id,
        id,
        *anchor_radius + radius_of(universe, id).value(),
        at_ut_sec + ADMISSION_LEAD_SEC
    );
    if (prediction && (needs_physics_now(*prediction) || prediction->encounter)) return true;
  }
  return false;
}

bool WarpManager::can_admit(Universe &universe, Pair pair, double at_ut_sec) const {
  const auto *local = universe.local_physics_.get();
  if (!local || uses_current_world(universe, pair, at_ut_sec)) return true;
  for (auto member = local->members.begin(); member != local->members.end(); ++member) {
    const auto id = member->first;
    if (requires_physics(universe, id, !status_.rails_only)) return false;
    const double radius = radius_of(universe, id).value();
    for (auto other = std::next(member); other != local->members.end(); ++other) {
      const auto other_id = other->first;
      const auto prediction = forecast_pair(
          universe, id, other_id, radius + radius_of(universe, other_id).value(), universe.ut_sec()
      );
      if (!prediction || needs_physics_now(*prediction)) return false;
    }
  }
  return true;
}

bool WarpManager::boundary_stops(Universe &universe, const Boundary &boundary) const {
  if (boundary.kind == BoundaryKind::physics) {
    const auto reported = reported_physics_.find(boundary.pair);
    if (reported != reported_physics_.end() && reported->second) return false;
  } else if (!status_.rails_only) {
    return false;
  }
  return can_admit(universe, boundary.pair, boundary.ut_sec);
}

bool WarpManager::report_boundaries(
    Universe &universe, std::span<const Boundary> due, StepResult &result
) {
  const bool was_on_rails = status_.rails_only;
  StepResult reset;
  bool stopped = false;
  for (const auto &boundary : due) {
    const auto &[first, second] = boundary.pair;
    if (boundary.ut_sec > universe.ut_sec()) break;
    if (boundary.kind == BoundaryKind::warning) {
      if (!was_on_rails) continue;
      const bool enforced = can_admit(universe, boundary.pair, universe.ut_sec());
      warned_entries_[boundary.pair] = boundary.entry_ut_sec;
      result.facts.emplace_back(
          CollisionWarning{first, second, boundary.ut_sec, boundary.entry_ut_sec, enforced}
      );
      stopped |= enforced;
    } else if (boundary.kind == BoundaryKind::incomplete) {
      if (!was_on_rails) continue;
      const bool enforced = can_admit(universe, boundary.pair, universe.ut_sec());
      result.facts.emplace_back(
          PhysicsStop{
              first, second, boundary.ut_sec, PhysicsStopReason::incomplete_forecast, enforced
          }
      );
      stopped |= enforced;
    } else {
      const auto reported = reported_physics_.find(boundary.pair);
      if (reported != reported_physics_.end() && reported->second) continue;
      const bool enforced = can_admit(universe, boundary.pair, universe.ut_sec());
      if (reported != reported_physics_.end() && !enforced) continue;
      reported_physics_[boundary.pair] = enforced;
      result.facts.emplace_back(
          PhysicsStop{first, second, boundary.ut_sec, PhysicsStopReason::interaction, enforced}
      );
      if (enforced) {
        if (status_.rails_only) select(universe, 0, reset);
        admit(universe, boundary.pair);
        stopped = true;
      }
    }
  }
  if (stopped && status_.rails_only) select(universe, 0, reset);
  result.facts.insert(
      result.facts.end(),
      std::make_move_iterator(reset.facts.begin()),
      std::make_move_iterator(reset.facts.end())
  );
  return stopped;
}

void WarpManager::admit(Universe &universe, Pair pair) const {
  auto *current = universe.local_physics_.get();
  std::unique_ptr<Universe::LocalPhysics> replacement;
  if (!current || !uses_current_world(universe, pair, universe.ut_sec())) {
    const auto anchor = universe.sample_live_craft(pair.first).value();
    replacement = std::make_unique<Universe::LocalPhysics>(
        pair.first,
        current ? current->substeps : 4,
        universe.origins_,
        orbit::OrbitState{anchor.ut_sec, anchor.state, anchor.output_origin_id},
        current ? current->recenter : RecenterThresholds{100, 10}
    );
    if (current) {
      replacement->waiting = current->waiting;
      for (const auto &[id, member] : current->members)
        replacement->waiting.emplace(
            id,
            Universe::LocalPhysics::Member{
                member.weld, LocalPhysicsPolicy::event_driven, false, {}, true
            }
        );
    }
  }
  auto &local = replacement ? *replacement : *current;
  const auto add = [&](CraftId id, CraftId neighbor) {
    if (local.members.contains(id)) return;
    auto pending = local.waiting.extract(id);
    const auto weld = pending.empty() ? DEFAULT_WELD : pending.mapped().weld;
    auto &entry = universe.craft_.at(id);
    const auto sample = universe.sample_live_craft(id).value();
    try {
      const auto colliders =
          entry.colliders.empty() ? entry.craft->part_colliders() : entry.colliders;
      local.add(
          entry,
          {sample.ut_sec, sample.state, sample.output_origin_id},
          colliders,
          weld,
          LocalPhysicsPolicy::event_driven
      );
    } catch (...) {
      if (!pending.empty()) local.waiting.insert(std::move(pending));
      throw;
    }
    auto &member = local.members.at(id);
    member.automatic = id != local.anchor_id;
    if (member.automatic) member.admission_neighbor = neighbor;
  };
  add(pair.first, pair.second);
  add(pair.second, pair.first);
  if (replacement) {
    if (current && !universe.return_to_rails_for_warp())
      throw std::logic_error("Local physics is not at committed UT");
    universe.local_physics_ = std::move(replacement);
  }
}

} // namespace flop::world
