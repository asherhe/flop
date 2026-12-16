#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>

#include "flop/world/physics_manager.hpp"

namespace flop::world {
namespace {

constexpr double WARNING_LEAD_SEC = 60.0;
constexpr double WARNING_ENTRY_TOLERANCE_SEC = 0.001;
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

std::vector<PhysicsManager::Boundary> PhysicsManager::boundaries(
    Universe &universe, double end_ut_sec
) {
  std::vector<std::pair<CraftId, double>> radii;
  for (const auto id : universe.craft_ids()) {
    if (universe.craft_is_frozen(id)) continue;
    if (const auto radius = interaction_radius(universe, id)) radii.emplace_back(id, *radius);
  }

  const double now = universe.ut_sec();
  const double lookahead_sec = rails_only_ ? WARNING_LEAD_SEC : ADMISSION_LEAD_SEC;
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
      const auto *local = find(pair.first);
      const bool both_live = local && local == find(pair.second);
      if (both_live || (!entry && forecast->complete && warned != warned_entries_.end() &&
                        forecast->searched_through_ut_sec >= warned->second)) {
        warned_entries_.erase(pair);
      } else if (
          rails_only_ && entry &&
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

PhysicsManager::Active *PhysicsManager::compatible_world(
    Universe &universe, Pair pair, double at_ut_sec
) const {
  if (auto *local = find(pair.first)) return local;
  if (auto *local = find(pair.second)) return local;
  for (const auto &local : active_) {
    const auto anchor_radius = interaction_radius(universe, local->anchor_id);
    if (!anchor_radius) continue;
    for (const auto id : {pair.first, pair.second}) {
      const auto prediction = forecast_pair(
          universe,
          local->anchor_id,
          id,
          *anchor_radius + interaction_radius(universe, id).value(),
          at_ut_sec + ADMISSION_LEAD_SEC
      );
      if (prediction && (needs_physics_now(*prediction) || prediction->encounter))
        return local.get();
    }
  }
  return nullptr;
}

bool PhysicsManager::can_admit(Universe &universe, Pair pair, double at_ut_sec) const {
  if (settings_.enabled && (controlled(universe, pair.first) || controlled(universe, pair.second)))
    return true;
  const auto *first = find(pair.first);
  const auto *second = find(pair.second);
  if (first && second && first != second) return false;
  if (compatible_world(universe, pair, at_ut_sec)) return true;
  const auto *local = primary();
  if (!local) {
    if (!settings_.enabled || rails_only_) return true;
    const auto ids = universe.craft_ids();
    return std::ranges::none_of(ids, [&](CraftId id) {
      return id != pair.first && id != pair.second && interaction_radius(universe, id) &&
             requires_physics(universe, id, true);
    });
  }
  if (active_.size() > 1) return false;
  for (auto member = local->members.begin(); member != local->members.end(); ++member) {
    const auto id = member->first;
    if (controlled(universe, id) || requires_physics(universe, id, !rails_only_)) return false;
    const double radius = interaction_radius(universe, id).value();
    for (auto other = std::next(member); other != local->members.end(); ++other) {
      const auto other_id = other->first;
      const auto prediction = forecast_pair(
          universe,
          id,
          other_id,
          radius + interaction_radius(universe, other_id).value(),
          universe.ut_sec()
      );
      if (!prediction || needs_physics_now(*prediction)) return false;
    }
  }
  return true;
}

bool PhysicsManager::boundary_stops(Universe &universe, const Boundary &boundary) const {
  if (boundary.kind == BoundaryKind::physics) {
    const auto reported = reported_physics_.find(boundary.pair);
    if (reported != reported_physics_.end() && reported->second) return false;
  } else if (!rails_only_) {
    return false;
  }
  return can_admit(universe, boundary.pair, boundary.ut_sec);
}

bool PhysicsManager::report_boundaries(
    Universe &universe, std::span<const Boundary> due, StepResult &result
) {
  const bool was_on_rails = rails_only_;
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
        if (rails_only_) universe.select_warp(0, reset);
        admit(universe, boundary.pair);
        stopped = true;
      }
    }
  }
  if (stopped && rails_only_) universe.select_warp(0, reset);
  result.facts.insert(
      result.facts.end(),
      std::make_move_iterator(reset.facts.begin()),
      std::make_move_iterator(reset.facts.end())
  );
  return stopped;
}

void PhysicsManager::admit(Universe &universe, Pair pair) {
  auto *first = find(pair.first);
  auto *second = find(pair.second);
  // A pair already in physics is transferred during common preflight.
  if (first && second) return;
  const bool managed =
      settings_.enabled && (controlled(universe, pair.first) || controlled(universe, pair.second));
  auto *current =
      managed ? (first ? first : second) : compatible_world(universe, pair, universe.ut_sec());
  auto *previous = !managed && !current ? primary() : nullptr;
  std::unique_ptr<Active> replacement;
  if (!current) {
    const auto anchor_id = controlled(universe, pair.second) && !controlled(universe, pair.first)
                               ? pair.second
                               : pair.first;
    const auto anchor = universe.sample_live_craft(anchor_id).value();
    replacement = std::make_unique<Active>(
        anchor_id,
        previous ? previous->substeps : settings_.substeps,
        universe.origins_,
        orbit::OrbitState{anchor.ut_sec, anchor.state, anchor.output_origin_id},
        previous ? previous->recenter : settings_.recenter
    );
    if (previous) {
      replacement->waiting = previous->waiting;
      for (const auto &[id, member] : previous->members)
        replacement->waiting.emplace(
            id, Member{member.weld, LocalPhysicsPolicy::event_driven, false, {}, true}
        );
    }
  }
  auto &local = replacement ? *replacement : *current;
  std::map<CraftId, Member> consumed;
  std::vector<CraftId> added;
  added.reserve(2);
  const auto add = [&](CraftId id, CraftId neighbor) {
    if (local.members.contains(id)) return;
    auto pending = local.waiting.extract(id);
    const auto weld = pending.empty() ? settings_.weld : pending.mapped().weld;
    if (!pending.empty()) consumed.insert(std::move(pending));
    auto &entry = universe.craft_.at(id);
    const auto sample = universe.sample_live_craft(id).value();
    const auto colliders =
        entry.colliders.empty() ? entry.craft->part_colliders() : entry.colliders;
    local.add(
        entry,
        {sample.ut_sec, sample.state, sample.output_origin_id},
        colliders,
        weld,
        LocalPhysicsPolicy::event_driven
    );
    added.push_back(id);
    auto &member = local.members.at(id);
    member.managed = managed;
    member.automatic = !managed && id != local.anchor_id;
    if (member.automatic) member.admission_neighbor = neighbor;
  };
  try {
    add(pair.first, pair.second);
    add(pair.second, pair.first);
  } catch (...) {
    for (const auto id : added) {
      local.world.remove_craft(id);
      local.members.erase(id);
    }
    local.waiting.merge(consumed);
    throw;
  }
  if (replacement) {
    if (previous && !return_to_rails_for_warp(universe))
      throw std::logic_error("Local physics is not at committed UT");
    active_.push_back(std::move(replacement));
  }
}

} // namespace flop::world
