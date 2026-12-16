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
      const auto *resident = find(pair.first);
      const bool both_live = resident && resident == find(pair.second);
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
      if (!both_live && !immediate && (!forecast->complete || !margin))
        due.push_back({pair, now, BoundaryKind::incomplete});

      const auto warned = warned_entries_.find(pair);
      if (both_live || (!entry && forecast->complete && warned != warned_entries_.end() &&
                        forecast->searched_through_ut_sec >= warned->second)) {
        warned_entries_.erase(pair);
      } else if (
          rails_only_ && entry &&
          (controlled(universe, pair.first) || controlled(universe, pair.second) ||
           *entry <= now + ADMISSION_LEAD_SEC) &&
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

bool PhysicsManager::boundary_stops(Universe &universe, const Boundary &boundary) const {
  if (boundary.kind == BoundaryKind::physics) {
    const auto reported = reported_physics_.find(boundary.pair);
    if (reported != reported_physics_.end() && reported->second) return false;
  } else if (!rails_only_) {
    return false;
  }
  return true;
}

bool PhysicsManager::report_boundaries(
    Universe &universe, std::span<const Boundary> due, StepResult &result
) {
  const bool was_on_rails = rails_only_;
  StepResult reset;
  bool stopped = false;
  std::vector<Pair> due_links;
  for (const auto &boundary : due) {
    const auto &[first, second] = boundary.pair;
    if (boundary.ut_sec > universe.ut_sec()) break;
    if (boundary.kind == BoundaryKind::warning) {
      if (!was_on_rails) continue;
      constexpr bool enforced = true;
      warned_entries_[boundary.pair] = boundary.entry_ut_sec;
      result.facts.emplace_back(
          CollisionWarning{first, second, boundary.ut_sec, boundary.entry_ut_sec, enforced}
      );
      stopped |= enforced;
    } else if (boundary.kind == BoundaryKind::incomplete) {
      if (!was_on_rails) continue;
      constexpr bool enforced = true;
      result.facts.emplace_back(
          PhysicsStop{
              first, second, boundary.ut_sec, PhysicsStopReason::incomplete_forecast, enforced
          }
      );
      stopped |= enforced;
    } else {
      if (reported_physics_.contains(boundary.pair)) continue;
      due_links.push_back(boundary.pair);
      stopped = true;
    }
  }
  if (stopped && rails_only_) universe.select_warp(0, reset);
  if (!due_links.empty()) {
    Step membership;
    result.blocked = prepare(universe, membership, universe.ut_sec(), true, {}, {}, due_links);
    if (!result.blocked) {
      for (const auto &[first, second] : due_links) {
        reported_physics_[{first, second}] = true;
        result.facts.emplace_back(
            PhysicsStop{first, second, universe.ut_sec(), PhysicsStopReason::interaction, true}
        );
      }
    }
  }
  result.facts.insert(
      result.facts.end(),
      std::make_move_iterator(reset.facts.begin()),
      std::make_move_iterator(reset.facts.end())
  );
  return stopped;
}

} // namespace flop::world
