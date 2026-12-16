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

// Bound the distance traveled while radius stays above half its initial value.
// Meeting the displacement bound proves that the arc cannot leave that region.
std::optional<double> travel_bound(const orbit::StateVectors &start, double mu, double dt) {
  const double half_radius = start.position.length() / 2;
  if (!(half_radius > 0) || !std::isfinite(half_radius)) return {};
  const double acceleration = (mu / half_radius) / half_radius;
  const double distance = (start.velocity.length() + 0.5 * acceleration * dt) * dt;
  if (!(distance < half_radius)) return {};
  return distance;
}

} // namespace

const std::optional<PhysicsManager::EncounterEnvelope> &PhysicsManager::envelope(
    Universe &universe, CraftId id, double end_ut
) {
  const double now = universe.ut_sec();
  if (envelope_epoch_ != now) {
    envelopes_.clear();
    envelope_epoch_ = now;
  }
  auto [entry, inserted] = envelopes_.try_emplace({id, end_ut});
  if (!inserted) return entry->second;
  const auto compute = [&]() -> std::optional<EncounterEnvelope> {
    const auto sample = universe.sample_live_craft(id);
    if (!sample || universe.craft_is_frozen(id)) return {};
    const auto &origins = universe.origins_;
    const auto &native = origins.origin(sample->output_origin_id);
    const auto dt = end_ut - now;
    const auto native_travel = travel_bound(sample->state, native.gravitational_parameter, dt);
    if (!native_travel) return {};
    if (native.parent &&
        !(sample->state.position.length() + *native_travel < native.sphere_of_influence_radius))
      return {};
    for (const auto &child : origins.origins()) {
      if (child.parent != native.id) continue;
      const auto motion = origins.propagator_about_parent(child.id).state_at(now);
      const auto child_travel = travel_bound(motion, native.gravitational_parameter, dt);
      if (!child_travel || !((sample->state.position - motion.position).length() >
                             child.sphere_of_influence_radius + *child_travel + *native_travel))
        return {};
    }
    // Each ancestor adds a bounded arc in the same parallel axes.
    auto center = sample->state.position;
    double radius = *native_travel;
    double magnitudes = center.length();
    for (auto source = native.id; origins.origin(source).parent;) {
      const auto parent = *origins.origin(source).parent;
      const auto motion = origins.propagator_about_parent(source).state_at(now);
      const auto travel = travel_bound(motion, origins.origin(parent).gravitational_parameter, dt);
      if (!travel) return {};
      center += motion.position;
      magnitudes += motion.position.length();
      radius += *travel;
      source = parent;
    }
    radius += 64 * std::numeric_limits<double>::epsilon() * magnitudes;
    if (!is_finite(center) || !std::isfinite(radius)) return {};
    return EncounterEnvelope{center, radius};
  };
  try {
    entry->second = compute();
  } catch (const std::domain_error &) {
  } catch (const std::runtime_error &) {}
  return entry->second;
}

bool PhysicsManager::clearly_separated(
    Universe &universe, Pair pair, double radius, double end_ut
) {
  const auto &first = envelope(universe, pair.first, end_ut);
  if (!first) return false;
  const auto &second = envelope(universe, pair.second, end_ut);
  return second &&
         (first->center - second->center).length() > radius + first->radius + second->radius;
}

std::vector<PhysicsManager::Boundary> PhysicsManager::boundaries(
    Universe &universe, double end_ut_sec
) {
  std::vector<std::pair<CraftId, double>> radii;
  for (const auto id : universe.craft_ids()) {
    if (universe.craft_is_frozen(id)) continue;
    if (const auto radius = interaction_radius(universe, id)) radii.emplace_back(id, *radius);
  }

  const double now = universe.ut_sec();
  const double admission_end = end_ut_sec + ADMISSION_LEAD_SEC;
  std::vector<Boundary> due;
  for (auto first = radii.begin(); first != radii.end(); ++first) {
    for (auto second = std::next(first); second != radii.end(); ++second) {
      const Pair pair{first->first, second->first};
      const double combined_radius = first->second + second->second;
      const bool may_warn =
          rails_only_ && (controlled(universe, pair.first) || controlled(universe, pair.second));
      const double margin_radius = combined_radius + BASELINE_MARGIN_METERS;
      const bool admission_clear = clearly_separated(universe, pair, margin_radius, admission_end);
      const auto *resident = find(pair.first);
      const bool both_live = resident && resident == find(pair.second);
      if (admission_clear) reported_physics_.erase(pair);
      if (admission_clear && !may_warn) continue;

      double physics_ut_sec = std::numeric_limits<double>::infinity();
      if (!admission_clear) {
        const auto forecast =
            forecast_pair(universe, pair.first, pair.second, combined_radius, admission_end);
        if (!forecast) {
          due.push_back({pair, now, BoundaryKind::incomplete});
          continue;
        }
        const bool immediate = needs_physics_now(*forecast);
        const auto entry =
            first_entry(universe, pair.first, pair.second, combined_radius, *forecast);
        const auto margin =
            forecast_pair(universe, pair.first, pair.second, margin_radius, end_ut_sec);
        const auto margin_entry =
            margin ? first_entry(universe, pair.first, pair.second, margin_radius, *margin)
                   : std::optional<double>{};
        physics_ut_sec = margin_entry.value_or(physics_ut_sec);
        if (immediate) physics_ut_sec = now;
        else if (entry) physics_ut_sec = std::min(physics_ut_sec, *entry - ADMISSION_LEAD_SEC);
        physics_ut_sec = std::max(physics_ut_sec, now);
        if (physics_ut_sec > now) reported_physics_.erase(pair);
        if (physics_ut_sec <= end_ut_sec)
          due.push_back({pair, physics_ut_sec, BoundaryKind::physics});
        if (!both_live && !immediate && (!forecast->complete || !margin || !margin->complete))
          due.push_back({pair, now, BoundaryKind::incomplete});
      }

      if (both_live) {
        warned_entries_.erase(pair);
        continue;
      }
      const double warning_end = end_ut_sec + WARNING_LEAD_SEC;
      if (!may_warn || clearly_separated(universe, pair, combined_radius, warning_end)) continue;
      const auto forecast =
          forecast_pair(universe, pair.first, pair.second, combined_radius, warning_end);
      if (!forecast) continue;
      const auto entry = first_entry(universe, pair.first, pair.second, combined_radius, *forecast);
      const auto warned = warned_entries_.find(pair);
      if (!entry && forecast->complete && warned != warned_entries_.end() &&
          forecast->searched_through_ut_sec >= warned->second) {
        warned_entries_.erase(pair);
      } else if (
          entry && (warned == warned_entries_.end() ||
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
