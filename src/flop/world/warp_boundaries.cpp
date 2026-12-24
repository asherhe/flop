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
  } catch (const std::invalid_argument &) {
    return {};
  }
}

bool needs_physics_now(const CraftInteraction &pair) {
  return pair.within_baseline ||
         (pair.time_to_impact_sec && *pair.time_to_impact_sec <= ADMISSION_LEAD_SEC);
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

// The orbit search returns a qualifying minimum or an overlapping endpoint.
std::optional<double> PhysicsManager::first_entry(
    Universe &universe,
    CraftId first,
    CraftId second,
    double radius,
    const CraftInteraction &prediction
) {
  if (prediction.distance_meters <= radius) return universe.ut_sec();
  if (!prediction.encounter) return {};
  if (prediction.entry_ut_sec) return prediction.entry_ut_sec;
  double outside = universe.ut_sec();
  double inside = prediction.encounter->ut_sec;
  for (;;) {
    const double mid = std::midpoint(outside, inside);
    if (mid == outside || mid == inside) return inside;
    if (universe.predict_craft_interaction(first, second, radius, mid).encounter) inside = mid;
    else outside = mid;
  }
}

const PhysicsManager::EnvelopeRow &PhysicsManager::prepare_envelope_row(
    Universe &universe, double end_ut
) {
  const double now = universe.ut_sec();
  if (envelope_epoch_ != now) {
    envelope_rows_.clear();
    const auto origins = universe.origins_.origins();
    body_samples_.assign(origins.size() + 1, std::nullopt);
    for (const auto &body : origins) {
      if (!body.parent) continue;
      try {
        body_samples_[static_cast<std::size_t>(body.id)] =
            universe.origins_.propagator_about_parent(body.id).state_at(now);
      } catch (const std::domain_error &) {
      } catch (const std::runtime_error &) {}
    }
    envelope_epoch_ = now;
  }
  if (const auto existing = envelope_rows_.find(end_ut); existing != envelope_rows_.end())
    return existing->second;

  EnvelopeRow row;
  row.reserve(universe.craft_count());
  for (const auto id : universe.craft_order()) {
    std::optional<EncounterEnvelope> bound;
    try {
      bound = build_envelope(universe, id, end_ut - now);
    } catch (const std::domain_error &) {
    } catch (const std::runtime_error &) {}
    row.push_back(bound);
  }
  return envelope_rows_.emplace(end_ut, std::move(row)).first->second;
}

std::optional<PhysicsManager::EncounterEnvelope> PhysicsManager::build_envelope(
    const Universe &universe, CraftId id, double dt
) const {
  const auto sample = universe.sample_live_craft(id);
  if (!sample) return {};
  const auto &origins = universe.origins_;
  const auto &native = origins.origin(sample->output_origin_id);
  const bool landed = universe.landed_state(id) != nullptr;
  auto native_travel =
      landed ? std::optional{std::min(
                   2 * sample->state.position.length(), sample->state.velocity.length() * dt
               )}
             : travel_bound(sample->state, native.gravitational_parameter, dt);
  if (!native_travel) return {};
  // a gravity-only displacement bound cannot exclude motion imparted by rotating air
  if (!landed) {
    const auto &body = universe.body(native.id);
    const double radius_meters = sample->state.position.length();
    if (body.atmosphere() && radius_meters - *native_travel <=
                                 body.config().radius_meters + body.atmosphere()->extent_meters) {
      // in rotating axes drag dissipates the sum of translation and spin energy.
      // coriolis does no work. bound gravity and centrifugal acceleration while
      // displacement is below half the initial radius, then add frame rotation.
      const auto &craft = universe.craft(id);
      const auto mass = craft.mass_properties();
      const auto rate_rad_per_s = body.rotation().rate_rad_per_s();
      const auto air_m_per_s = rate_rad_per_s * sample->state.position.perpendicular();
      const auto spin_rad_per_s =
          mass.moment_of_inertia_kg_m2 > 0
              ? craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
              : 0;
      const auto speed_m_per_s = std::hypot(
          (sample->state.velocity - air_m_per_s).length(),
          (spin_rad_per_s - rate_rad_per_s) *
              std::sqrt(mass.moment_of_inertia_kg_m2 / mass.total_mass_kg)
      );
      const auto half_radius_meters = radius_meters / 2;
      const auto acceleration_m_per_s2 =
          native.gravitational_parameter / half_radius_meters / half_radius_meters +
          3 * half_radius_meters * rate_rad_per_s * rate_rad_per_s;
      native_travel = (speed_m_per_s + air_m_per_s.length() + acceleration_m_per_s2 * dt / 2) * dt;
      if (!(*native_travel < half_radius_meters)) return {};
    }
  }
  if (!landed && native.parent &&
      !(sample->state.position.length() + *native_travel < native.sphere_of_influence_radius))
    return {};
  for (const auto &child : origins.origins()) {
    if (landed || child.parent != native.id) continue;
    const auto &motion = body_samples_[static_cast<std::size_t>(child.id)];
    if (!motion) return {};
    const auto child_travel = travel_bound(*motion, native.gravitational_parameter, dt);
    if (!child_travel || !((sample->state.position - motion->position).length() >
                           child.sphere_of_influence_radius + *child_travel + *native_travel))
      return {};
  }
  // Each ancestor adds a bounded arc in the same parallel axes.
  auto center = sample->state.position;
  double radius = *native_travel;
  double magnitudes = center.length();
  for (auto source = native.id; origins.origin(source).parent;) {
    const auto parent = *origins.origin(source).parent;
    const auto &motion = body_samples_[static_cast<std::size_t>(source)];
    if (!motion) return {};
    const auto travel = travel_bound(*motion, origins.origin(parent).gravitational_parameter, dt);
    if (!travel) return {};
    center += motion->position;
    magnitudes += motion->position.length();
    radius += *travel;
    source = parent;
  }
  radius += 64 * std::numeric_limits<double>::epsilon() * magnitudes;
  if (!is_finite(center) || !std::isfinite(radius)) return {};
  return EncounterEnvelope{center, radius};
}

bool PhysicsManager::clearly_separated(
    const std::optional<EncounterEnvelope> &first,
    const std::optional<EncounterEnvelope> &second,
    double radius
) {
  return first && second &&
         (first->center - second->center).length() > radius + first->radius + second->radius;
}

bool PhysicsManager::has_predicted_shadow_interaction(Universe &universe, CraftId id) {
  const auto order = universe.craft_order();
  if (order.size() < 2) return false;
  const auto radius = interaction_radius(universe, id);
  if (!radius) return true;
  const auto index = std::ranges::find(order, id) - order.begin();
  const double end = universe.ut_sec() + WARNING_LEAD_SEC;
  const auto &bounds = prepare_envelope_row(universe, end);
  for (std::size_t peer = 0; peer < order.size(); ++peer) {
    const auto other = order[peer];
    if (other == id || universe.craft_is_frozen(other)) continue;
    const auto other_radius = interaction_radius(universe, other);
    if (!other_radius) continue;
    const double combined = *radius + *other_radius;
    if (clearly_separated(bounds[index], bounds[peer], combined + BASELINE_MARGIN_METERS)) continue;
    const auto forecast = forecast_pair(universe, id, other, combined, end);
    if (!forecast || !forecast->complete || forecast->within_baseline || forecast->encounter)
      return true;
  }
  return false;
}

std::vector<PhysicsManager::Boundary> PhysicsManager::boundaries(
    Universe &universe, double end_ut_sec, std::vector<TickFact> *facts
) {
  // Rapid passes resolve in encounter advancement without interrupting warp
  // or imposing a ceiling; plan them before admission boundaries are read.
  scan_instant_encounters(universe, end_ut_sec, facts);
  struct Candidate {
    CraftId id;
    std::size_t index;
    double radius;
  };
  std::vector<Candidate> candidates;
  const auto order = universe.craft_order();
  for (std::size_t i = 0; i < order.size(); ++i) {
    const auto id = order[i];
    if (universe.craft_is_frozen(id)) continue;
    if (const auto radius = interaction_radius(universe, id))
      candidates.push_back({id, i, *radius});
  }
  if (candidates.size() < 2) return {};

  const double now = universe.ut_sec();
  const double admission_end = end_ut_sec + ADMISSION_LEAD_SEC;
  const double warning_end = end_ut_sec + WARNING_LEAD_SEC;
  const auto &admission = prepare_envelope_row(universe, admission_end);
  const EnvelopeRow *warning = nullptr;
  std::vector<Boundary> due;
  for (auto first = candidates.begin(); first != candidates.end(); ++first) {
    for (auto second = std::next(first); second != candidates.end(); ++second) {
      if (universe.landed_state(first->id) && universe.landed_state(second->id)) continue;
      const Pair pair{first->id, second->id};
      const double combined_radius = first->radius + second->radius;
      const bool may_warn =
          rails_only_ && (controlled(universe, pair.first) || controlled(universe, pair.second));
      const double margin_radius = combined_radius + BASELINE_MARGIN_METERS;
      const bool suppressed = instant_suppressed(pair);
      const bool admission_clear =
          suppressed ||
          clearly_separated(admission[first->index], admission[second->index], margin_radius);
      const auto *resident = find(pair.first);
      const bool both_live = resident && resident == find(pair.second);
      // A shorter forecast can miss an entry that already admitted this pair.
      // Only losing shared residency makes a reported admission eligible again.
      // Known limitation (audit c2aa72c, finding 8). Split authority also
      // loses this guard, so ordinary handoff can stop warp. Handoff changes
      // are deferred with episode semantics.
      if (!both_live) reported_physics_.erase(pair);
      if (!suppressed && both_live && resident->compound() && rails_only_ &&
          pair_needs_detail(universe, pair)) {
        due.push_back({pair, now, BoundaryKind::physics});
        continue;
      }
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
        if (physics_ut_sec <= end_ut_sec)
          due.push_back({pair, physics_ut_sec, BoundaryKind::physics});
        if (!immediate && (!forecast->complete || !margin || !margin->complete))
          due.push_back({pair, now, BoundaryKind::incomplete});
      }

      if (both_live) {
        warned_entries_.erase(pair);
        continue;
      }
      if (!may_warn) continue;
      if (!warning) warning = &prepare_envelope_row(universe, warning_end);
      if (clearly_separated((*warning)[first->index], (*warning)[second->index], combined_radius))
        continue;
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

std::optional<BlockedTick> PhysicsManager::rebound_links(
    Universe &universe, const std::set<CraftId> &changed, double end_ut,
    std::vector<Pair> &links, std::vector<TickFact> &facts
) {
  const auto &bounds = prepare_envelope_row(universe, end_ut);
  const auto order = universe.craft_order();
  EncounterReforecast diagnostic{universe.ut_sec(), changed.size(), 0, 0};
  for (const auto id : changed) {
    const auto radius = interaction_radius(universe, id);
    if (!radius || universe.craft_is_frozen(id)) continue;
    const auto source = find(id);
    const auto index = std::ranges::find(order, id) - order.begin();
    for (std::size_t i = 0; i < order.size(); ++i) {
      const auto other = order[i];
      if (id == other || (other < id && changed.contains(other)) ||
          universe.craft_is_frozen(other) || (source && source == find(other))) continue;
      const auto other_radius = interaction_radius(universe, other);
      if (!other_radius) continue;
      if (instant_suppressed(std::minmax(id, other))) continue;
      ++diagnostic.candidate_pairs;
      const double combined = *radius + *other_radius;
      if (clearly_separated(bounds[index], bounds[i], combined + BASELINE_MARGIN_METERS)) continue;
      ++diagnostic.searched_pairs;
      const auto forecast = forecast_pair(universe, id, other, combined, end_ut);
      if (forecast && (needs_physics_now(*forecast) || forecast->encounter)) {
        links.emplace_back(std::minmax(id, other));
      } else if (!forecast || !forecast->complete) {
        facts.emplace_back(diagnostic);
        return BlockedTick{id, end_ut, forecast ? std::optional{forecast->searched_through_ut_sec} : std::nullopt,
                           TickBlockReason::incomplete_coverage, "Could not reforecast the remaining interval after contact"};
      }
    }
  }
  facts.emplace_back(diagnostic);
  return {};
}

bool PhysicsManager::boundary_stops(Universe &universe, const Boundary &boundary) const {
  if ((boundary.kind == BoundaryKind::physics || boundary.kind == BoundaryKind::warning) &&
      instant_suppressed(boundary.pair))
    return false;
  if (boundary.kind == BoundaryKind::physics) {
    if (!rails_only_ && !pair_needs_detail(universe, boundary.pair)) return false;
    if (reported_physics_.contains(boundary.pair)) {
      const auto &[first, second] = boundary.pair;
      const auto *local = find(first);
      if (local && local == find(second)) {
        return rails_only_ && local->compound() && pair_needs_detail(universe, boundary.pair);
      }
    }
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
  bool reset_warp = false;
  std::vector<Pair> due_links;
  for (const auto &boundary : due) {
    const auto &[first, second] = boundary.pair;
    if (boundary.ut_sec > universe.ut_sec()) break;
    if (boundary.kind == BoundaryKind::warning) {
      // The last controlling session may have expired while advancing to this boundary.
      if (!was_on_rails || (!controlled(universe, first) && !controlled(universe, second)))
        continue;
      const bool enforced = !instant_suppressed(boundary.pair);
      warned_entries_[boundary.pair] = boundary.entry_ut_sec;
      result.facts.emplace_back(
          CollisionWarning{first, second, boundary.ut_sec, boundary.entry_ut_sec, enforced}
      );
      reset_warp |= enforced;
      stopped |= enforced;
    } else if (boundary.kind == BoundaryKind::incomplete) {
      if (!was_on_rails) continue;
      constexpr bool enforced = true;
      result.facts.emplace_back(
          PhysicsStop{
              first, second, boundary.ut_sec, PhysicsStopReason::incomplete_forecast, enforced
          }
      );
      reset_warp |= enforced;
      stopped |= enforced;
    } else {
      if (instant_suppressed(boundary.pair)) continue;
      const bool detailed = pair_needs_detail(universe, boundary.pair);
      const auto *resident = find(first);
      if (!detailed && resident && resident == find(second)) {
        reported_physics_[boundary.pair] = true;
        continue;
      }
      if (detailed && !boundary_stops(universe, boundary)) continue;
      due_links.push_back(boundary.pair);
      reset_warp |= detailed;
      stopped |= detailed || was_on_rails;
    }
  }
  if (reset_warp && rails_only_) universe.select_warp(0, reset);
  if (!due_links.empty()) {
    Step membership;
    result.blocked = prepare(universe, membership, universe.ut_sec(), true, {}, {}, due_links);
    if (!result.blocked) {
      result.facts.insert(
          result.facts.end(), membership.surface_grouping.begin(), membership.surface_grouping.end()
      );
      for (const auto &[first, second] : due_links) {
        reported_physics_[{first, second}] = true;
        if (!pair_needs_detail(universe, {first, second})) continue;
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
