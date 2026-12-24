#include "flop/world/craft_interaction.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "flop/orbit/prediction/encounter.hpp"
#include "flop/physics/part_colliders.hpp"
#include "flop/world/universe.hpp"

namespace flop::world {
namespace {

std::optional<double> time_to_impact(Vec2d offset, Vec2d velocity, double distance, double radius) {
  if (distance <= radius) return 0.0;
  const double speed = velocity.length();
  if (speed == 0) return std::nullopt;
  const auto direction = velocity / speed;
  const double along = -offset.dot(direction);
  const double miss = std::abs(offset.cross(direction));
  if (along <= 0 || miss > radius) return std::nullopt;

  // use the conjugate to avoid subtracting nearly equal lengths near first contact
  const double half_chord = std::sqrt((radius - miss) * (radius + miss));
  return (distance - radius) * ((distance + radius) / (along + half_chord)) / speed;
}

// walk only overlapping patches, stopping as soon as either search runs out of coverage
void extend_approaches(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitPatchSegments &first,
    const orbit::OrbitPatchSegments &second,
    double &cursor,
    double end_ut_sec,
    std::size_t step_limit,
    std::vector<CraftApproach> &approaches
) {
  auto a = std::ranges::upper_bound(first.patches, cursor, {}, &orbit::OrbitPatch::end_ut);
  auto b = std::ranges::upper_bound(second.patches, cursor, {}, &orbit::OrbitPatch::end_ut);
  while (a != first.patches.end() && b != second.patches.end() && cursor < end_ut_sec) {
    const double end = std::min({end_ut_sec, a->end_ut, b->end_ut});
    if (cursor < end) {
      const auto result = orbit::closest_approaches_in_first_origin(
          origins, a->orbit, b->orbit, cursor, end, step_limit
      );
      for (const auto &event : result.encounters) {
        approaches.push_back({event.ut, (event.first.position - event.second.position).length()});
      }
      cursor = result.searched_through;
      if (cursor < end) break;
    }
    if (a->end_ut <= cursor) ++a;
    if (b->end_ut <= cursor) ++b;
  }
}

// use the same interpolant for closest approach, endpoint overlap and admission
void search_intervals(
    const orbit::OriginHierarchy &origins,
    std::span<const EncounterInterval> left,
    std::span<const EncounterInterval> right,
    double radius_meters,
    double end_ut_sec,
    std::size_t step_limit,
    CraftInteraction &result
) {
  auto &cursor = result.searched_through_ut_sec;
  std::optional<CraftApproach> overlap;
  while (!left.empty() && !right.empty() && cursor < end_ut_sec) {
    const auto &a = left.front();
    const auto &b = right.front();
    const double limit_sec = std::min({a.end_ut_sec, b.end_ut_sec, end_ut_sec});
    if (cursor < std::max(a.begin_ut_sec, b.begin_ut_sec)) break;
    if (cursor < limit_sec) {
      const auto search =
          orbit::search_encounter_arcs(origins, a.arc, b.arc, cursor, limit_sec, step_limit);
      const auto gap_meters = [&](double ut_sec) {
        const auto shift = origins.offset(b.arc.seed.origin_id, a.arc.seed.origin_id, ut_sec);
        return (b.arc.state_at(origins, ut_sec).position + shift.position -
                a.arc.state_at(origins, ut_sec).position)
            .length();
      };
      if (!result.encounter) {
        for (const auto &event : search.encounters) {
          const auto distance_meters = (event.first.position - event.second.position).length();
          if (distance_meters <= radius_meters) {
            result.encounter = CraftApproach{event.ut, distance_meters};
            break;
          }
        }
        const auto through = search.searched_through;
        // an overlap at an internal boundary brackets entry, but the minimum
        // may belong to the next interval
        if (!result.encounter && through > cursor) {
          const auto distance_meters = gap_meters(through);
          if (distance_meters <= radius_meters) overlap = CraftApproach{through, distance_meters};
        }
        if (!result.entry_ut_sec && (result.encounter || overlap)) {
          auto outside = cursor;
          auto inside = result.encounter ? result.encounter->ut_sec : overlap->ut_sec;
          for (;;) {
            const auto mid = std::midpoint(outside, inside);
            if (mid == outside || mid == inside) break;
            if (gap_meters(mid) <= radius_meters) inside = mid;
            else outside = mid;
          }
          result.entry_ut_sec = inside;
        }
      }
      cursor = search.searched_through;
      if (cursor < limit_sec) break;
    }
    if (a.end_ut_sec <= cursor) left = left.subspan(1);
    if (b.end_ut_sec <= cursor) right = right.subspan(1);
  }
  if (!result.encounter) result.encounter = overlap;
  result.complete = cursor == end_ut_sec;
}

} // namespace

std::vector<EncounterInterval> AtmosphericPrediction::encounter_intervals(
    const orbit::OrbitPatchSegments &ballistic
) const {
  std::vector<EncounterInterval> intervals;
  const auto append = [&](const orbit::OrbitPatchSegments &segments) {
    const auto through =
        segments.endpoint_resolved
            ? segments.searched_through
            : std::nextafter(segments.searched_through, -std::numeric_limits<double>::infinity());
    for (const auto &patch : segments.patches)
      intervals.push_back({{patch.orbit}, patch.begin_ut, std::min(patch.end_ut, through)});
  };
  if (status == AtmosphericPredictionStatus::no_passage) append(ballistic);
  else {
    append(incoming);
    if (passage.size() >= 2)
      intervals.push_back(
          {{passage.front(), passage}, passage.front().epoch, passage.back().epoch}
      );
    append(outgoing);
  }
  return intervals;
}

CraftInteraction Universe::predict_craft_interaction(
    CraftId first,
    CraftId second,
    double combined_radius_meters,
    double end_ut_sec,
    std::size_t step_limit
) {
  if (first == second || !std::isfinite(combined_radius_meters) || combined_radius_meters <= 0 ||
      !std::isfinite(end_ut_sec) || end_ut_sec < ut_sec_) {
    throw std::invalid_argument("Invalid craft interaction query");
  }
  if (second < first) std::swap(first, second);
  auto &a = craft_.at(first);
  auto &b = craft_.at(second);
  if ((a.frozen && !a.frozen->last_valid) || (b.frozen && !b.frozen->last_valid)) {
    return {std::numeric_limits<double>::infinity(), false, {}, {}, ut_sec_, false};
  }
  const auto origin = a.published_seed.origin_id;
  const auto start = sample_craft_orbit(a, origin).state;
  const auto other = sample_craft_orbit(b, origin).state;
  const auto offset = other.position - start.position;
  const double distance = offset.length();
  CraftInteraction result{
      distance,
      distance <= combined_radius_meters + BASELINE_MARGIN_METERS,
      time_to_impact(offset, other.velocity - start.velocity, distance, combined_radius_meters),
      std::nullopt,
      ut_sec_,
      end_ut_sec == ut_sec_
  };
  if (result.complete || a.frozen || b.frozen) return result;
  if (a.landed && b.landed) {
    result.time_to_impact_sec.reset();
    result.searched_through_ut_sec = end_ut_sec;
    result.complete = true;
    return result;
  }
  if (a.landed || b.landed) {
    auto &airborne = a.landed ? b : a;
    const auto &parked = a.landed ? *a.landed : *b.landed;
    const auto frame = landed_frame(parked, ut_sec_);
    if (airborne.craft->seed_revision() != airborne.published_seed_revision) return result;
    const auto &patches = airborne.craft->predict_patches(ut_sec_, end_ut_sec, step_limit).segments;
    const auto prediction =
        predict_atmosphere(a.landed ? second : first, patches, end_ut_sec, step_limit);
    if (prediction->status != AtmosphericPredictionStatus::no_passage) {
      const EncounterInterval target{
          {frame.origin, {}, frame.angular_velocity_rad_per_s}, ut_sec_, end_ut_sec
      };
      search_intervals(
          origins_,
          prediction->encounter_intervals(patches),
          {&target, 1},
          combined_radius_meters,
          end_ut_sec,
          step_limit,
          result
      );
      return result;
    }
    for (const auto &patch : patches.patches) {
      const auto begin_ut_sec = std::max(ut_sec_, patch.begin_ut);
      const auto limit_ut_sec = std::min(end_ut_sec, patch.end_ut);
      if (limit_ut_sec <= begin_ut_sec) continue;
      if (begin_ut_sec > result.searched_through_ut_sec) break;
      const auto approaches = orbit::closest_approaches_to_rotating_point(
          origins_,
          patch.orbit,
          frame.origin,
          frame.angular_velocity_rad_per_s,
          begin_ut_sec,
          limit_ut_sec,
          step_limit
      );
      result.searched_through_ut_sec = approaches.searched_through;
      if (!result.encounter) {
        for (const auto &event : approaches.encounters) {
          const double gap_meters = (event.first.position - event.second.position).length();
          if (gap_meters > combined_radius_meters) continue;
          result.encounter = CraftApproach{event.ut, gap_meters};
          break;
        }
      }
      if (approaches.searched_through < limit_ut_sec) break;
    }
    result.complete = result.searched_through_ut_sec == end_ut_sec && patches.patch_at(end_ut_sec);
    if (!result.encounter && result.searched_through_ut_sec > ut_sec_) {
      const auto ut_sec = result.searched_through_ut_sec;
      if (const auto sample = patches.sample_at(ut_sec, origins_)) {
        const auto parked_state =
            landed_frame(parked, ut_sec).from_local(origins_, {}, sample->native_origin_id);
        const auto gap_meters = (sample->state.position - parked_state.state.position).length();
        if (gap_meters <= combined_radius_meters)
          result.encounter = CraftApproach{ut_sec, gap_meters};
      }
    }
    return result;
  }
  // a failed step may have left an unpublished working orbit
  if (a.craft->seed_revision() != a.published_seed_revision ||
      b.craft->seed_revision() != b.published_seed_revision)
    return result;

  const auto &left = a.craft->predict_patches(ut_sec_, end_ut_sec, step_limit).segments;
  const auto &right = b.craft->predict_patches(ut_sec_, end_ut_sec, step_limit).segments;
  const auto first_prediction = predict_atmosphere(first, left, end_ut_sec, step_limit);
  const auto second_prediction = predict_atmosphere(second, right, end_ut_sec, step_limit);
  if (first_prediction->status != AtmosphericPredictionStatus::no_passage ||
      second_prediction->status != AtmosphericPredictionStatus::no_passage) {
    search_intervals(
        origins_,
        first_prediction->encounter_intervals(left),
        second_prediction->encounter_intervals(right),
        combined_radius_meters,
        end_ut_sec,
        step_limit,
        result
    );
    return result;
  }
  auto &cache = encounters_[{first, second}];
  if (cache.first_revision != a.published_seed_revision ||
      cache.second_revision != b.published_seed_revision ||
      cache.searched_through_ut_sec < ut_sec_) {
    cache = {a.published_seed_revision, b.published_seed_revision, ut_sec_, {}};
  }
  // cache distances, not eligibility, so changing the radius never invalidates the search
  std::erase_if(cache.approaches, [&](const auto &item) { return item.ut_sec <= ut_sec_; });
  if (cache.searched_through_ut_sec < end_ut_sec) {
    extend_approaches(
        origins_,
        left,
        right,
        cache.searched_through_ut_sec,
        end_ut_sec,
        step_limit,
        cache.approaches
    );
  }
  result.searched_through_ut_sec = std::min(cache.searched_through_ut_sec, end_ut_sec);
  result.complete = result.searched_through_ut_sec == end_ut_sec && left.patch_at(end_ut_sec) &&
                    right.patch_at(end_ut_sec);
  for (const auto &item : cache.approaches) {
    if (item.ut_sec > end_ut_sec) break;
    if (item.distance_meters <= combined_radius_meters) {
      result.encounter = item;
      break;
    }
  }

  // a pair can enter the radius before the minimum is in the requested interval
  if (!result.encounter && result.searched_through_ut_sec > ut_sec_) {
    const double ut = result.searched_through_ut_sec;
    const auto one = left.sample_at(ut, origins_);
    const auto two = right.sample_at(ut, origins_);
    if (one && two) {
      const auto shift = origins_.offset(two->native_origin_id, one->native_origin_id, ut);
      const double gap = (two->state.position + shift.position - one->state.position).length();
      if (gap <= combined_radius_meters) result.encounter = CraftApproach{ut, gap};
    }
  }
  return result;
}

} // namespace flop::world
