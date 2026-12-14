#include "flop/world/craft_interaction.hpp"

#include <algorithm>
#include <cmath>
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

} // namespace

double interaction_radius_meters(
    const craft::Craft &craft, std::span<const physics::PartColliders> colliders
) {
  const auto parts = craft.parts();
  if (parts.empty() || parts.size() != colliders.size()) {
    throw std::invalid_argument("Interaction bounds require colliders for each installed part");
  }
  const auto center = craft.mass_properties().center_of_mass_meters;
  double radius = 0;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const auto &part = parts[i];
    const auto offset = part.position_meters - center;
    if (colliders[i].polygons.empty()) throw std::invalid_argument("Missing part colliders");
    for (const auto &polygon : colliders[i].polygons) {
      if (polygon.size() < 3) throw std::invalid_argument("Invalid collider polygon");
      for (const auto vertex : polygon) {
        const double distance = (offset + vertex.rotate(part.angle_rad)).length();
        if (!std::isfinite(distance)) throw std::invalid_argument("Invalid collider vertex");
        radius = std::max(radius, distance);
      }
    }
  }
  return radius;
}

std::optional<double> Universe::craft_interaction_radius_meters(CraftId id) const {
  const auto &entry = craft_.at(id);
  if (entry.colliders.empty()) return {};
  return interaction_radius_meters(*entry.craft, entry.colliders);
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
  if (result.complete) return result;
  // a failed step may have left an unpublished working orbit
  if (a.craft->seed_revision() != a.published_seed_revision ||
      b.craft->seed_revision() != b.published_seed_revision)
    return result;

  const auto &left = a.craft->predict_patches(ut_sec_, end_ut_sec, step_limit).segments;
  const auto &right = b.craft->predict_patches(ut_sec_, end_ut_sec, step_limit).segments;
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
