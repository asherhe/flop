#include "flop/orbit/prediction/patched_conics.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <span>
#include <stdexcept>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter_search.hpp"

namespace flop::orbit {
namespace {

constexpr std::size_t TRANSITION_LIMIT = 1024;

struct Candidate {
  double ut;
  OriginId destination;
};

} // namespace

const OrbitPatch *OrbitPatchSegments::patch_at(double ut) const {
  if (!std::isfinite(ut) || patches.empty() || ut > searched_through ||
      (ut == searched_through && !endpoint_resolved)) {
    return nullptr;
  }
  const auto next = std::ranges::upper_bound(patches, ut, {}, &OrbitPatch::begin_ut);
  if (next == patches.begin()) {
    return nullptr;
  }
  const auto &patch = *std::prev(next);
  return ut <= patch.end_ut ? &patch : nullptr;
}

std::optional<ForecastSample> OrbitPatchSegments::sample_at(
    double ut_sec, const OriginHierarchy &origins
) const {
  if (!std::isfinite(ut_sec)) {
    throw std::invalid_argument("Invalid forecast sample time");
  }
  const auto *patch = patch_at(ut_sec);
  if (patch == nullptr) {
    return std::nullopt;
  }

  const OriginId native_origin_id = patch->orbit.origin_id;
  const auto &native_frame = origins.origin(native_origin_id);
  const auto state =
      UniversalPropagator(native_frame.gravitational_parameter, patch->orbit).state_at(ut_sec);
  return ForecastSample{native_origin_id, state};
}

SOITransitionSearchResult next_soi_transition(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  const auto &center = origins.origin(orbit.origin_id);
  const UniversalPropagator propagator(center.gravitational_parameter, orbit);
  std::optional<Candidate> candidate;
  double searched_through = end_ut;
  const auto consider = [&](const SOISearchResult &search, OriginId destination) {
    searched_through = std::min(searched_through, search.searched_through);
    // keep track of the most imminent transition
    if (search.crossing_ut &&
        (!candidate || *search.crossing_ut < candidate->ut ||
         (*search.crossing_ut == candidate->ut && destination < candidate->destination))) {
      candidate = Candidate{*search.crossing_ut, destination};
    }
  };

  double escape_coverage = end_ut;
  if (center.parent) {
    const auto escape = first_soi_escape(origins, orbit, begin_ut, end_ut, step_limit);
    escape_coverage = escape.searched_through;
    consider(escape, *center.parent);
  }

  struct IncompleteChild {
    OriginId origin_id;
    double covered;
  };
  std::vector<IncompleteChild> incomplete;
  for (const auto &child : origins.origins()) {
    if (child.parent != center.id) {
      continue;
    }
    const double useful_through = candidate ? candidate->ut : end_ut;
    const auto result = detail::search_child_entry(
        origins, orbit, child.id, begin_ut, end_ut, step_limit, useful_through
    );
    if (!result.crossing_ut && result.searched_through < useful_through) {
      incomplete.push_back({child.id, result.searched_through});
    }
    consider(result, child.id);
  }

  if (candidate && candidate->ut > searched_through) {
    // A child searched before we knew the candidate may also be ruled out
    // by the reach bound. Give it the same opportunity in either order.
    searched_through = std::min(candidate->ut, escape_coverage);
    for (const auto &child : incomplete) {
      if (child.covered < searched_through &&
          !detail::child_stays_outside_soi(
              origins, propagator, child.origin_id, begin_ut, candidate->ut
          )) {
        searched_through = child.covered;
      }
    }
  }

  // another search's coverage can expire before the first predicted transition
  if (!candidate || candidate->ut > searched_through) {
    return {std::nullopt, searched_through};
  }

  const auto state = propagator.state_at(candidate->ut);
  // use the body's state at the very same time as the capture or escape.
  // subtract it on capture and add it on escape through the frame offset.
  const auto offset = origins.offset(center.id, candidate->destination, candidate->ut);
  const StateVectors next_state{state.position + offset.position, state.velocity + offset.velocity};
  const double radius = next_state.position.length();
  if (!(radius > 0) || !std::isfinite(radius) || !is_finite(next_state.velocity)) {
    throw std::domain_error("SOI transition reached a singular or unrepresentable state");
  }
  return {
      SOITransition{center.id, {candidate->ut, next_state, candidate->destination}},
      candidate->ut,
  };
}

namespace {

void search_patches(
    const OriginHierarchy &origins,
    OrbitPatchSegments &prediction,
    double end_ut,
    std::size_t step_limit,
    std::span<const OrbitPatch> earlier_at_start = {}
) {
  // current time as we step through patches
  const double start_ut = prediction.searched_through;
  double ut = start_ut;
  std::size_t chain_begin = 0;
  for (std::size_t count = 0; count < TRANSITION_LIMIT; ++count) {
    const auto result =
        next_soi_transition(origins, prediction.patches.back().orbit, ut, end_ut, step_limit);
    prediction.patches.back().end_ut = result.searched_through;
    prediction.searched_through = result.searched_through;
    if (!result.transition) {
      return;
    }
    if (result.searched_through != ut) {
      chain_begin = prediction.patches.size() - 1;
    }
    const auto &next_orbit = result.transition->next_orbit;
    const auto chain = std::span<const OrbitPatch>(prediction.patches).subspan(chain_begin);
    // follow every transition at this UT until the craft settles in a frame or repeats one
    const auto repeats_frame = [&](const OrbitPatch &patch) {
      return patch.orbit.origin_id == next_orbit.origin_id;
    };
    if (std::ranges::any_of(chain, repeats_frame) ||
        (result.searched_through == start_ut &&
         std::ranges::any_of(earlier_at_start, repeats_frame))) {
      prediction.endpoint_resolved = false;
      return;
    }

    // advance to the next patch at the transition time
    ut = result.searched_through;
    prediction.patches.push_back({next_orbit, ut, ut});
  }
  prediction.endpoint_resolved = false;
}

} // namespace

OrbitPatchSegments build_patches(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  OrbitPatchSegments prediction{{{orbit, begin_ut, begin_ut}}, begin_ut};
  search_patches(origins, prediction, end_ut, step_limit);
  return prediction;
}

OrbitPatchSegments build_step_patches(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t initial_limit,
    std::size_t retry_limit
) {
  auto coverage = build_patches(origins, orbit, begin_ut, end_ut, initial_limit);
  if (coverage.patch_at(end_ut) || retry_limit <= initial_limit) return coverage;
  if (!coverage.endpoint_resolved) {
    // A suffix cannot repair an unresolved transition at its own starting time.
    return build_patches(origins, orbit, begin_ut, end_ut, retry_limit);
  }
  (void)extend_patches(origins, coverage, end_ut, retry_limit);
  return coverage;
}

bool extend_patches(
    const OriginHierarchy &origins,
    OrbitPatchSegments &prefix,
    double end_ut,
    std::size_t step_limit
) {
  if (!std::isfinite(end_ut)) {
    throw std::invalid_argument("Invalid forecast end time");
  }
  const double resume_ut = prefix.searched_through;
  if (prefix.patches.empty() || !prefix.endpoint_resolved || end_ut <= resume_ut) {
    return false;
  }

  const auto tail_index = prefix.patches.size() - 1;
  const auto earlier = std::span<const OrbitPatch>(prefix.patches).first(tail_index);
  const auto first = std::ranges::lower_bound(earlier, resume_ut, {}, &OrbitPatch::end_ut);
  OrbitPatchSegments suffix{{{prefix.patches.back().orbit, resume_ut, resume_ut}}, resume_ut};
  // preserve cycle detection when a transition chain straddles the extension boundary
  search_patches(origins, suffix, end_ut, step_limit, {first, earlier.end()});
  if (suffix.searched_through == resume_ut && suffix.endpoint_resolved &&
      suffix.patches.size() == 1) {
    return false;
  }

  // publish only after the search succeeds and any new patch storage is available
  prefix.patches.insert(
      prefix.patches.end(), std::next(suffix.patches.begin()), suffix.patches.end()
  );
  prefix.patches[tail_index].end_ut = suffix.patches.front().end_ut;
  prefix.searched_through = suffix.searched_through;
  prefix.endpoint_resolved = suffix.endpoint_resolved;
  return true;
}

} // namespace flop::orbit
