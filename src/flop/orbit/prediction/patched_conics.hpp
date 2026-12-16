#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/state.hpp"

namespace flop::orbit {

// a single conic patch of an orbit. its epoch stays fixed while coasting.
struct OrbitPatch {
  OrbitState orbit;
  double begin_ut;
  double end_ut;

  friend constexpr bool operator==(const OrbitPatch &, const OrbitPatch &) = default;
};

// state on the other end of a predicted SOI transition, at the start of the next orbit
struct SOITransition {
  OriginId from;
  // the epoch is the time of transition, and origin_id names the destination
  OrbitState next_orbit;
};

struct SOITransitionSearchResult {
  std::optional<SOITransition> transition;
  // furthest UT searched in common by the eligible entry and escape queries
  double searched_through;
};

struct ForecastSample {
  OriginId native_origin_id;
  StateVectors state;
};

// the first conic patch is the current orbit, followed by each predicted patch in time order
struct OrbitPatchSegments {
  std::vector<OrbitPatch> patches;
  // when the prediction runs out of coverage, the caller can restart at this UT
  double searched_through;
  // false when a transition cycle or the transition limit leaves the final UT unresolved
  bool endpoint_resolved{true};

  friend bool operator==(const OrbitPatchSegments &, const OrbitPatchSegments &) = default;

  // at a transition UT use the last patch reached at that time.
  // the final patch includes its end UT if the endpoint is resolved.
  [[nodiscard]] const OrbitPatch *patch_at(double ut) const;

  // sample existing coverage in the selected patch¡¯s native frame
  [[nodiscard]] std::optional<ForecastSample> sample_at(
      double ut_sec, const OriginHierarchy &origins
  ) const;
};

// versioned coverage published by a forecast owner
struct OrbitForecast {
  OrbitPatchSegments segments{{}, 0, false};
  std::uint64_t forecast_revision{};
  std::optional<std::uint64_t> source_seed_revision;
};

// check the current frame's escape and each child SOI intercept. the earliest
// crossing wins once the other searches have reached its UT. when crossings tie,
// use the lowest destination origin id. the step limit applies to each SOI search.
// a singleton interval checks only for an immediate crossing.
[[nodiscard]] SOITransitionSearchResult next_soi_transition(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// calculate future trajectory patches from the given time along the starting patch.
// a search or transition limit can stop the prediction before end_ut.
// an interval with begin_ut == end_ut resolves transitions at that UT alone.
[[nodiscard]] OrbitPatchSegments build_patches(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// Retry an inconclusive live interval once with a larger per-search evaluation budget.
inline constexpr std::size_t STEP_RETRY_SEARCH_LIMIT = 4 * DEFAULT_ENCOUNTER_STEP_LIMIT;
[[nodiscard]] OrbitPatchSegments build_step_patches(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    double begin_ut,
    double end_ut,
    std::size_t initial_limit = DEFAULT_ENCOUNTER_STEP_LIMIT,
    std::size_t retry_limit = STEP_RETRY_SEARCH_LIMIT
);

// Integrate a finite state only when the whole interval is certified inside its current SOI.
[[nodiscard]] std::optional<OrbitState> numerical_coast(
    const OriginHierarchy &origins, const OrbitState &start, double end_ut
);

// extend a nonempty, resolved prefix from build_patches using the same catalog.
// return whether published coverage or patches changed; an unresolved end stays unavailable.
[[nodiscard]] bool extend_patches(
    const OriginHierarchy &origins,
    OrbitPatchSegments &prefix,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

} // namespace flop::orbit
