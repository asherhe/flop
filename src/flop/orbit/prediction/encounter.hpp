#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "flop/orbit/state.hpp"

namespace flop::orbit {

class OriginHierarchy;

// states at a local minimum of separation, in their shared reference frame
struct Encounter {
  // time of the encounter
  double ut;
  // state of the current orbit at the encounter
  StateVectors first;
  // state of the other orbit at the encounter
  StateVectors second;
};

struct EncounterSearchResult {
  std::vector<Encounter> encounters;
  // last time sampled or the end of the requested interval if the search finished
  double searched_through;
};

struct SOISearchResult {
  // time at the SOI edge, where the orbit would be reseeded in the next frame
  std::optional<double> crossing_ut;
  // the crossing, the last time sampled if the budget ran out, or the requested end
  double searched_through;
};

inline constexpr std::size_t DEFAULT_ENCOUNTER_STEP_LIMIT = 250000;

// a conic, a sampled passage in its native frame, or a corotating point
struct EncounterArc {
  OrbitState seed;
  std::span<const OrbitState> samples{};
  std::optional<double> spin_rad_per_s{};

  [[nodiscard]] StateVectors state_at(const OriginHierarchy &origins, double ut_sec) const;
};

[[nodiscard]] EncounterSearchResult search_encounter_arcs(
    const OriginHierarchy &origins,
    EncounterArc first,
    EncounterArc second,
    double begin_ut_sec,
    double end_ut_sec,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// gets a list of encounters with the given orbit over the requested time interval.
// both orbits must name the same frame in frames. propagation uses that frame's gravity.
// minima at a shared boundary belong to the interval ending there.
// the step limit bounds adaptive sampling. bracket refinement is separate.
[[nodiscard]] EncounterSearchResult closest_approaches(
    const OriginHierarchy &origins,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// Propagate each orbit in its own frame and report both states in the
// first orbit's frame. Frame origins are evaluated at each query time.
[[nodiscard]] EncounterSearchResult closest_approaches_in_first_origin(
    const OriginHierarchy &origins,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// the second state rotates at a fixed rate about its own origin
[[nodiscard]] EncounterSearchResult closest_approaches_to_rotating_point(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    const OrbitState &point,
    double spin_rad_per_s,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// Compare the orbit with a body center. Report both states in the orbit's
// frame, including the origin offset and velocity at the encounter time.
[[nodiscard]] EncounterSearchResult closest_approaches_to_origin(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// detects an intercept with a celestial body at the first inward crossing of its SOI.
// the target must be a child of the subject's frame. both orbits use the shared
// parent frame's gravity, and the SOI radius comes from the target frame.
// overlap must exceed the estimated separation roundoff to confirm entry.
// a subject already inside and moving inward at begin_ut reports an immediate crossing.
// a singleton interval only checks for that immediate crossing.
// to express the state in the capturing body's frame, subtract that body's position
// and velocity evaluated at the time of capture.
[[nodiscard]] SOISearchResult first_soi_entry(
    const OriginHierarchy &origins,
    const OrbitState &subject,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// detects escape from the SOI of the current celestial body, centered at the reference
// origin. a subject already outside and moving outward at begin_ut reports an
// immediate crossing. the root frame has no escape crossing.
// a singleton interval only checks for an immediate crossing.
// to express the state in the parent frame, add the current central body's
// position and velocity relative to its parent at the time of escape.
// the step limit applies to the numerical fallback.
[[nodiscard]] SOISearchResult first_soi_escape(
    const OriginHierarchy &origins,
    const OrbitState &subject,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

[[nodiscard]] SOISearchResult first_radius_entry(
    double mu,
    const OrbitState &subject,
    double radius_meters,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

// detect the same outbound crossing at an arbitrary radius about the conic's primary.
[[nodiscard]] SOISearchResult first_radius_exit(
    double mu,
    const OrbitState &subject,
    double radius_meters,
    double begin_ut,
    double end_ut,
    std::size_t step_limit = DEFAULT_ENCOUNTER_STEP_LIMIT
);

} // namespace flop::orbit
