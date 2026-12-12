#include "flop/orbit/prediction/encounter.hpp"

#include <stdexcept>

#include "flop/orbit/prediction/encounter_search.hpp"
#include "flop/orbit/ref_frame.hpp"

namespace flop::orbit {

EncounterSearchResult closest_approaches(
    const RefFrameManager &frames,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  if (first.frame_id != second.frame_id) {
    throw std::invalid_argument("Encounter orbits must share a reference frame");
  }
  const double mu = frames.frame(first.frame_id).gravitational_parameter;
  const UniversalPropagator first_propagator(mu, first);
  const UniversalPropagator second_propagator(mu, second);
  const detail::Search search(mu, first_propagator, &second_propagator, first, &second);
  EncounterSearchResult result{{}, begin_ut};
  auto previous = search.at(begin_ut);
  if (search.fixed_separation()) {
    return {{}, end_ut};
  }

  // Use (begin, end] so a minimum exactly on a shared boundary belongs to
  // the preceding query. A certified increasing range rate classifies it
  // even when the only sample available at that endpoint has zero rate.
  auto visit =
      [&](const detail::Sample &left, const detail::Sample &right, detail::RangeRate trend) {
        if (trend == detail::RangeRate::increasing && left.rate() < 0 && right.rate() >= 0) {
          const auto approach = detail::stable_crossing(
              search,
              left,
              right,
              [](const detail::Sample &point) { return point.rate(); },
              [&](const detail::Sample &lower, const detail::Sample &upper) {
                return search.range_rate(lower, upper) == detail::RangeRate::increasing;
              }
          );
          if (approach.ut > begin_ut && approach.ut <= right.ut) {
            result.encounters.push_back({approach.ut, approach.first, approach.second});
          }
        }
        return true;
      };
  for (std::size_t step = 0; step < step_limit && previous.ut < end_ut; ++step) {
    const auto next = search.next(previous, end_ut);
    std::size_t remaining = detail::SPAN_REFINEMENT_LIMIT;
    if (!detail::visit_spans(
            search, previous, next, {}, remaining, result.searched_through, visit
        )) {
      break;
    }
    previous = next;
  }
  return result;
}

} // namespace flop::orbit
