#include "flop/orbit/prediction/encounter.hpp"

#include <optional>
#include <stdexcept>

#include "flop/orbit/prediction/encounter_search.hpp"
#include "flop/orbit/ref_frame.hpp"

namespace flop::orbit {

namespace {

EncounterSearchResult search_approaches(
    const detail::Search &search,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> approaching_ut
) {
  EncounterSearchResult result{{}, begin_ut};
  detail::Sample previous = search.at(begin_ut);
  std::optional<detail::Sample> approaching;
  const double initial_rate = previous.resolved_rate();
  if (initial_rate < 0) {
    approaching = previous;
  } else if (initial_rate == 0 && approaching_ut && *approaching_ut < begin_ut) {
    approaching = search.at(*approaching_ut);
  }
  // search for brackets where extrema exist. confirm a change from
  // approaching to receding across samples whose signs are resolved.
  for (std::size_t step = 0; step < step_limit && previous.ut < end_ut; ++step) {
    const detail::Sample next = search.next(previous, end_ut);
    const double rate = next.resolved_rate();
    if (rate < 0) {
      approaching = next;
    } else if (rate > 0 && approaching) {
      // we've bracketed a local minimum of distance. refine its time and
      // retain the states of both orbits at that encounter.
      const detail::Sample approach =
          detail::crossing(search, *approaching, next, [](const detail::Sample &point) {
            return point.rate();
          });
      result.encounters.push_back({approach.ut, approach.first, approach.second});
      approaching.reset();
    }
    previous = next;
  }
  result.searched_through = previous.ut;
  if (approaching) result.approaching_ut = approaching->ut;
  return result;
}

std::vector<detail::FrameMotion> relative_frame_motions(
    const RefFrameManager &frames, FrameId subject, FrameId target
) {
  const auto ancestors = [&](FrameId child) {
    std::vector<FrameId> chain;
    for (std::optional frame{child}; frame; frame = frames.frame(*frame).parent)
      chain.push_back(*frame);
    return chain;
  };
  if (subject == target) return {};
  auto from = ancestors(target);
  auto to = ancestors(subject);
  // Remove all common motion before adding terms. This also preserves precision
  // for nearby objects on distant planets.
  while (!from.empty() && !to.empty() && from.back() == to.back()) {
    from.pop_back();
    to.pop_back();
  }
  std::vector<detail::FrameMotion> motions;
  motions.reserve(from.size() + to.size());
  const auto append = [&](const auto &chain, double sign) {
    for (const auto child : chain) {
      const auto parent = frames.frame(child).parent.value();
      motions.push_back(
          {frames.propagator_about_parent(child),
           frames.frame(parent).gravitational_parameter,
           sign}
      );
    }
  };
  append(from, 1);
  append(to, -1);
  return motions;
}

} // namespace

EncounterSearchResult closest_approaches(
    const RefFrameManager &frames,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  if (first.frame_id != second.frame_id) {
    throw std::invalid_argument("Encounter orbits must share a reference frame");
  }
  return closest_approaches_across_frames(frames, first, second, begin_ut, end_ut, step_limit);
}

EncounterSearchResult closest_approaches_across_frames(
    const RefFrameManager &frames,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> approaching_ut
) {
  detail::validate_interval(begin_ut, end_ut);
  const double mu = frames.frame(first.frame_id).gravitational_parameter;
  const double second_mu = frames.frame(second.frame_id).gravitational_parameter;
  const UniversalPropagator first_propagator(mu, first);
  const UniversalPropagator second_propagator(second_mu, second);
  const auto motions = relative_frame_motions(frames, first.frame_id, second.frame_id);
  const detail::Search search(mu, first_propagator, &second_propagator, second_mu, motions);
  return search_approaches(search, begin_ut, end_ut, step_limit, approaching_ut);
}

EncounterSearchResult closest_approaches_to_body(
    const RefFrameManager &frames,
    const OrbitState &first,
    FrameId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> approaching_ut
) {
  detail::validate_interval(begin_ut, end_ut);
  const double mu = frames.frame(first.frame_id).gravitational_parameter;
  const UniversalPropagator propagator(mu, first);
  const auto motions = relative_frame_motions(frames, first.frame_id, target);
  const detail::Search search(mu, propagator, nullptr, {}, motions);
  return search_approaches(search, begin_ut, end_ut, step_limit, approaching_ut);
}

} // namespace flop::orbit
