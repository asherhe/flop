#include <stdexcept>

#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/prediction/encounter_search.hpp"
#include "flop/orbit/ref_frame.hpp"

namespace flop::orbit {
namespace {

// the reverse triangle inequality bounds separation by the gap between the
// two radial ranges. leave a roundoff margin before rejecting a grazing entry.
bool radial_gap_exceeds(double periapsis, double apoapsis, double radius) {
  return periapsis - apoapsis - radius > detail::ROUNDING_MARGIN * periapsis;
}

bool cannot_enter(double mu, const OrbitState &subject, const OrbitState &center, double radius) {
  try {
    const auto subject_bounds = geometry(mu, subject);
    const auto center_bounds = geometry(mu, center);
    return radial_gap_exceeds(subject_bounds.periapsis, center_bounds.apoapsis, radius) ||
           radial_gap_exceeds(center_bounds.periapsis, subject_bounds.apoapsis, radius);
  } catch (const std::domain_error &) {
    // propagation can still work when a dimensional geometry result overflows
    return false;
  }
}

bool stays_outside_sphere(double mu, const detail::Sample &start, double radius, double end_ut) {
  const double duration = end_ut - start.ut;
  const auto first = detail::acceleration_bounds(start.first, mu, duration);
  const auto second = detail::acceleration_bounds(start.second, mu, duration);
  if (!first || !second) {
    return false;
  }
  const double speed = (start.first.velocity - start.second.velocity).length();
  const double acceleration = first->max_acceleration + second->max_acceleration;
  const double displacement = duration * (speed + 0.5 * acceleration * duration);

  // Both positions stay in the balls used to derive the acceleration bounds.
  const double error = 2 * start.separation_error(radius);
  return start.separation() - radius > displacement + error;
}

} // namespace

bool detail::child_stays_outside_soi(
    const RefFrameManager &frames,
    const UniversalPropagator &subject,
    FrameId target,
    double begin_ut,
    double end_ut
) {
  const auto &child = frames.frame(target);
  const double mu = frames.frame(child.parent.value()).gravitational_parameter;
  const Sample at_begin{
      begin_ut,
      subject.state_at(begin_ut),
      frames.propagator_about_parent(target).state_at(begin_ut)
  };
  return stays_outside_sphere(mu, at_begin, child.sphere_of_influence_radius, end_ut);
}

SOISearchResult detail::search_child_entry(
    const RefFrameManager &frames,
    const OrbitState &subject,
    FrameId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> candidate_ut
) {
  detail::validate_interval(begin_ut, end_ut);
  const auto &parent = frames.frame(subject.frame_id);
  const auto &center = frames.frame(target);
  if (center.parent != parent.id) {
    throw std::invalid_argument("SOI intercept target must be a child of the subject's frame");
  }
  const double mu = parent.gravitational_parameter;
  const double radius = center.sphere_of_influence_radius;
  const UniversalPropagator first(mu, subject);
  if (cannot_enter(mu, subject, center.orbit_about_parent.value(), radius)) {
    return {std::nullopt, end_ut};
  }
  const detail::Search search(
      mu,
      first,
      &frames.propagator_about_parent(target),
      subject,
      &center.orbit_about_parent.value()
  );
  const auto start = search.at(begin_ut);
  if (candidate_ut && *candidate_ut < end_ut &&
      stays_outside_sphere(mu, start, radius, *candidate_ut)) {
    return {std::nullopt, *candidate_ut};
  }
  return detail::search_sphere_crossing(search, start, radius, -1, end_ut, step_limit);
}

SOISearchResult first_soi_entry(
    const RefFrameManager &frames,
    const OrbitState &subject,
    FrameId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  return detail::search_child_entry(frames, subject, target, begin_ut, end_ut, step_limit);
}

} // namespace flop::orbit
