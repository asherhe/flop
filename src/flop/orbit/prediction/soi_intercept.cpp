#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/prediction/encounter_search.hpp"

namespace flop::orbit {
namespace {

// the reverse triangle inequality bounds separation by the gap between the
// two radial ranges. leave a roundoff margin before rejecting a grazing entry.
bool radial_gap_exceeds(double periapsis, double apoapsis, double radius) {
  return periapsis - apoapsis - radius > detail::ROUNDING_MARGIN * periapsis;
}

struct RadialBounds {
  long double periapsis_lower;
  long double apoapsis_upper;
};

RadialBounds refined_radial_bounds(long double mu, const OrbitState &orbit) {
  const auto [position, velocity] = orbit.state;
  const long double x = position.x;
  const long double y = position.y;
  const long double vx = velocity.x;
  const long double vy = velocity.y;
  const long double r = std::hypot(x, y);
  const long double speed_scale = std::sqrt(mu / r);
  const long double radial_speed = std::fma(x, vx, y * vy) / r / speed_scale;
  const long double transverse_speed = std::fma(x, vy, -y * vx) / r / speed_scale;
  const long double transverse_squared = transverse_speed * transverse_speed;
  const long double alpha = std::fma(-std::fma(vx, vx, vy * vy), r, 2 * mu) / mu;
  const long double eccentricity =
      alpha > 0 ? std::hypot(1 - alpha, std::sqrt(alpha) * radial_speed)
                : std::hypot(transverse_squared - 1, transverse_speed * radial_speed);
  const long double periapsis = r * transverse_squared / (1 + eccentricity);
  constexpr long double error = 32 * std::numeric_limits<long double>::epsilon();
  // Near zero binding energy the reciprocal in the apoapsis amplifies
  // energy error. Bound that denominator from below before rejecting entry.
  const long double apoapsis_upper =
      alpha > error ? r * (1 + eccentricity + error) * (1 + error) / (alpha - error)
                    : std::numeric_limits<long double>::infinity();
  if (!std::isfinite(periapsis)) {
    return {0, std::numeric_limits<long double>::infinity()};
  }
  return {periapsis - error * std::max(r, periapsis), apoapsis_upper};
}

bool near_radial_clearance(double periapsis, double apoapsis, double radius) {
  return std::isfinite(apoapsis) &&
         std::abs(periapsis - apoapsis - radius) <=
             4 * detail::ROUNDING_MARGIN * std::max({periapsis, apoapsis, radius});
}

bool cannot_enter(double mu, const OrbitState &subject, const OrbitState &center, double radius) {
  try {
    const auto subject_bounds = geometry(mu, subject);
    const auto center_bounds = geometry(mu, center);
    if (radial_gap_exceeds(subject_bounds.periapsis, center_bounds.apoapsis, radius) ||
        radial_gap_exceeds(center_bounds.periapsis, subject_bounds.apoapsis, radius)) {
      return true;
    }
    if (near_radial_clearance(subject_bounds.periapsis, center_bounds.apoapsis, radius) ||
        near_radial_clearance(center_bounds.periapsis, subject_bounds.apoapsis, radius)) {
      // A narrow but provably clear radial gap is common to every revolution.
      // Refine the bounds once instead of scanning an entire high-warp interval.
      const auto first = refined_radial_bounds(mu, subject);
      const auto second = refined_radial_bounds(mu, center);
      return first.periapsis_lower - second.apoapsis_upper > radius ||
             second.periapsis_lower - first.apoapsis_upper > radius;
    }
    return false;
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
    const OriginHierarchy &origins,
    const UniversalPropagator &subject,
    OriginId target,
    double begin_ut,
    double end_ut
) {
  const auto &child = origins.origin(target);
  const double mu = origins.origin(child.parent.value()).gravitational_parameter;
  const Sample at_begin{
      begin_ut,
      subject.state_at(begin_ut),
      origins.propagator_about_parent(target).state_at(begin_ut)
  };
  return stays_outside_sphere(mu, at_begin, child.sphere_of_influence_radius, end_ut);
}

SOISearchResult detail::search_child_entry(
    const OriginHierarchy &origins,
    const OrbitState &subject,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> candidate_ut
) {
  detail::validate_interval(begin_ut, end_ut);
  const auto &parent = origins.origin(subject.origin_id);
  const auto &center = origins.origin(target);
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
      &origins.propagator_about_parent(target),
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
    const OriginHierarchy &origins,
    const OrbitState &subject,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  return detail::search_child_entry(origins, subject, target, begin_ut, end_ut, step_limit);
}

} // namespace flop::orbit
