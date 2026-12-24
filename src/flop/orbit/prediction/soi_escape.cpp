#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/prediction/encounter_search.hpp"
#include "flop/orbit/scale.hpp"

namespace flop::orbit {
namespace {

// get elapsed time from the universal anomaly using the universal kepler
// equation. in dimensional units the result is divided by sqrt(mu). here chi
// and the conic are normalized, so the caller converts the elapsed time back.
// use the series near alpha = 0 to preserve the small cubic term.
double time_from_periapsis(double chi, double periapsis, double eccentricity, double alpha) {
  const double root_alpha = std::sqrt(std::abs(alpha));
  const double anomaly = root_alpha * chi;
  double chi_cubed_s;
  if (std::abs(anomaly) < 0.1) {
    const double z = std::copysign(anomaly * anomaly, alpha);
    chi_cubed_s = chi * chi * chi * (1.0 / 6 - z * (1.0 / 120 - z * (1.0 / 5040 - z / 362880)));
  } else {
    const double residual = alpha > 0 ? anomaly - std::sin(anomaly) : std::sinh(anomaly) - anomaly;
    chi_cubed_s = residual / (root_alpha * std::abs(alpha));
  }
  return periapsis * chi + eccentricity * chi_cubed_s;
}

// Round toward the outbound side of the crossing in representable UT.
double outward_ut(long double ut) {
  const double rounded = static_cast<double>(ut);
  return rounded < ut ? std::nextafter(rounded, std::numeric_limits<double>::infinity()) : rounded;
}

// Close to apoapsis, a rounded propagated radius cannot distinguish an
// outbound crossing from a touch. Resolve the boundary and the orbital clock
// from the original seed in extended precision, independent of the query start.
SOISearchResult escape_near_apoapsis(
    long double mu, const OrbitState &seed, long double radius, double begin_ut, double end_ut
) {
  const auto [position, velocity] = seed.state;
  const long double x = position.x;
  const long double y = position.y;
  const long double vx = velocity.x;
  const long double vy = velocity.y;
  const long double r0 = std::hypot(x, y);
  const long double speed_squared = std::fma(vx, vx, vy * vy);
  const long double velocity_scale = r0 / mu;
  const long double alpha = std::fma(-speed_squared, r0, 2 * mu) / mu;
  if (!(alpha > 0)) {
    return {std::nullopt, begin_ut};
  }

  const long double sine_component =
      std::fma(x, vx, y * vy) / r0 * std::sqrt(alpha * velocity_scale);
  const long double cosine_component = 1 - alpha;
  const long double eccentricity = std::hypot(cosine_component, sine_component);
  const long double target = radius / r0;
  // In units of the semimajor axis, the gap is 1 + e - R/a. Form the
  // residual directly so a tiny positive gap survives the subtraction.
  const long double gap = std::fma(-alpha, target, 1 + eccentricity);
  const long double error =
      8 * std::numeric_limits<long double>::epsilon() * std::max({1.L, eccentricity, target});
  if (!std::isfinite(gap) || !std::isfinite(error)) {
    return {std::nullopt, begin_ut};
  }
  if (gap < -error || gap == 0) {
    return {std::nullopt, end_ut};
  }
  if (gap <= error || gap >= 2 * eccentricity) {
    return {std::nullopt, begin_ut};
  }

  // Use the angular distance back from apoapsis. Directly inverting cos(E)
  // would round a sufficiently shallow intersection back to the apsis.
  constexpr long double pi = std::numbers::pi_v<long double>;
  const long double delta = 2 * std::asin(std::sqrt(gap / (2 * eccentricity)));
  const long double mean_at_seed = std::atan2(sine_component, cosine_component) - sine_component;
  const long double axis = r0 / alpha;
  const long double seconds_per_radian = axis * std::sqrt(axis / mu);
  const long double period = 2 * pi * seconds_per_radian;
  const long double first_apoapsis = (pi - mean_at_seed) * seconds_per_radian;
  const long double lead = (delta + eccentricity * std::sin(delta)) * seconds_per_radian;
  const long double first_exit = first_apoapsis - lead;
  const long double begin_since_seed = static_cast<long double>(begin_ut) - seed.epoch;
  const long double turns = std::floor((begin_since_seed - first_exit) / period);
  if (!std::isfinite(turns) || !(turns + 1 > turns)) {
    return {std::nullopt, begin_ut};
  }

  const long double last_apoapsis = seed.epoch + std::fma(turns, period, first_apoapsis);
  const double last_exit = outward_ut(seed.epoch + std::fma(turns, period, first_exit));
  if (last_exit <= begin_ut && begin_ut < last_apoapsis) {
    return {begin_ut, begin_ut};
  }
  const long double next_turn = last_exit > begin_ut ? turns : turns + 1;
  const long double next_exit = seed.epoch + std::fma(next_turn, period, first_exit);
  if (next_exit > end_ut) {
    return {std::nullopt, end_ut};
  }

  const double candidate = outward_ut(next_exit);
  const long double next_apoapsis = seed.epoch + std::fma(next_turn, period, first_apoapsis);
  if (!(candidate > begin_ut && candidate <= end_ut && candidate < next_apoapsis)) {
    // The UT lattice may skip the entire shallow outbound passage.
    return {std::nullopt, begin_ut};
  }
  return {candidate, candidate};
}

std::optional<SOISearchResult> bracket_escape_time(
    const detail::Search &search, double estimate, double radius, double begin_ut, double end_ut
) {
  // Continuation can shift an angle-based estimate by a few representable
  // times. Refine the ordinary escape from the same aligned bracket.
  const auto crossing = detail::aligned_crossing(
      search,
      estimate,
      [=](const detail::Sample &sample) { return sample.separation() - radius; },
      [&](const detail::Sample &lower, const detail::Sample &upper) {
        return detail::moves_through(search, lower, upper, 1);
      }
  );
  if (crossing && crossing->ut > begin_ut) {
    return crossing->ut <= end_ut ? SOISearchResult{crossing->ut, crossing->ut}
                                  : SOISearchResult{std::nullopt, end_ut};
  }
  return std::nullopt;
}

// an empty outer result requests the sampled fallback
std::optional<SOISearchResult> analytic_escape(
    double mu,
    const detail::Search &search,
    const OrbitState &seed,
    const detail::Sample &start,
    double radius,
    double end_ut
) {
  const auto [position, velocity] = start.first;
  const double start_radius = position.length();
  const double start_rate = start.rate();
  // normalize by the initial radius and local circular speed before computing
  // the conic. outbound and inbound passages have opposite times from periapsis.
  const double speed_scale = detail::circular_speed(mu, start_radius);
  const Vec2d radial = position / start_radius;
  const Vec2d scaled_velocity = velocity / speed_scale;
  const double radial_speed = radial.dot(scaled_velocity);
  const double transverse_speed = radial.cross(scaled_velocity);
  const double transverse_squared = transverse_speed * transverse_speed;
  const double alpha = 2 - detail::relative_speed_squared(velocity, start_radius, mu);
  const double root_alpha = std::sqrt(std::abs(alpha));
  const double eccentricity =
      alpha > 0 ? std::hypot(1 - alpha, root_alpha * radial_speed)
                : std::hypot(transverse_squared - 1, transverse_speed * radial_speed);
  const double periapsis = alpha > 0 && eccentricity < 0.5
                               ? (1 - eccentricity) / alpha
                               : transverse_squared / (1 + eccentricity);
  const double target = radius / start_radius;
  const double apoapsis =
      alpha > 0 ? (1 + eccentricity) / alpha : std::numeric_limits<double>::infinity();
  if (alpha > 0 && std::isfinite(target) && target >= 1 / alpha &&
      std::abs(std::fma(-alpha, target, 1 + eccentricity)) <=
          4 * detail::ROUNDING_MARGIN * std::max(1., target)) {
    return escape_near_apoapsis(mu, seed, radius, start.ut, end_ut);
  }
  if (start_radius >= radius && start_rate > 0) {
    return SOISearchResult{start.ut, start.ut};
  }
  if (start.ut == end_ut) {
    return SOISearchResult{std::nullopt, end_ut};
  }
  // check whether the orbit will cross the SOI. touching it at an apsis
  // does not take the orbit across the boundary.
  if (target <= periapsis || target >= apoapsis) {
    return SOISearchResult{std::nullopt, end_ut};
  }
  if (eccentricity <= detail::ROUNDING_MARGIN || !std::isfinite(target)) {
    return std::nullopt;
  }

  // determine the anomaly at the SOI intersection. invert the radius
  // r = q + e chi^2 C(alpha chi^2) to get the outbound universal anomaly.
  // at the starting radius use the radial velocity to retain precision near periapsis.
  double start_chi;
  double exit_chi;
  if (alpha > 0) {
    // keep the starting eccentric anomaly in [-pi, pi] and the outbound one
    // in [0, pi], so the two sides of apoapsis can be distinguished
    start_chi = std::atan2(root_alpha * radial_speed, 1 - alpha) / root_alpha;
    exit_chi =
        2 * std::atan2(std::sqrt(target - periapsis), std::sqrt(apoapsis - target)) / root_alpha;
  } else {
    const double half_parabolic_chi = std::sqrt((target - periapsis) / (2 * eccentricity));
    if (alpha < 0) {
      start_chi = std::asinh(root_alpha * (radial_speed / eccentricity)) / root_alpha;
      exit_chi = 2 * std::asinh(root_alpha * half_parabolic_chi) / root_alpha;
    } else {
      start_chi = radial_speed / eccentricity;
      exit_chi = 2 * half_parabolic_chi;
    }
  }
  const double start_phase = time_from_periapsis(start_chi, periapsis, eccentricity, alpha);
  const double exit_phase = time_from_periapsis(exit_chi, periapsis, eccentricity, alpha);
  double elapsed = exit_phase - start_phase;
  if (elapsed <= 0 && alpha > 0) {
    if (start_radius < radius) {
      // the outbound crossing is still ahead. nearly equal phases can cancel
      // when the subject starts just inside the boundary.
      return std::nullopt;
    }
    // the outbound intersection is on the next period if it has already passed
    elapsed += 2 * std::numbers::pi / (alpha * std::sqrt(alpha));
  }
  elapsed = detail::multiply_divide(elapsed, start_radius, speed_scale);
  double candidate = start.ut + elapsed;
  if (!(elapsed > 0) || !std::isfinite(candidate)) {
    return std::nullopt;
  }

  const double time_margin =
      detail::ROUNDING_MARGIN * std::max(std::abs(candidate), std::abs(elapsed));
  if (candidate - end_ut > time_margin) {
    return SOISearchResult{std::nullopt, end_ut};
  }
  const double estimate = candidate;
  candidate = std::clamp(candidate, std::nextafter(start.ut, end_ut), end_ut);
  // verify this is the outbound passage. correct small residuals in time while
  // keeping the reported sample on the post-crossing side of the boundary.
  for (int refinement = 0; refinement < 4; ++refinement) {
    const auto state = search.at(candidate).first;
    const double distance = state.position.length();
    const double outward_speed = (state.position / distance).dot(state.velocity);
    if (!(outward_speed > 0)) {
      break;
    }
    const double residual = distance - radius;
    if (residual >= 0) {
      const double previous_ut = std::nextafter(candidate, start.ut);
      // at large UT the radius can jump across the boundary between adjacent times
      if (residual <= detail::ROUNDING_MARGIN * radius ||
          (residual <=
               outward_speed * (candidate - previous_ut) + detail::ROUNDING_MARGIN * radius &&
           search.at(previous_ut).separation() < radius)) {
        return bracket_escape_time(search, candidate, radius, start.ut, end_ut)
            .value_or(SOISearchResult{candidate, candidate});
      }
    }
    const double corrected = candidate - residual / outward_speed;
    const double next = std::clamp(
        corrected == candidate ? std::nextafter(candidate, residual < 0 ? end_ut : start.ut)
                               : corrected,
        std::nextafter(start.ut, end_ut),
        end_ut
    );
    if (next == candidate) {
      break;
    }
    candidate = next;
  }
  // Near a representable crossing the rounded radius can alternate across
  // the boundary, so local corrections may never land on the outbound side.
  // Try the certified outward bracket around the original conic estimate
  // before handing off to the sampled scan.
  return bracket_escape_time(search, estimate, radius, start.ut, end_ut);
}

} // namespace

SOISearchResult first_soi_escape(
    const OriginHierarchy &origins,
    const OrbitState &subject,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  const auto &center = origins.origin(subject.origin_id);
  if (!center.parent) {
    detail::validate_interval(begin_ut, end_ut);
    return {std::nullopt, end_ut};
  }
  return first_radius_exit(
      center.gravitational_parameter,
      subject,
      center.sphere_of_influence_radius,
      begin_ut,
      end_ut,
      step_limit
  );
}

SOISearchResult first_radius_entry(
    double mu,
    const OrbitState &subject,
    double radius_meters,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  if (!(radius_meters > 0) || !std::isfinite(radius_meters))
    throw std::invalid_argument("Invalid entry radius");
  const UniversalPropagator propagator(mu, subject);
  const detail::Search search(mu, propagator, nullptr, subject);
  return detail::search_sphere_crossing(
      search, search.at(begin_ut), radius_meters, -1, end_ut, step_limit
  );
}

SOISearchResult first_radius_exit(
    double mu,
    const OrbitState &subject,
    double radius_meters,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  if (!(radius_meters > 0) || !std::isfinite(radius_meters)) {
    throw std::invalid_argument("Invalid exit radius");
  }
  const UniversalPropagator propagator(mu, subject);
  const detail::Search search(mu, propagator, nullptr, subject);
  const detail::Sample start = search.at(begin_ut);
  if (const auto result = analytic_escape(mu, search, subject, start, radius_meters, end_ut)) {
    return *result;
  }
  return detail::search_sphere_crossing(search, start, radius_meters, 1, end_ut, step_limit);
}

} // namespace flop::orbit
