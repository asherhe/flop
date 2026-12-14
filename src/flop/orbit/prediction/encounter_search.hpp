#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/orbit/scale.hpp"

namespace flop::orbit::detail {

inline constexpr double ROUNDING_MARGIN = 32 * std::numeric_limits<double>::epsilon();

inline void validate_interval(double begin_ut, double end_ut) {
  if (!std::isfinite(begin_ut) || !std::isfinite(end_ut) || begin_ut > end_ut) {
    throw std::invalid_argument("Invalid encounter search interval");
  }
}

// Each child search still uses the requested horizon unless a conservative
// reach bound can exclude entry through an already known transition.
[[nodiscard]] SOISearchResult search_child_entry(
    const OriginHierarchy &origins,
    const OrbitState &subject,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit,
    std::optional<double> candidate_ut = std::nullopt
);

[[nodiscard]] bool child_stays_outside_soi(
    const OriginHierarchy &origins,
    const UniversalPropagator &subject,
    OriginId target,
    double begin_ut,
    double end_ut
);

inline double max_component(Vec2d vector) {
  return std::max(std::abs(vector.x), std::abs(vector.y));
}

// the squared distance between two orbits is
//   d^2 = |p1 - p2|^2
// the derivative of this is
//   (d^2)' = 2 (p1 - p2) dot (v1 - v2)
// we remove the coefficient of 2 because we only need the sign.
// scale both vectors to keep the sign even when the dimensional product overflows.
inline double range_rate_sign(Vec2d displacement, Vec2d velocity) {
  if (!is_finite(displacement) || !is_finite(velocity)) {
    throw std::domain_error("Relative encounter state exceeds the representable domain");
  }
  const double distance_scale = max_component(displacement);
  const double speed_scale = max_component(velocity);
  if (distance_scale == 0 || speed_scale == 0) {
    return 0;
  }
  return (displacement / distance_scale).dot(velocity / speed_scale);
}

inline double local_time_scale(const StateVectors &state, double mu) {
  const double radius = state.position.length();
  const double speed = state.velocity.length();
  const double circular_speed = detail::circular_speed(mu, radius);
  const double larger = std::max(speed, circular_speed);
  const double smaller = std::min(speed, circular_speed);
  if (!(radius > 0) || !std::isfinite(radius) || !(larger > 0) || !std::isfinite(larger)) {
    throw std::domain_error("Encounter time scale exceeds the representable domain");
  }
  return multiply_divide(radius, 1 / (8 * (1 + smaller / larger)), larger);
}

struct Sample {
  double ut;
  StateVectors first;
  StateVectors second;

  // distance between the two orbits at the sample time
  [[nodiscard]] double separation() const { return (first.position - second.position).length(); }
  [[nodiscard]] double rate() const {
    return range_rate_sign(first.position - second.position, first.velocity - second.velocity);
  }

  // the differences inherit roundoff from the original states. compare the
  // normalized dot product with that uncertainty before using its sign.
  [[nodiscard]] double resolved_rate() const {
    const double value = rate();
    if (value == 0) {
      return 0;
    }
    const double position_scale =
        std::max(max_component(first.position), max_component(second.position));
    const double velocity_scale =
        std::max(max_component(first.velocity), max_component(second.velocity));
    const double position_error =
        (ROUNDING_MARGIN * position_scale) / max_component(first.position - second.position);
    const double velocity_error =
        (ROUNDING_MARGIN * velocity_scale) / max_component(first.velocity - second.velocity);
    return std::abs(value) > position_error + velocity_error ? value : 0.0;
  }

  [[nodiscard]] double separation_error(double radius) const {
    return ROUNDING_MARGIN *
           std::max({radius, max_component(first.position), max_component(second.position)});
  }
};

enum class RangeRate { inward, outward, increasing, decreasing, stationary, unresolved };

struct AccelerationBounds {
  Vec2d acceleration;
  Vec2d jerk;
  double max_acceleration;
  double max_jerk;
  double max_snap;
};

inline std::optional<AccelerationBounds> acceleration_bounds(
    const StateVectors &state, double mu, double duration
) {
  const double radius = state.position.length();
  const double floor = radius / 2;
  const double gravity = mu / radius / radius;
  const double max_acceleration = 4 * gravity;
  const double speed = state.velocity.length();
  if (!(floor > 0) || !(duration * (speed + 0.5 * max_acceleration * duration) < floor)) {
    return std::nullopt;
  }

  // A first exit from r >= r0/2 would require more displacement than the
  // velocity and acceleration bounds allow. Bound the derivatives of central
  // gravity over that same ball to enclose the range-rate derivatives.
  const Vec2d radial = state.position / radius;
  const double max_speed = speed + max_acceleration * duration;
  const double gradient = max_acceleration / floor;
  return AccelerationBounds{
      -gravity * radial,
      (gravity / radius) * (3 * radial.dot(state.velocity) * radial - state.velocity),
      max_acceleration,
      2 * gradient * max_speed,
      gradient * (2 * max_acceleration + 24 * (max_speed / floor) * max_speed),
  };
}

inline RangeRate classify_range_rate(
    const Sample &left,
    const Sample &right,
    const AccelerationBounds &motion,
    double position_scale,
    double velocity_scale,
    std::optional<double> boundary
) {
  const double duration = right.ut - left.ut;
  const Vec2d position = left.first.position - left.second.position;
  const Vec2d velocity = left.first.velocity - left.second.velocity;
  const Vec2d acceleration = motion.acceleration;
  const Vec2d jerk = motion.jerk;
  const double max_snap = motion.max_snap;
  const double max_jerk = std::min(motion.max_jerk, jerk.length() + max_snap * duration);
  const double max_acceleration =
      std::min(motion.max_acceleration, acceleration.length() + max_jerk * duration);
  const double max_speed = velocity.length() + max_acceleration * duration;
  const double max_distance = position.length() + max_speed * duration;

  if (boundary) {
    // The relative trajectory stays within this travel distance of the
    // left endpoint. If neither side of the sphere is reachable, its trend
    // cannot affect the crossing search.
    const double distance = position.length();
    const double error = left.separation_error(*boundary) + right.separation_error(*boundary);
    if (std::abs(distance - *boundary) > max_speed * duration + error) {
      return RangeRate::stationary;
    }
  }

  // For g = relative position dot relative velocity, enclose g and g'
  // over the interval using the bounds on relative acceleration and jerk.
  const double rate = position.dot(velocity);
  const double rate_error =
      ROUNDING_MARGIN * (max_distance * velocity_scale + max_speed * position_scale);
  const double variation = duration * (max_speed * max_speed + max_distance * max_acceleration);
  if (rate < -variation - rate_error) return RangeRate::inward;
  if (rate > variation + rate_error) return RangeRate::outward;

  const double slope = velocity.dot(velocity) + position.dot(acceleration);
  const double curvature = 3 * velocity.dot(acceleration) + position.dot(jerk);
  const double max_slope_curvature =
      3 * max_acceleration * max_acceleration + 4 * max_speed * max_jerk + max_distance * max_snap;
  const double slope_error = ROUNDING_MARGIN * (velocity.length() * velocity.length() +
                                                position.length() * (motion.max_acceleration));
  const double slope_variation =
      duration * (std::abs(curvature) + 0.5 * duration * max_slope_curvature);
  const double tight_variation =
      duration * (std::abs(slope) +
                  0.5 * duration * (std::abs(curvature) + duration * max_slope_curvature / 3));
  if (rate < -tight_variation - rate_error) return RangeRate::inward;
  if (rate > tight_variation + rate_error) return RangeRate::outward;
  if (slope > slope_variation + slope_error) return RangeRate::increasing;
  if (slope < -slope_variation - slope_error) return RangeRate::decreasing;
  if (!boundary && std::abs(rate) + variation <= rate_error) return RangeRate::stationary;
  return RangeRate::unresolved;
}

inline double aligned_cell_width(double step) {
  int exponent{};
  std::frexp(step, &exponent);
  return std::ldexp(1.0, exponent - 7);
}

class Search {
public:
  using SampleType = Sample;

  Search(
      double mu,
      const UniversalPropagator &first,
      const UniversalPropagator *second,
      const OrbitState &seed,
      const OrbitState *second_seed = nullptr
  ) :
      mu_(mu), first_(first), second_(second),
      fixed_separation_(second_seed && fixed_separation(mu, seed, *second_seed)),
      refinement_cell_(aligned_cell_width(local_time_scale(seed.state, mu))) {}

  [[nodiscard]] Sample at(double ut) const {
    return {ut, first_.state_at(ut), second_ ? second_->state_at(ut) : StateVectors{}};
  }

  [[nodiscard]] Sample next(const Sample &current, double end_ut) const {
    double step = local_time_scale(current.first, mu_);
    if (second_) {
      step = std::min(step, local_time_scale(current.second, mu_));
    }
    const double future = std::max(current.ut + step, std::nextafter(current.ut, end_ut));
    return at(std::min(future, end_ut));
  }

  [[nodiscard]] bool fixed_separation() const { return fixed_separation_; }

  [[nodiscard]] double refinement_cell() const { return refinement_cell_; }

  [[nodiscard]] RangeRate range_rate(
      const Sample &left, const Sample &right, std::optional<double> boundary = {}
  ) const {
    const double duration = right.ut - left.ut;
    const auto first = acceleration_bounds(left.first, mu_, duration);
    const auto second = second_ ? acceleration_bounds(left.second, mu_, duration)
                                : std::optional<AccelerationBounds>{AccelerationBounds{}};
    if (!first || !second) {
      return RangeRate::unresolved;
    }
    return classify_range_rate(
        left,
        right,
        {first->acceleration - second->acceleration,
         first->jerk - second->jerk,
         first->max_acceleration + second->max_acceleration,
         first->max_jerk + second->max_jerk,
         first->max_snap + second->max_snap},
        std::max(left.first.position.length(), left.second.position.length()),
        std::max(left.first.velocity.length(), left.second.velocity.length()),
        boundary
    );
  }

private:
  static bool fixed_separation(double mu, const OrbitState &first, const OrbitState &second) {
    if (first == second) {
      return true;
    }
    const double radius = first.state.position.length();
    const auto circular = [=](const StateVectors &state) {
      return state.position.length() == radius &&
             (state.position / radius).dot(state.velocity) == 0 &&
             detail::relative_speed_squared(state.velocity, radius, mu) == 1;
    };
    return circular(first.state) && circular(second.state) &&
           orbital_orientation(first.state) == orbital_orientation(second.state);
  }

  double mu_;
  const UniversalPropagator &first_;
  const UniversalPropagator *second_;
  bool fixed_separation_;
  double refinement_cell_;
};

// bracket an upward zero crossing and return its post-crossing side
template <class SearchType, class SampleType, class Value>
SampleType crossing(const SearchType &search, SampleType lower, SampleType upper, Value value) {
  while (true) {
    const double mid = std::midpoint(lower.ut, upper.ut);
    if (mid == lower.ut || mid == upper.ut) {
      return upper;
    }
    const auto sample = search.at(mid);
    if (value(sample) >= 0) {
      upper = sample;
    } else {
      lower = sample;
    }
  }
}

// Refine from an aligned, locally monotone bracket whenever possible. The
// arithmetic inside a root bracket can round differently; using the same
// bracket lets a clipped search and a continued search select the same UT.
template <class SearchType, class Value, class Monotone>
std::optional<typename SearchType::SampleType> aligned_crossing(
    const SearchType &search, double estimate, Value value, Monotone monotone
) {
  const double width = search.refinement_cell();
  double lower_ut = std::floor(estimate / width) * width;
  if (lower_ut == estimate) {
    lower_ut -= width;
  }
  const double upper_ut = lower_ut + width;
  if (!(lower_ut < estimate && estimate <= upper_ut) || !std::isfinite(upper_ut)) {
    return std::nullopt;
  }
  // The aligned cell is only a refinement aid. Its endpoints can be outside
  // the requested interval, where a state may be unrepresentable.
  try {
    const auto lower = search.at(lower_ut);
    const auto upper = search.at(upper_ut);
    if (value(lower) < 0 && value(upper) >= 0 && monotone(lower, upper)) {
      return crossing(search, lower, upper, value);
    }
  } catch (const std::domain_error &) {
    return std::nullopt;
  } catch (const std::runtime_error &) {
    return std::nullopt;
  }
  return std::nullopt;
}

template <class SearchType, class SampleType, class Value, class Monotone>
SampleType stable_crossing(
    const SearchType &search,
    const SampleType &left,
    const SampleType &right,
    Value value,
    Monotone monotone
) {
  const auto estimate = crossing(search, left, right, value);
  return aligned_crossing(search, estimate.ut, value, monotone).value_or(estimate);
}

inline bool moves_through(
    const Search &search, const Sample &lower, const Sample &upper, double direction
) {
  const RangeRate trend = search.range_rate(lower, upper);
  return trend == (direction < 0 ? RangeRate::inward : RangeRate::outward) ||
         ((trend == RangeRate::increasing || trend == RangeRate::decreasing) &&
          direction * lower.resolved_rate() > 0 && direction * upper.resolved_rate() > 0);
}

// Visit the parts of a step in time order. Unproven spans are split, and a
// refinement limit or an unrepresentable midpoint leaves coverage at the
// end of the last verified span.
template <class SearchType, class SampleType, class Visit>
bool visit_spans(
    const SearchType &search,
    const SampleType &left,
    const SampleType &right,
    std::optional<double> boundary,
    std::size_t &remaining,
    double &covered,
    Visit &visit
) {
  if (remaining == 0) {
    return false;
  }
  --remaining;
  const RangeRate trend = search.range_rate(left, right, boundary);
  if (trend != RangeRate::unresolved) {
    if (!visit(left, right, trend)) {
      return false;
    }
    covered = right.ut;
    return true;
  }
  const double mid = std::midpoint(left.ut, right.ut);
  if (mid == left.ut || mid == right.ut) {
    return false;
  }
  const auto middle = search.at(mid);
  return visit_spans(search, left, middle, boundary, remaining, covered, visit) &&
         visit_spans(search, middle, right, boundary, remaining, covered, visit);
}

inline constexpr std::size_t SPAN_REFINEMENT_LIMIT = 4096;

inline SOISearchResult search_sphere_crossing(
    const Search &search,
    Sample previous,
    double radius,
    double direction,
    double end_ut,
    std::size_t step_limit
) {
  const bool entering = direction < 0;
  const auto distance = [=](const Sample &point) {
    const double signed_distance = direction * (point.separation() - radius);
    // Require the same resolved penetration for an endpoint and for the
    // bottom of a flyby. A rounded equality at a tangent is ambiguous.
    return entering ? signed_distance - point.separation_error(radius) : signed_distance;
  };
  if (distance(previous) >= 0 && direction * previous.resolved_rate() > 0) {
    return {previous.ut, previous.ut};
  }
  if (search.fixed_separation()) {
    return {std::nullopt, end_ut};
  }

  std::optional<double> event;
  const auto inspect = [&](const Sample &left, const Sample &right) {
    if (distance(left) < 0 && distance(right) >= 0) {
      const auto monotone = [&](const Sample &lower, const Sample &upper) {
        return moves_through(search, lower, upper, direction);
      };
      const double ut = stable_crossing(search, left, right, distance, monotone).ut;
      if (ut <= right.ut) {
        event = ut;
        return false;
      }
    }
    return true;
  };
  auto visit = [&](const Sample &left, const Sample &right, RangeRate trend) {
    if (trend == RangeRate::stationary) {
      return true;
    }
    if ((trend == RangeRate::increasing || trend == RangeRate::decreasing) &&
        ((left.rate() < 0 && right.rate() > 0) || (left.rate() > 0 && right.rate() < 0))) {
      const double sign = trend == RangeRate::increasing ? 1 : -1;
      const auto extreme =
          crossing(search, left, right, [=](const Sample &point) { return sign * point.rate(); });
      return inspect(left, extreme) && inspect(extreme, right);
    }
    return inspect(left, right);
  };

  double covered = previous.ut;
  for (std::size_t step = 0; step < step_limit && previous.ut < end_ut; ++step) {
    const Sample next = search.next(previous, end_ut);
    std::size_t remaining = SPAN_REFINEMENT_LIMIT;
    if (!visit_spans(search, previous, next, radius, remaining, covered, visit)) {
      break;
    }
    previous = next;
  }
  return {event, event.value_or(covered)};
}

} // namespace flop::orbit::detail
