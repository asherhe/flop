#include "flop/orbit/prediction/encounter.hpp"

#include <numbers>
#include <stdexcept>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter_search.hpp"

namespace flop::orbit {

namespace {

struct TranslatedSample : detail::Sample {
  detail::AccelerationBounds motion{};
  double step{std::numeric_limits<double>::infinity()};
  double position_scale{};
  double velocity_scale{};
  bool bounded{true};
};

class TranslatedEncounterSearch {
public:
  using SampleType = TranslatedSample;

  TranslatedEncounterSearch(
      const OriginHierarchy &origins,
      const OrbitState &first,
      OriginId second_frame,
      const OrbitState *second,
      std::optional<double> spin_rad_per_s = {}
  ) :
      first_mu_(origins.origin(first.origin_id).gravitational_parameter),
      second_mu_(origins.origin(second_frame).gravitational_parameter), first_(first_mu_, first) {
    double step = detail::local_time_scale(first.state, first_mu_);
    if (spin_rad_per_s) {
      rotating_ = *second;
      spin_rad_per_s_ = *spin_rad_per_s;

    } else if (second) {
      second_.emplace(second_mu_, *second);
      step = std::min(step, detail::local_time_scale(second->state, second_mu_));
    }
    const auto ancestors = [&](OriginId frame) {
      std::vector<OriginId> path;
      for (std::optional<OriginId> current = frame; current;
           current = origins.origin(*current).parent) {
        path.push_back(*current);
      }
      return path;
    };
    auto from = ancestors(second_frame);
    auto to = ancestors(first.origin_id);
    // Cancel shared ancestors before evaluating any ephemerides. A large
    // shared displacement should never enter the relative state or its bounds.
    while (!from.empty() && !to.empty() && from.back() == to.back()) {
      from.pop_back();
      to.pop_back();
    }
    const auto append = [&](const std::vector<OriginId> &path, double sign) {
      for (const auto id : path) {
        const auto &frame = origins.origin(id);
        const double mu = origins.origin(*frame.parent).gravitational_parameter;
        offsets_.push_back({&origins.propagator_about_parent(id), mu, sign});
        step = std::min(step, detail::local_time_scale(frame.orbit_about_parent->state, mu));
      }
    };
    append(from, 1);
    append(to, -1);
    refinement_cell_ = detail::aligned_cell_width(step);
  }

  [[nodiscard]] double refinement_cell() const { return refinement_cell_; }

  [[nodiscard]] SampleType at(double ut) const {
    SampleType sample{};
    sample.ut = ut;
    sample.first = first_.state_at(ut);
    add_motion(sample, sample.first, first_mu_, 1);
    if (rotating_) {
      const double rate = std::abs(spin_rad_per_s_);
      const double angle =
          rate > 0
              ? spin_rad_per_s_ * std::remainder(ut - rotating_->epoch, 2 * std::numbers::pi / rate)
              : 0;
      const auto position = rotating_->state.position.rotate(angle);
      const auto velocity = spin_rad_per_s_ * position.perpendicular();
      const auto acceleration = -(rate * rate) * position;
      const auto jerk = spin_rad_per_s_ * acceleration.perpendicular();
      sample.second = {position, velocity};
      sample.position_scale += position.length();
      sample.velocity_scale += velocity.length();
      sample.motion.acceleration -= acceleration;
      sample.motion.jerk -= jerk;
      sample.motion.max_acceleration += rate * velocity.length();
      sample.motion.max_jerk += rate * acceleration.length();
      sample.motion.max_snap += rate * jerk.length();

    } else if (second_) {
      sample.second = second_->state_at(ut);
      add_motion(sample, sample.second, second_mu_, -1);
    }
    for (const auto &arc : offsets_) {
      const auto state = arc.propagator->state_at(ut);
      sample.second.position += arc.sign * state.position;
      sample.second.velocity += arc.sign * state.velocity;
      add_motion(sample, state, arc.mu, -arc.sign);
    }
    return sample;
  }

  [[nodiscard]] SampleType next(const SampleType &sample, double end_ut) const {
    const double next_ut = std::max(sample.ut + sample.step, std::nextafter(sample.ut, end_ut));
    return at(std::min(next_ut, end_ut));
  }

  [[nodiscard]] detail::RangeRate range_rate(
      const SampleType &left, const SampleType &right, std::optional<double> = {}
  ) const {
    if (!left.bounded || right.ut - left.ut > 2 * left.step ||
        !std::isfinite(left.position_scale) || !std::isfinite(left.velocity_scale)) {
      return detail::RangeRate::unresolved;
    }
    return detail::classify_range_rate(
        left, right, left.motion, left.position_scale, left.velocity_scale, {}
    );
  }

private:
  struct Arc {
    const UniversalPropagator *propagator;
    double mu;
    double sign;
  };

  static void add_motion(SampleType &sample, const StateVectors &state, double mu, double sign) {
    const double step = detail::local_time_scale(state, mu);
    sample.step = std::min(sample.step, step);
    sample.position_scale += state.position.length();
    sample.velocity_scale += state.velocity.length();
    // Cover twice the local step to accommodate rounding at the next UT.
    // The sum of the arc bounds also bounds their signed combination.
    const auto bounds = detail::acceleration_bounds(state, mu, 2 * step);
    if (!bounds) {
      sample.bounded = false;
      return;
    }
    sample.motion.acceleration += sign * bounds->acceleration;
    sample.motion.jerk += sign * bounds->jerk;
    sample.motion.max_acceleration += bounds->max_acceleration;
    sample.motion.max_jerk += bounds->max_jerk;
    sample.motion.max_snap += bounds->max_snap;
  }

  double first_mu_;
  double second_mu_;
  UniversalPropagator first_;
  std::optional<UniversalPropagator> second_;
  std::optional<OrbitState> rotating_;
  double spin_rad_per_s_{};
  std::vector<Arc> offsets_;
  double refinement_cell_;
};

template <class SearchType>
EncounterSearchResult find_approaches(
    const SearchType &search, double begin_ut, double end_ut, std::size_t step_limit
) {
  EncounterSearchResult result{{}, begin_ut};
  auto previous = search.at(begin_ut);

  // Use (begin, end] so a minimum exactly on a shared boundary belongs to
  // the preceding query. A certified increasing range rate classifies it
  // even when the only sample available at that endpoint has zero rate.
  auto visit = [&](const auto &left, const auto &right, detail::RangeRate trend) {
    if (trend == detail::RangeRate::increasing && left.rate() < 0 && right.rate() >= 0) {
      const auto approach = detail::stable_crossing(
          search,
          left,
          right,
          [](const detail::Sample &point) { return point.rate(); },
          [&](const auto &lower, const auto &upper) {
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

} // namespace

EncounterSearchResult closest_approaches(
    const OriginHierarchy &origins,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  if (first.origin_id != second.origin_id) {
    throw std::invalid_argument("Encounter orbits must share a reference frame");
  }
  const double mu = origins.origin(first.origin_id).gravitational_parameter;
  const UniversalPropagator first_propagator(mu, first);
  const UniversalPropagator second_propagator(mu, second);
  const detail::Search search(mu, first_propagator, &second_propagator, first, &second);
  if (search.fixed_separation()) {
    return {{}, end_ut};
  }
  return find_approaches(search, begin_ut, end_ut, step_limit);
}

EncounterSearchResult closest_approaches_in_first_origin(
    const OriginHierarchy &origins,
    const OrbitState &first,
    const OrbitState &second,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  if (first.origin_id == second.origin_id) {
    return closest_approaches(origins, first, second, begin_ut, end_ut, step_limit);
  }
  detail::validate_interval(begin_ut, end_ut);
  const TranslatedEncounterSearch search(origins, first, second.origin_id, &second);
  return find_approaches(search, begin_ut, end_ut, step_limit);
}

EncounterSearchResult closest_approaches_to_rotating_point(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    const OrbitState &point,
    double spin_rad_per_s,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  const TranslatedEncounterSearch search(origins, orbit, point.origin_id, &point, spin_rad_per_s);
  return find_approaches(search, begin_ut, end_ut, step_limit);
}

EncounterSearchResult closest_approaches_to_origin(
    const OriginHierarchy &origins,
    const OrbitState &orbit,
    OriginId target,
    double begin_ut,
    double end_ut,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut, end_ut);
  const auto &frame = origins.origin(target);
  if (orbit.origin_id != target && frame.orbit_about_parent) {
    return closest_approaches_in_first_origin(
        origins, orbit, *frame.orbit_about_parent, begin_ut, end_ut, step_limit
    );
  }
  const TranslatedEncounterSearch search(origins, orbit, target, nullptr);
  return find_approaches(search, begin_ut, end_ut, step_limit);
}

} // namespace flop::orbit
