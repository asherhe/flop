#include "flop/orbit/prediction/encounter.hpp"

#include <algorithm>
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
  double knot_ut_sec{std::numeric_limits<double>::infinity()};
};

// cubic Hermite interpolation preserves both endpoint velocities. acceleration
// is affine within a step, so its norm is bounded by the two endpoint norms.
StateVectors sample_passage(
    std::span<const OrbitState> steps, TranslatedSample &sample, double sign
) {
  const auto ut = sample.ut;
  if (steps.size() < 2 || ut < steps.front().epoch || ut > steps.back().epoch)
    throw std::domain_error("Outside sampled encounter coverage");
  const auto next = std::ranges::upper_bound(steps, ut, {}, &OrbitState::epoch);
  if (next == steps.end()) return steps.back().state;
  const auto &start = *std::prev(next);
  const double dt_sec = next->epoch - start.epoch;
  const double elapsed_sec = ut - start.epoch;
  const auto velocity_m_per_s = start.state.velocity;
  const auto drift_m_per_s =
      (next->state.position - start.state.position) / dt_sec - velocity_m_per_s;
  const auto change_m_per_s = next->state.velocity - velocity_m_per_s;
  const auto quadratic_m_per_s2 = (3 * drift_m_per_s - change_m_per_s) / dt_sec;
  const auto cubic_m_per_s3 = (change_m_per_s - 2 * drift_m_per_s) / (dt_sec * dt_sec);
  const auto acceleration_m_per_s2 = 2 * quadratic_m_per_s2;
  const auto jerk_m_per_s3 = 6 * cubic_m_per_s3;
  sample.knot_ut_sec = std::min(sample.knot_ut_sec, next->epoch);
  sample.motion.acceleration += sign * (acceleration_m_per_s2 + elapsed_sec * jerk_m_per_s3);
  sample.motion.jerk += sign * jerk_m_per_s3;
  sample.motion.max_acceleration += std::max(
      acceleration_m_per_s2.length(), (acceleration_m_per_s2 + dt_sec * jerk_m_per_s3).length()
  );
  sample.motion.max_jerk += jerk_m_per_s3.length();
  const StateVectors state{
      start.state.position +
          elapsed_sec * (velocity_m_per_s +
                         elapsed_sec * (quadratic_m_per_s2 + elapsed_sec * cubic_m_per_s3)),
      velocity_m_per_s + elapsed_sec * (2 * quadratic_m_per_s2 + elapsed_sec * 3 * cubic_m_per_s3)
  };
  sample.position_scale += state.position.length();
  sample.velocity_scale += state.velocity.length();
  return state;
}

StateVectors rotating_state(const OrbitState &point, double spin_rad_per_s, double ut_sec) {
  const double rate = std::abs(spin_rad_per_s);
  const double angle_rad =
      rate > 0 ? spin_rad_per_s * std::remainder(ut_sec - point.epoch, 2 * std::numbers::pi / rate)
               : 0;
  const auto position_meters = point.state.position.rotate(angle_rad);
  return {position_meters, spin_rad_per_s * position_meters.perpendicular()};
}

class TranslatedEncounterSearch {
public:
  using SampleType = TranslatedSample;

  TranslatedEncounterSearch(
      const OriginHierarchy &origins,
      const OrbitState &first,
      OriginId second_frame,
      const OrbitState *second,
      std::optional<double> spin_rad_per_s = {},
      std::span<const OrbitState> first_steps = {},
      std::span<const OrbitState> second_steps = {}
  ) :
      first_mu_(origins.origin(first.origin_id).gravitational_parameter),
      second_mu_(origins.origin(second_frame).gravitational_parameter), first_steps_(first_steps),
      second_steps_(second_steps) {
    if (first_steps.empty()) first_.emplace(first_mu_, first);
    double step = detail::local_time_scale(first.state, first_mu_);
    if (spin_rad_per_s) {
      rotating_ = *second;
      spin_rad_per_s_ = *spin_rad_per_s;

    } else if (second && second_steps.empty()) {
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
    if (first_) {
      sample.first = first_->state_at(ut);
      add_motion(sample, sample.first, first_mu_, 1);
    } else sample.first = sample_passage(first_steps_, sample, 1);
    if (rotating_) {
      const double rate = std::abs(spin_rad_per_s_);
      const auto [position, velocity] = rotating_state(*rotating_, spin_rad_per_s_, ut);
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

    } else if (!second_steps_.empty()) {
      sample.second = sample_passage(second_steps_, sample, -1);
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
    return at(std::min({next_ut, end_ut, sample.knot_ut_sec}));
  }

  [[nodiscard]] detail::RangeRate range_rate(
      const SampleType &left, const SampleType &right, std::optional<double> = {}
  ) const {
    if (right.ut > left.knot_ut_sec || !left.bounded || right.ut - left.ut > 2 * left.step ||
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
  std::span<const OrbitState> first_steps_;
  std::span<const OrbitState> second_steps_;
  std::optional<UniversalPropagator> first_;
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

StateVectors EncounterArc::state_at(const OriginHierarchy &origins, double ut_sec) const {
  if (spin_rad_per_s) return rotating_state(seed, *spin_rad_per_s, ut_sec);
  if (samples.empty()) return sample_conic(origins, seed, ut_sec).state;
  TranslatedSample sample{};
  sample.ut = ut_sec;
  return sample_passage(samples, sample, 1);
}

EncounterSearchResult search_encounter_arcs(
    const OriginHierarchy &origins,
    EncounterArc first,
    EncounterArc second,
    double begin_ut_sec,
    double end_ut_sec,
    std::size_t step_limit
) {
  detail::validate_interval(begin_ut_sec, end_ut_sec);
  if (first.spin_rad_per_s) throw std::invalid_argument("Rotating target must be second");
  if (first.samples.empty() && second.samples.empty() && !second.spin_rad_per_s)
    return closest_approaches_in_first_origin(
        origins, first.seed, second.seed, begin_ut_sec, end_ut_sec, step_limit
    );
  const TranslatedEncounterSearch search(
      origins,
      first.seed,
      second.seed.origin_id,
      &second.seed,
      second.spin_rad_per_s,
      first.samples,
      second.samples
  );
  return find_approaches(search, begin_ut_sec, end_ut_sec, step_limit);
}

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
