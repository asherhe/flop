#include "flop/world/comoving_frame.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"

namespace flop::world {
namespace {

orbit::StateVectors coast_deviation(
    const orbit::StateVectors &start, const orbit::StateVectors &end, double dt_sec
) {
  return {
      (end.position - start.position) - start.velocity * dt_sec,
      end.velocity - start.velocity,
  };
}

Vec2d central_gravity(double mu, Vec2d position_meters) {
  const double radius_meters = position_meters.length();
  if (!(radius_meters > 0) || !std::isfinite(radius_meters)) {
    throw std::domain_error("Local gravity requires a finite position away from the primary");
  }
  return (position_meters / radius_meters) * (-mu / radius_meters / radius_meters);
}

} // namespace

class ComovingFrame::Step final : public CoordFrameStep {
public:
  Step(
      CoordFrameSnapshot begin,
      CoordFrameSnapshot end,
      orbit::OrbitPatchSegments trajectory,
      const orbit::OriginHierarchy &origins
  ) : begin_(begin), end_(end), trajectory_(std::move(trajectory)), origins_(origins) {}
  [[nodiscard]] CoordFrameSnapshot begin() const override { return begin_; }
  [[nodiscard]] CoordFrameSnapshot end() const override { return end_; }
  [[nodiscard]] std::optional<CoordTransform> rebase() const override { return rebase_; }
  [[nodiscard]] Vec2d effective_acceleration_m_per_s2(
      double ut_sec, const orbit::StateVectors &local_state, const GravityField &gravity
  ) const override {
    if (!std::isfinite(ut_sec) || ut_sec < begin_.origin.epoch || ut_sec > end_.origin.epoch)
      throw std::invalid_argument("Frame step evaluation time is outside its interval");
    if (numerical_) {
      const auto sample = ut_sec == begin_.origin.epoch
                              ? std::optional{begin_.origin}
                              : orbit::numerical_coast(origins_, begin_.origin, ut_sec);
      if (!sample) throw std::domain_error("Numerical frame could not sample its interval");
      return gravity.differential_acceleration_m_per_s2(
          {*sample, {}, sample->origin_id}, local_state.position
      );
    }
    const auto sample = trajectory_.sample_at(ut_sec, origins_);
    if (!sample) throw std::domain_error("Frame trajectory does not cover evaluation time");
    const orbit::OrbitState origin{ut_sec, sample->state, sample->native_origin_id};
    return gravity.differential_acceleration_m_per_s2(
        {origin, {}, sample->native_origin_id}, local_state.position
    );
  }

private:
  friend class ComovingFrame;
  CoordFrameSnapshot begin_, end_;
  std::optional<CoordTransform> rebase_;
  orbit::OrbitPatchSegments trajectory_;
  bool numerical_{};
  orbit::OriginHierarchy origins_;
};

const CoordFrameStep &ComovingFrame::PreparedStep::motion() const {
  return *step_;
}

std::optional<CoordFrameSnapshot> ComovingFrame::PreparedStep::snapshot_at(double ut_sec) const try {
  const auto &begin = step_->begin_;
  const auto &end = step_->end_;
  if (ut_sec == begin.origin.epoch) return begin;
  if (ut_sec == end.origin.epoch) return end;
  if (step_->numerical_) {
    if (const auto state = orbit::numerical_coast(step_->origins_, begin.origin, ut_sec))
      return CoordFrameSnapshot{*state};
  } else if (const auto sample = step_->trajectory_.sample_at(ut_sec, step_->origins_)) {
    return CoordFrameSnapshot{{ut_sec, sample->state, sample->native_origin_id}};
  }
  return {};
} catch (const std::domain_error &) {
  return {};
} catch (const std::runtime_error &) {
  return {};
} catch (const std::invalid_argument &) {
  return {};
}

void ComovingFrame::PreparedStep::limit_to(double end_ut_sec) {
  if (!(end_ut_sec > step_->begin_.origin.epoch) || end_ut_sec > step_->end_.origin.epoch)
    throw std::invalid_argument("Frame checkpoint is outside the prepared step");
  step_->end_ = snapshot_at(end_ut_sec).value();
}

bool ComovingFrame::PreparedStep::used_numerical_fallback() const {
  return step_->numerical_;
}

ComovingFrame::ComovingFrame(
    const orbit::OrbitState &attached_state, RecenterThresholds thresholds
) : thresholds_(thresholds), seed_(attached_state), snapshot_{attached_state} {
  set_thresholds(thresholds);
}

void ComovingFrame::set_thresholds(RecenterThresholds thresholds) {
  if (!(thresholds.position_meters > 0) || !std::isfinite(thresholds.position_meters) ||
      !(thresholds.velocity_m_per_s > 0) || !std::isfinite(thresholds.velocity_m_per_s)) {
    throw std::invalid_argument("Recenter thresholds must be finite and positive");
  }
  thresholds_ = thresholds;
}

std::optional<ComovingFrame::PreparedStep> ComovingFrame::prepare_step(
    const orbit::OriginHierarchy &origins, double end_ut_sec, bool retry
) const {
  const double begin_ut_sec = snapshot_.origin.epoch;
  if (!std::isfinite(end_ut_sec - begin_ut_sec) || end_ut_sec <= begin_ut_sec) {
    throw std::invalid_argument("Comoving frame advance requires a later committed UT");
  }

  const auto fallback = [&]() -> std::optional<PreparedStep> {
    if (!retry) return {};
    const auto endpoint = orbit::numerical_coast(origins, snapshot_.origin, end_ut_sec);
    if (!endpoint) return {};
    auto step = std::make_shared<Step>(
        snapshot_, CoordFrameSnapshot{*endpoint}, orbit::OrbitPatchSegments{}, origins
    );
    step->numerical_ = true;
    return PreparedStep(*this, std::move(step));
  };

  try {
    auto trajectory = retry ? orbit::build_step_patches(origins, seed_, begin_ut_sec, end_ut_sec)
                            : orbit::build_patches(origins, seed_, begin_ut_sec, end_ut_sec);
    const auto *destination = trajectory.patch_at(end_ut_sec);
    if (!destination) return fallback();

    const auto &primary = origins.origin(destination->orbit.origin_id);
    const auto state =
        orbit::UniversalPropagator(primary.gravitational_parameter, destination->orbit)
            .state_at(end_ut_sec);
    const CoordFrameSnapshot end{{end_ut_sec, state, primary.id}};
    return PreparedStep(
        *this, std::make_shared<Step>(snapshot_, end, std::move(trajectory), origins)
    );
  } catch (const std::domain_error &) {
    return fallback();
  } catch (const std::runtime_error &) {
    return fallback();
  } catch (const std::invalid_argument &) {
    if (!retry) throw;
    return fallback();
  }
}

std::shared_ptr<const CoordFrameStep> ComovingFrame::finish_step(
    PreparedStep prepared, const orbit::OrbitState &attached_state
) {
  if (prepared.owner_ != this || !prepared.step_ ||
      prepared.step_->begin_.origin.epoch != snapshot_.origin.epoch ||
      prepared.step_->end_.origin.epoch != attached_state.epoch) {
    throw std::invalid_argument("Prepared frame step and anchor must match the current interval");
  }

  auto &step = *prepared.step_;
  const auto drift = step.end_.to_local(step.origins_, attached_state);
  if (drift.position.length() > thresholds_.position_meters ||
      drift.velocity.length() > thresholds_.velocity_m_per_s) {
    const CoordFrameSnapshot recentered{attached_state};
    step.rebase_ = CoordTransform::between(step.origins_, step.end_, recentered);
    step.end_ = recentered;
    seed_ = attached_state;
  } else {
    seed_ =
        step.numerical_ ? step.end_.origin : step.trajectory_.patch_at(attached_state.epoch)->orbit;
  }
  snapshot_ = step.end_;
  last_step_ = std::move(prepared.step_);
  return last_step_;
}

std::optional<ComovingFrameStep> ComovingFrame::advance(
    const orbit::OriginHierarchy &origins, const orbit::OrbitState &attached_state
) try {
  auto prepared = prepare_step(origins, attached_state.epoch);
  if (!prepared) return std::nullopt;

  orbit::StateVectors deviation{};
  for (const auto &patch : prepared->step_->trajectory_.patches) {
    const double patch_dt_sec = patch.end_ut - patch.begin_ut;
    if (patch_dt_sec == 0) continue;
    const auto &primary = origins.origin(patch.orbit.origin_id);
    const orbit::UniversalPropagator propagator(primary.gravitational_parameter, patch.orbit);
    const auto local_motion = coast_deviation(
        propagator.state_at(patch.begin_ut), propagator.state_at(patch.end_ut), patch_dt_sec
    );
    // carry velocity changes from earlier patches into this interval.
    deviation.position += deviation.velocity * patch_dt_sec + local_motion.position;
    deviation.velocity += local_motion.velocity;

    // add motion of each primary relative to its parent. differencing at each level
    // preserves local detail and includes the acceleration of the moving primary.
    for (auto id = primary.id; origins.origin(id).parent; id = *origins.origin(id).parent) {
      const auto &body = origins.propagator_about_parent(id);
      const auto motion =
          coast_deviation(body.state_at(patch.begin_ut), body.state_at(patch.end_ut), patch_dt_sec);
      deviation.position += motion.position;
      deviation.velocity += motion.velocity;
    }
  }

  const double dt_sec = attached_state.epoch - snapshot_.origin.epoch;
  const auto committed = finish_step(std::move(*prepared), attached_state);
  return ComovingFrameStep{dt_sec, {-deviation.position, -deviation.velocity}, committed->rebase()};
} catch (const std::domain_error &) {
  return std::nullopt;
} catch (const std::runtime_error &) {
  return std::nullopt;
}

Vec2d ComovingFrame::local_gravity_at(
    const orbit::OriginHierarchy &origins, Vec2d local_position_meters
) const {
  const auto &origin = snapshot_.origin;
  const auto mu = origins.origin(origin.origin_id).gravitational_parameter;
  const auto radius_meters = origin.state.position.length();
  const auto origin_gravity = central_gravity(mu, origin.state.position);
  if (local_position_meters.length() > 0.5 * radius_meters) {
    return central_gravity(mu, origin.state.position + local_position_meters) - origin_gravity;
  }

  // compute the difference before adding the local offset to the large primary-relative orbit.
  const auto radial = origin.state.position / radius_meters;
  const auto offset = local_position_meters / radius_meters;
  const double squared_radius_change = offset.dot(2 * radial + offset);
  const double inverse_cube_change = std::expm1(-1.5 * std::log1p(squared_radius_change));
  return (offset + (radial + offset) * inverse_cube_change) * (-mu / radius_meters / radius_meters);
}

} // namespace flop::world
