#include "flop/world/comoving_frame.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/ref_frame.hpp"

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

class ComovingCoordStep final : public CoordFrameStep {
public:
  ComovingCoordStep(
      CoordFrameSnapshot begin,
      CoordFrameSnapshot end,
      std::optional<CoordTransform> rebase,
      orbit::OrbitPatchSegments trajectory,
      const orbit::RefFrameManager &frames
  ) :
      begin_(begin), end_(end), rebase_(std::move(rebase)), trajectory_(std::move(trajectory)),
      frames_(frames) {}
  [[nodiscard]] CoordFrameSnapshot begin() const override { return begin_; }
  [[nodiscard]] CoordFrameSnapshot end() const override { return end_; }
  [[nodiscard]] std::optional<CoordTransform> rebase() const override { return rebase_; }
  [[nodiscard]] Vec2d effective_acceleration_m_per_s2(
      double ut_sec, const orbit::StateVectors &local_state, const GravityField &gravity
  ) const override {
    if (!std::isfinite(ut_sec) || ut_sec < begin_.origin.epoch || ut_sec > end_.origin.epoch)
      throw std::invalid_argument("Frame step evaluation time is outside its interval");
    const auto sample = trajectory_.sample_at(ut_sec, frames_);
    if (!sample) throw std::domain_error("Frame trajectory does not cover evaluation time");
    const orbit::OrbitState origin{ut_sec, sample->state, sample->native_frame_id};
    return gravity.differential_acceleration_m_per_s2(
        {origin, {}, sample->native_frame_id}, local_state.position
    );
  }

private:
  CoordFrameSnapshot begin_, end_;
  std::optional<CoordTransform> rebase_;
  orbit::OrbitPatchSegments trajectory_;
  orbit::RefFrameManager frames_;
};

} // namespace

ComovingFrame::ComovingFrame(
    const orbit::OrbitState &attached_state, RecenterThresholds thresholds
) : thresholds_(thresholds), seed_(attached_state), snapshot_{attached_state} {
  if (!(thresholds.position_meters > 0) || !std::isfinite(thresholds.position_meters) ||
      !(thresholds.velocity_m_per_s > 0) || !std::isfinite(thresholds.velocity_m_per_s)) {
    throw std::invalid_argument("Recenter thresholds must be finite and positive");
  }
}

std::optional<ComovingFrameStep> ComovingFrame::advance(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &attached_state
) try {
  const double begin_ut_sec = snapshot_.origin.epoch;
  const double end_ut_sec = attached_state.epoch;
  const double dt_sec = end_ut_sec - begin_ut_sec;
  if (!(dt_sec > 0) || !std::isfinite(dt_sec)) {
    throw std::invalid_argument("Comoving frame advance requires a later committed UT");
  }
  const auto trajectory = orbit::build_patches(frames, seed_, begin_ut_sec, end_ut_sec);
  const auto *destination = trajectory.patch_at(end_ut_sec);
  if (!destination) return std::nullopt;

  orbit::StateVectors deviation{};
  for (const auto &patch : trajectory.patches) {
    const double patch_dt_sec = patch.end_ut - patch.begin_ut;
    if (patch_dt_sec == 0) continue;
    const auto &primary = frames.frame(patch.orbit.frame_id);
    const orbit::UniversalPropagator propagator(primary.gravitational_parameter, patch.orbit);
    const auto local_motion = coast_deviation(
        propagator.state_at(patch.begin_ut), propagator.state_at(patch.end_ut), patch_dt_sec
    );
    // carry velocity changes from earlier patches into this interval.
    deviation.position += deviation.velocity * patch_dt_sec + local_motion.position;
    deviation.velocity += local_motion.velocity;

    // add motion of each primary relative to its parent. differencing at each level
    // preserves local detail and includes the acceleration of the moving primary.
    for (auto id = primary.id; frames.frame(id).parent; id = *frames.frame(id).parent) {
      const auto &body = frames.propagator_about_parent(id);
      const auto motion =
          coast_deviation(body.state_at(patch.begin_ut), body.state_at(patch.end_ut), patch_dt_sec);
      deviation.position += motion.position;
      deviation.velocity += motion.velocity;
    }
  }

  const auto &primary = frames.frame(destination->orbit.frame_id);
  const auto state = orbit::UniversalPropagator(primary.gravitational_parameter, destination->orbit)
                         .state_at(end_ut_sec);
  CoordFrameSnapshot next{{end_ut_sec, state, primary.id}};
  const auto drift = next.to_local(frames, attached_state);
  ComovingFrameStep step{dt_sec, {-deviation.position, -deviation.velocity}, {}};
  if (drift.position.length() > thresholds_.position_meters ||
      drift.velocity.length() > thresholds_.velocity_m_per_s) {
    const CoordFrameSnapshot recentered{attached_state};
    step.rebase = CoordTransform::between(frames, next, recentered);
    seed_ = attached_state;
    next = recentered;
  } else {
    seed_ = destination->orbit;
  }
  auto committed_step =
      std::make_shared<ComovingCoordStep>(snapshot_, next, step.rebase, trajectory, frames);
  snapshot_ = next;
  last_step_ = std::move(committed_step);
  return step;
} catch (const std::domain_error &) {
  return std::nullopt;
} catch (const std::runtime_error &) {
  return std::nullopt;
}

Vec2d ComovingFrame::local_gravity_at(
    const orbit::RefFrameManager &frames, Vec2d local_position_meters
) const {
  const auto &origin = snapshot_.origin;
  const auto mu = frames.frame(origin.frame_id).gravitational_parameter;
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
