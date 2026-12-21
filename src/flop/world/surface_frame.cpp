#include "flop/world/surface_frame.hpp"

#include <cmath>
#include <stdexcept>

namespace flop::world {
namespace {

CoordFrameSnapshot surface_snapshot(
    BodyRotation rotation, orbit::OriginId primary, double ut, Vec2d fixed_offset
) {
  const auto angle = rotation.angle_rad(ut);
  const auto omega = rotation.rate_rad_per_s();
  const auto offset = fixed_offset.rotate(angle);
  return {{ut, {}, primary}, angle, omega, offset, omega * offset.perpendicular()};
}

} // namespace

class SurfaceFrame::Step final : public CoordFrameStep {
public:
  Step(const SurfaceFrame &owner, double ut) :
      identity(owner.identity_), rotation(owner.rotation_),
      fixed_offset(owner.fixed_offset_meters_), first(owner.snapshot_), last(sample(ut)) {}

  [[nodiscard]] CoordFrameSnapshot sample(double ut) const {
    return surface_snapshot(rotation, first.origin.origin_id, ut, fixed_offset);
  }
  [[nodiscard]] CoordFrameSnapshot begin() const override { return first; }
  [[nodiscard]] CoordFrameSnapshot end() const override { return last; }
  [[nodiscard]] std::optional<CoordTransform> rebase() const override { return recenter; }

  [[nodiscard]] Vec2d effective_acceleration_m_per_s2(
      double ut, const orbit::StateVectors &local, const GravityField &gravity
  ) const override {
    if (!std::isfinite(ut) || ut < first.origin.epoch || ut > last.origin.epoch)
      throw std::invalid_argument("Frame step evaluation time is outside its interval");
    const auto frame = sample(ut);
    const auto radius = fixed_offset + local.position;
    const auto g = gravity.acceleration_m_per_s2(
        {frame.origin, radius.rotate(frame.orientation_rad), frame.origin.origin_id}
    );
    const double omega = frame.angular_velocity_rad_per_s;
    // The body's orbital acceleration is shared in the patched-conic model.
    // The moving mount contributes the centrifugal term for its own radius.
    return g.rotate(-frame.orientation_rad) + omega * omega * radius -
           2 * omega * local.velocity.perpendicular();
  }

  std::shared_ptr<const Identity> identity;
  BodyRotation rotation;
  Vec2d fixed_offset;
  CoordFrameSnapshot first, last;
  std::optional<CoordTransform> recenter;
};

const CoordFrameStep &SurfaceFrame::PreparedStep::motion() const {
  return *step_;
}

std::optional<CoordFrameSnapshot> SurfaceFrame::PreparedStep::snapshot_at(double ut) const {
  if (!std::isfinite(ut) || ut < step_->first.origin.epoch || ut > step_->last.origin.epoch)
    return {};
  if (ut == step_->last.origin.epoch) return step_->last;
  return step_->sample(ut);
}

void SurfaceFrame::PreparedStep::limit_to(double ut) {
  if (!(ut > step_->first.origin.epoch) || ut > step_->last.origin.epoch)
    throw std::invalid_argument("Frame checkpoint is outside the prepared step");
  step_->last = step_->sample(ut);
}

SurfaceFrame::SurfaceFrame(BodyRotation rotation, const orbit::OrbitState &center) :
    rotation_(rotation),
    fixed_offset_meters_(center.state.position.rotate(-rotation.angle_rad(center.epoch))),
    snapshot_(surface_snapshot(rotation, center.origin_id, center.epoch, fixed_offset_meters_)) {
  if (!std::isfinite(center.epoch) || !is_finite(snapshot_.origin_offset_meters) ||
      !is_finite(snapshot_.origin_offset_velocity_m_per_s))
    throw std::invalid_argument("Surface frame needs a finite epoch and center");
}

SurfaceFrame::SurfaceFrame(const SurfaceFrame &source) :
    rotation_(source.rotation_), fixed_offset_meters_(source.fixed_offset_meters_),
    snapshot_(source.snapshot_), last_step_(source.last_step_) {}

SurfaceFrame::PreparedStep SurfaceFrame::prepare_step(double ut) const {
  if (!std::isfinite(ut) || ut <= snapshot_.origin.epoch)
    throw std::invalid_argument("Surface frame advance requires a later committed UT");
  return PreparedStep(std::make_shared<Step>(*this, ut));
}

std::shared_ptr<const CoordFrameStep> SurfaceFrame::finish_step(
    PreparedStep prepared, const orbit::OriginHierarchy &origins, Vec2d recenter_meters
) {
  if (!prepared.step_ || prepared.step_->identity != identity_ ||
      prepared.step_->first.origin.epoch != snapshot_.origin.epoch)
    throw std::invalid_argument("Prepared surface frame step must match the current interval");
  auto &step = *prepared.step_;
  if (recenter_meters != Vec2d{}) {
    const auto offset = fixed_offset_meters_ + recenter_meters;
    const auto next =
        surface_snapshot(rotation_, snapshot_.origin.origin_id, step.last.origin.epoch, offset);
    step.recenter = CoordTransform::between(origins, step.last, next);
    step.last = next;
    fixed_offset_meters_ = offset;
  }
  snapshot_ = step.last;
  last_step_ = std::move(prepared.step_);
  return last_step_;
}

} // namespace flop::world
