#include "flop/world/coord_frame.hpp"

#include <cmath>
#include <initializer_list>
#include <stdexcept>

#include "flop/orbit/ref_frame.hpp"

namespace flop::world {
namespace {

// retain small offsets when large orbital terms cancel
double compensated_sum(std::initializer_list<double> terms) {
  double sum{};
  double correction{};
  for (const double term : terms) {
    const double next = sum + term;
    if (std::abs(sum) >= std::abs(term)) {
      correction += (sum - next) + term;
    } else {
      correction += (term - next) + sum;
    }
    sum = next;
  }
  return sum + correction;
}

Vec2d relative_origin(
    Vec2d source,
    Vec2d destination,
    Vec2d orbital_offset,
    Vec2d source_offset,
    Vec2d destination_offset
) {
  return {
      compensated_sum(
          {source.x, -destination.x, orbital_offset.x, source_offset.x, -destination_offset.x}
      ),
      compensated_sum(
          {source.y, -destination.y, orbital_offset.y, source_offset.y, -destination_offset.y}
      ),
  };
}

} // namespace

CoordFrameSnapshot FixedFrame::snapshot(const CoordFrameSnapshot &parent) const {
  const Vec2d arm = mount.position_meters.rotate(parent.orientation_rad);
  auto frame = parent;
  frame.origin_offset_meters += arm;
  frame.origin_offset_velocity_m_per_s += arm.perpendicular() * parent.angular_velocity_rad_per_s;
  frame.orientation_rad += mount.angle_rad;
  return frame;
}

CoordTransform CoordTransform::between(
    const orbit::RefFrameManager &frames,
    const CoordFrameSnapshot &source,
    const CoordFrameSnapshot &destination
) {
  if (source.origin.epoch != destination.origin.epoch) {
    throw std::invalid_argument("Coordinate frames need the same UT");
  }
  const auto offset =
      frames.offset(source.origin.frame_id, destination.origin.frame_id, source.origin.epoch);
  const Vec2d displacement = relative_origin(
      source.origin.state.position,
      destination.origin.state.position,
      offset.position,
      source.origin_offset_meters,
      destination.origin_offset_meters
  );
  const Vec2d relative_velocity = relative_origin(
      source.origin.state.velocity,
      destination.origin.state.velocity,
      offset.velocity,
      source.origin_offset_velocity_m_per_s,
      destination.origin_offset_velocity_m_per_s
  );

  CoordTransform transform;
  transform.source_origin_meters_ = displacement.rotate(-destination.orientation_rad);
  transform.source_origin_velocity_m_per_s_ =
      relative_velocity.rotate(-destination.orientation_rad) -
      transform.source_origin_meters_.perpendicular() * destination.angular_velocity_rad_per_s;
  transform.angle_rad_ = source.orientation_rad - destination.orientation_rad;
  transform.angular_velocity_rad_per_s_ =
      source.angular_velocity_rad_per_s - destination.angular_velocity_rad_per_s;
  return transform;
}

Vec2d CoordTransform::transform_point(Vec2d point_meters) const {
  return source_origin_meters_ + rotate_vector(point_meters);
}

Vec2d CoordTransform::rotate_vector(Vec2d vector) const {
  return vector.rotate(angle_rad_);
}

CoordPose CoordTransform::transform_pose(const CoordPose &pose) const {
  return {transform_point(pose.position_meters), pose.angle_rad + angle_rad_};
}

orbit::StateVectors CoordTransform::transform_motion(const orbit::StateVectors &motion) const {
  const Vec2d arm = rotate_vector(motion.position);
  return {
      source_origin_meters_ + arm,
      source_origin_velocity_m_per_s_ + rotate_vector(motion.velocity) +
          arm.perpendicular() * angular_velocity_rad_per_s_,
  };
}

CoordState CoordTransform::transform_state(const CoordState &state) const {
  const auto motion = transform_motion({state.pose.position_meters, state.velocity_m_per_s});
  return {
      {motion.position, state.pose.angle_rad + angle_rad_},
      motion.velocity,
      state.angular_velocity_rad_per_s + angular_velocity_rad_per_s_,
  };
}

orbit::StateVectors CoordFrameSnapshot::to_local(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &state
) const {
  // supply the orbital coordinates as the source anchor so close positions
  // cancel before adding any local detail
  return CoordTransform::between(frames, CoordFrameSnapshot{state}, *this).transform_motion({});
}

orbit::OrbitState CoordFrameSnapshot::from_local(
    const orbit::RefFrameManager &frames,
    const orbit::StateVectors &state,
    orbit::FrameId output_frame_id
) const {
  const CoordFrameSnapshot destination{{origin.epoch, {}, output_frame_id}};
  return {
      origin.epoch,
      CoordTransform::between(frames, *this, destination).transform_motion(state),
      output_frame_id
  };
}

} // namespace flop::world
