#include "flop/world/local_frame.hpp"

#include <stdexcept>

#include "flop/orbit/ref_frame.hpp"

namespace flop::world {
namespace {

// retain the rounding error of the first subtraction when the offset cancels it.
double relative_component(double value, double origin, double offset) {
  const double difference = value - origin;
  const double recovered_origin = difference - value;
  const double error = (value - (difference - recovered_origin)) - (origin + recovered_origin);
  return (difference + offset) + error;
}

Vec2d relative_vector(Vec2d value, Vec2d origin, Vec2d offset) {
  return {
      relative_component(value.x, origin.x, offset.x),
      relative_component(value.y, origin.y, offset.y)
  };
}

} // namespace

orbit::StateVectors LocalFrameSnapshot::to_local(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &state
) const {
  if (state.epoch != origin.epoch) {
    throw std::invalid_argument("Local frame and state need the same UT");
  }
  const auto offset = frames.offset(state.frame_id, origin.frame_id, origin.epoch);
  const auto position =
      relative_vector(state.state.position, origin.state.position, offset.position)
          .rotate(-orientation_rad);
  const auto velocity =
      relative_vector(state.state.velocity, origin.state.velocity, offset.velocity)
          .rotate(-orientation_rad);
  return {
      position - origin_offset_meters,
      velocity - position.perpendicular() * angular_velocity_rad_per_s,
  };
}

orbit::OrbitState LocalFrameSnapshot::from_local(
    const orbit::RefFrameManager &frames,
    const orbit::StateVectors &state,
    orbit::FrameId output_frame_id
) const {
  const auto offset = frames.offset(origin.frame_id, output_frame_id, origin.epoch);
  const auto position = state.position + origin_offset_meters;
  const auto velocity = state.velocity + position.perpendicular() * angular_velocity_rad_per_s;
  return {
      origin.epoch,
      {(origin.state.position + offset.position) + position.rotate(orientation_rad),
       (origin.state.velocity + offset.velocity) + velocity.rotate(orientation_rad)},
      output_frame_id,
  };
}

} // namespace flop::world
