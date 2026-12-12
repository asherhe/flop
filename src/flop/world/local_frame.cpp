#include "flop/world/local_frame.hpp"

#include <stdexcept>

#include "flop/orbit/ref_frame.hpp"

namespace flop::world {

orbit::StateVectors LocalFrameSnapshot::to_local(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &state
) const {
  if (state.epoch != origin.epoch) {
    throw std::invalid_argument("Local frame and state need the same UT");
  }
  const auto offset = frames.offset(state.frame_id, origin.frame_id, origin.epoch);
  const auto position =
      ((state.state.position - origin.state.position) + offset.position).rotate(-orientation_rad);
  const auto velocity =
      ((state.state.velocity - origin.state.velocity) + offset.velocity).rotate(-orientation_rad);
  return {position, velocity - position.perpendicular() * angular_velocity_rad_per_s};
}

orbit::OrbitState LocalFrameSnapshot::from_local(
    const orbit::RefFrameManager &frames,
    const orbit::StateVectors &state,
    orbit::FrameId output_frame_id
) const {
  const auto offset = frames.offset(origin.frame_id, output_frame_id, origin.epoch);
  const auto velocity =
      state.velocity + state.position.perpendicular() * angular_velocity_rad_per_s;
  return {
      origin.epoch,
      {(origin.state.position + offset.position) + state.position.rotate(orientation_rad),
       (origin.state.velocity + offset.velocity) + velocity.rotate(orientation_rad)},
      output_frame_id,
  };
}

} // namespace flop::world
