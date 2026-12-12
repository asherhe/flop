#pragma once

#include "flop/orbit/state.hpp"

namespace flop::world {

// a local coordinate system at one UT, with its origin in an orbital frame.
// orientation rotates local axes into the parallel orbital axes.
struct LocalFrameSnapshot {
  orbit::OrbitState origin;
  double orientation_rad{};
  double angular_velocity_rad_per_s{};
  // a fixed displacement in local axes, kept separate from the orbital position
  Vec2d origin_offset_meters{};

  [[nodiscard]] orbit::StateVectors to_local(
      const orbit::RefFrameManager &frames, const orbit::OrbitState &state
  ) const;

  [[nodiscard]] orbit::OrbitState from_local(
      const orbit::RefFrameManager &frames,
      const orbit::StateVectors &state,
      orbit::FrameId output_frame_id
  ) const;
};

} // namespace flop::world
