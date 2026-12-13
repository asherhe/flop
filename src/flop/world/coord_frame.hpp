#pragma once

#include "flop/orbit/state.hpp"

namespace flop::world {

struct CoordPose {
  Vec2d position_meters;
  double angle_rad{};
};

struct CoordState {
  CoordPose pose;
  Vec2d velocity_m_per_s;
  double angular_velocity_rad_per_s{};
};

// a coordinate frame at one UT. offsets and their velocities are expressed in
// parallel orbital axes and kept separate from the anchor for precision.
struct CoordFrameSnapshot {
  orbit::OrbitState origin;
  double orientation_rad{};
  double angular_velocity_rad_per_s{};
  Vec2d origin_offset_meters{};
  Vec2d origin_offset_velocity_m_per_s{};

  [[nodiscard]] orbit::StateVectors to_local(
      const orbit::RefFrameManager &frames, const orbit::OrbitState &state
  ) const;
  [[nodiscard]] orbit::OrbitState from_local(
      const orbit::RefFrameManager &frames,
      const orbit::StateVectors &state,
      orbit::FrameId output_frame_id
  ) const;
};

// a mount whose pose is fixed in its parent's axes
struct FixedFrame {
  CoordPose mount;

  [[nodiscard]] CoordFrameSnapshot snapshot(const CoordFrameSnapshot &parent) const;
};

// a mapping between two snapshots at the same UT, including a rebase
class CoordTransform {
public:
  [[nodiscard]] static CoordTransform between(
      const orbit::RefFrameManager &frames,
      const CoordFrameSnapshot &source,
      const CoordFrameSnapshot &destination
  );

  [[nodiscard]] Vec2d transform_point(Vec2d point_meters) const;
  [[nodiscard]] Vec2d rotate_vector(Vec2d vector) const;
  [[nodiscard]] CoordPose transform_pose(const CoordPose &pose) const;
  [[nodiscard]] orbit::StateVectors transform_motion(const orbit::StateVectors &motion) const;
  [[nodiscard]] CoordState transform_state(const CoordState &state) const;

private:
  CoordTransform() = default;

  Vec2d source_origin_meters_;
  Vec2d source_origin_velocity_m_per_s_;
  double angle_rad_{};
  double angular_velocity_rad_per_s_{};
};

} // namespace flop::world
