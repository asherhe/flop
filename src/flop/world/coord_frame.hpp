#pragma once

#include <memory>
#include <optional>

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
      const orbit::OriginHierarchy &origins, const orbit::OrbitState &state
  ) const;
  [[nodiscard]] orbit::OrbitState from_local(
      const orbit::OriginHierarchy &origins,
      const orbit::StateVectors &state,
      orbit::OriginId output_origin_id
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
      const orbit::OriginHierarchy &origins,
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

// a gravity query keeps the small offset separate from the orbital anchor
// the offset and result use the parallel orbital axes; primary selects the gravity source
struct GravityPoint {
  orbit::OrbitState anchor;
  Vec2d offset_meters;
  orbit::OriginId primary_origin_id{};
};

// implemented by the world gravity model; failures must not be reported as zero gravity
class GravityField {
public:
  virtual ~GravityField() = default;
  [[nodiscard]] virtual Vec2d acceleration_m_per_s2(const GravityPoint &point) const = 0;
  // gravity at point + displacement minus gravity at point, in orbital axes
  [[nodiscard]] virtual Vec2d differential_acceleration_m_per_s2(
      const GravityPoint &point, Vec2d displacement_meters
  ) const = 0;
};

// immutable data for one committed interval, shared by all its consumers
class CoordFrameStep {
public:
  virtual ~CoordFrameStep() = default;
  [[nodiscard]] virtual CoordFrameSnapshot begin() const = 0;
  // the end snapshot is after the optional endpoint rebase
  [[nodiscard]] virtual CoordFrameSnapshot end() const = 0;
  [[nodiscard]] virtual std::optional<CoordTransform> rebase() const = 0;

  // input state and result are in the moving frame's axes before endpoint rebase;
  // ut_sec is within [begin.origin.epoch, end.origin.epoch]. the result includes
  // both selected gravity and frame-induced effects; callers must not add either twice.
  // unsupported gravity or frame motion is an error, not an implicit zero.
  [[nodiscard]] virtual Vec2d effective_acceleration_m_per_s2(
      double ut_sec, const orbit::StateVectors &local_state, const GravityField &gravity
  ) const = 0;
};

// a live coordinate frame; its owner advances it before consumers sample it
class CoordFrame {
public:
  virtual ~CoordFrame() = default;

  // returns the latest committed state by value, including its simulation time
  [[nodiscard]] virtual CoordFrameSnapshot snapshot() const = 0;

  // null before the first committed step; retained steps stay valid after later updates
  [[nodiscard]] virtual std::shared_ptr<const CoordFrameStep> last_step() const = 0;
};

// identifies a live frame without extending its owner's lifetime
class CoordFrameHandle {
public:
  CoordFrameHandle() = default;
  explicit CoordFrameHandle(const std::shared_ptr<const CoordFrame> &frame) : frame_(frame) {}

  // resolve immediately before use; the returned borrow keeps the frame alive
  [[nodiscard]] std::shared_ptr<const CoordFrame> lock() const noexcept { return frame_.lock(); }

  friend bool operator==(const CoordFrameHandle &left, const CoordFrameHandle &right) noexcept {
    return !left.frame_.owner_before(right.frame_) && !right.frame_.owner_before(left.frame_);
  }

private:
  std::weak_ptr<const CoordFrame> frame_;
};

// pose-driven visual frame; its owner commits snapshots after advancing the world
// it deliberately ignores gravity and apparent acceleration
class FixedCoordFrame final : public CoordFrame {
public:
  explicit FixedCoordFrame(CoordFrameSnapshot initial) : snapshot_(initial) {}

  // commits a strictly later state and optionally transforms endpoint coordinates
  void commit(CoordFrameSnapshot next, std::optional<CoordTransform> rebase = {});
  [[nodiscard]] CoordFrameSnapshot snapshot() const override { return snapshot_; }
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> last_step() const override { return step_; }

private:
  CoordFrameSnapshot snapshot_;
  std::shared_ptr<const CoordFrameStep> step_;
};

} // namespace flop::world
