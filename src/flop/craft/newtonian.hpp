#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "flop/craft/resources.hpp"
#include "flop/math/vec2.hpp"

namespace flop::craft {

struct CraftAttitudeConfig;
class Part;

// a load addressed by installation index within one craft
struct PartLoad {
  std::size_t part_index;
  Vec2d point_in_part_meters;
  Vec2d force_in_part_newtons;
  double torque_newton_meters;
};

// Rigid-body attitude and momentum, with loads accumulated for an endpoint impulse.
class CraftNewtonian {
public:
  CraftNewtonian() = default;
  explicit CraftNewtonian(const CraftAttitudeConfig &attitude);

  // angle of the craft's local +x axis counterclockwise from the frame +x axis
  [[nodiscard]] double angle_rad() const noexcept { return angle_rad_; }
  // spin angular momentum about the center of mass, in kg*m^2/s
  [[nodiscard]] double angular_momentum_kg_m2_per_s() const noexcept {
    return angular_momentum_kg_m2_per_s_;
  }
  // angular velocity about the center of mass, in rad/s. zero when the moment of
  // inertia from the last step was zero.
  [[nodiscard]] double angular_velocity_rad_per_s() const noexcept {
    return angular_velocity_rad_per_s_;
  }

  // address the part by installation index. the point and force are both part-local
  void apply_force_at_part(
      std::size_t part_index, Vec2d point_in_part_meters, Vec2d force_in_part_newtons
  );
  void apply_torque_at_part(std::size_t part_index, double torque_newton_meters);

  // a caller supplying another solver can consume the same part loads
  [[nodiscard]] std::span<const PartLoad> pending_part_loads() const noexcept {
    return accumulated_loads_;
  }
  // the same loads, mutable, so a prepared load can be resampled to the
  // interval that actually commits before a solver consumes it
  [[nodiscard]] std::span<PartLoad> mutable_pending_part_loads() noexcept {
    return accumulated_loads_;
  }
  void clear_part_loads() noexcept;
  void discard_prepared_part_loads() noexcept;

  // Record the attitude and momentum supplied by the local solver.
  void set_solved_attitude(
      double angle_rad, double angular_velocity_rad_per_s, double angular_momentum_kg_m2_per_s
  ) noexcept;

  // Coast the attitude using the inertia and angular momentum before actuation.
  void coast(double moment_of_inertia_kg_m2, double dt_sec) noexcept;

  // Apply the accumulated loads using the post-draw mass and coasted attitude.
  // Returns the change to velocity. A subdivided interval can retain the
  // forces and torques for application over its remaining duration.
  Vec2d apply_impulse(
      std::span<const Part> parts,
      const MassProperties &mass,
      Vec2d &velocity,
      double dt_sec,
      bool retain_loads = false
  );

private:
  friend class Craft;

  std::size_t prepared_load_begin_{};
  std::size_t prepared_load_end_{};
  double angle_rad_{};
  double angular_momentum_kg_m2_per_s_{};
  double angular_velocity_rad_per_s_{};
  std::vector<PartLoad> accumulated_loads_;
};

} // namespace flop::craft
