#pragma once

#include <vector>

#include "flop/craft/resources.hpp"
#include "flop/math/vec2.hpp"

namespace flop::craft {

struct CraftAttitudeConfig;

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

  // accumulate a force, in newtons, applied at a point in craft space (meters).
  // the point is kept so the torque arm can be resolved against the step's
  // center-of-mass snapshot.
  void apply_force(Vec2d force_newtons, Vec2d craft_position_meters);
  // accumulate a pure torque about the center of mass, in newton-meters
  void apply_torque(double torque_newton_meters);

  // Coast the attitude using the inertia and angular momentum before actuation.
  void coast(double moment_of_inertia_kg_m2, double dt_sec) noexcept;

  // Apply the accumulated loads using the post-draw mass and coasted attitude.
  // Returns the actual change to velocity and clears the loads.
  Vec2d apply_impulse(const MassProperties &mass, Vec2d &velocity, double dt_sec);

private:
  struct AppliedForce {
    Vec2d force_newtons;
    Vec2d craft_position_meters;
  };

  double angle_rad_{};
  double angular_momentum_kg_m2_per_s_{};
  double angular_velocity_rad_per_s_{};
  std::vector<AppliedForce> accumulated_forces_;
  double accumulated_torque_newton_meters_{};
};

} // namespace flop::craft
