#include "flop/craft/newtonian.hpp"

#include "flop/craft/config.hpp"
#include "flop/math/utils.hpp"

namespace flop::craft {

CraftNewtonian::CraftNewtonian(const CraftAttitudeConfig &attitude) :
    angle_rad_(wrap_angle(attitude.angle_rad)),
    angular_momentum_kg_m2_per_s_(attitude.angular_momentum_kg_m2_per_s) {}

void CraftNewtonian::apply_force(Vec2d force_newtons, Vec2d craft_position_meters) {
  accumulated_forces_.push_back({force_newtons, craft_position_meters});
}

void CraftNewtonian::apply_torque(double torque_newton_meters) {
  accumulated_torque_newton_meters_ += torque_newton_meters;
}

void CraftNewtonian::coast(double moment_of_inertia_kg_m2, double dt_sec) noexcept {
  angular_velocity_rad_per_s_ =
      moment_of_inertia_kg_m2 > 0.0 ? angular_momentum_kg_m2_per_s_ / moment_of_inertia_kg_m2 : 0.0;
  angle_rad_ = wrap_angle(angle_rad_ + angular_velocity_rad_per_s_ * dt_sec);
}

Vec2d CraftNewtonian::apply_impulse(const MassProperties &mass, Vec2d &velocity, double dt_sec) {
  Vec2d net_force_N{};
  double net_torque_N_m = accumulated_torque_newton_meters_;
  for (const auto &applied : accumulated_forces_) {
    net_force_N += applied.force_newtons;
    const Vec2d arm = applied.craft_position_meters - mass.center_of_mass_meters;
    net_torque_N_m += arm.cross(applied.force_newtons);
  }

  if (mass.moment_of_inertia_kg_m2 > 0.0) {
    angular_momentum_kg_m2_per_s_ += net_torque_N_m * dt_sec;
    angular_velocity_rad_per_s_ = angular_momentum_kg_m2_per_s_ / mass.moment_of_inertia_kg_m2;
  } else {
    angular_velocity_rad_per_s_ = 0.0;
  }

  const Vec2d before = velocity;
  if (mass.total_mass_kg > 0.0 && net_force_N != Vec2d{}) {
    velocity += net_force_N.rotate(angle_rad_) / mass.total_mass_kg * dt_sec;
  }

  accumulated_forces_.clear();
  accumulated_torque_newton_meters_ = 0.0;
  return velocity - before;
}

} // namespace flop::craft
