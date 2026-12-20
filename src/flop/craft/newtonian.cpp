#include "flop/craft/newtonian.hpp"

#include <stdexcept>

#include "flop/craft/config.hpp"
#include "flop/craft/parts/part.hpp"
#include "flop/math/utils.hpp"

namespace flop::craft {

CraftNewtonian::CraftNewtonian(const CraftAttitudeConfig &attitude) :
    angle_rad_(wrap_angle(attitude.angle_rad)),
    angular_momentum_kg_m2_per_s_(attitude.angular_momentum_kg_m2_per_s) {}

void CraftNewtonian::apply_force_at_part(
    std::size_t part_index, Vec2d point_in_part_meters, Vec2d force_in_part_newtons
) {
  accumulated_loads_.push_back({part_index, point_in_part_meters, force_in_part_newtons, 0.0});
}

void CraftNewtonian::apply_torque_at_part(std::size_t part_index, double torque_newton_meters) {
  accumulated_loads_.push_back({part_index, {}, {}, torque_newton_meters});
}

void CraftNewtonian::set_solved_attitude(
    double angle_rad, double angular_velocity_rad_per_s, double angular_momentum_kg_m2_per_s
) noexcept {
  angle_rad_ = wrap_angle(angle_rad);
  angular_velocity_rad_per_s_ = angular_velocity_rad_per_s;
  angular_momentum_kg_m2_per_s_ = angular_momentum_kg_m2_per_s;
}

void CraftNewtonian::coast(double moment_of_inertia_kg_m2, double dt_sec) noexcept {
  angular_velocity_rad_per_s_ =
      moment_of_inertia_kg_m2 > 0.0 ? angular_momentum_kg_m2_per_s_ / moment_of_inertia_kg_m2 : 0.0;
  angle_rad_ = wrap_angle(angle_rad_ + angular_velocity_rad_per_s_ * dt_sec);
}

Vec2d CraftNewtonian::apply_impulse(
    std::span<const Part> parts,
    const MassProperties &mass,
    Vec2d &velocity,
    double dt_sec,
    bool retain_loads
) {
  Vec2d net_force_N{};
  double net_torque_N_m{};
  for (const auto &load : accumulated_loads_) {
    if (load.part_index >= parts.size()) throw std::out_of_range("Invalid part load index");
    const Part &part = parts[load.part_index];
    const Vec2d force_newtons = load.force_in_part_newtons.rotate(part.angle_rad);
    const Vec2d arm = (part.position_meters - mass.center_of_mass_meters) +
                      load.point_in_part_meters.rotate(part.angle_rad);
    net_force_N += force_newtons;
    net_torque_N_m += load.torque_newton_meters + arm.cross(force_newtons);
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

  if (!retain_loads) clear_part_loads();
  return velocity - before;
}

void CraftNewtonian::clear_part_loads() noexcept {
  accumulated_loads_.clear();
  prepared_load_begin_ = prepared_load_end_ = 0;
}

void CraftNewtonian::discard_prepared_part_loads() noexcept {
  const auto begin = accumulated_loads_.begin();
  accumulated_loads_.erase(begin + prepared_load_begin_, begin + prepared_load_end_);
  prepared_load_begin_ = prepared_load_end_ = 0;
}

} // namespace flop::craft
