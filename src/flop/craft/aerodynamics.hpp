#pragma once

#include "flop/craft/parts/config.hpp"

namespace flop::craft {

struct AerodynamicLoad {
  Vec2d force_newtons;
  double torque_newton_meters;
};

// velocity and force use the same axes as the authored part. the angular velocity
// is relative to corotating air, so a parked craft has neither drag nor damping.
[[nodiscard]] inline AerodynamicLoad aerodynamic_load(
    const AeroConfig &aero,
    double density_kg_per_m3,
    Vec2d velocity_in_part_m_per_s,
    double angular_velocity_rad_per_s
) noexcept {
  const double axial_speed_m_per_s = velocity_in_part_m_per_s.dot(aero.axis);
  const Vec2d axial_velocity_m_per_s = aero.axis * axial_speed_m_per_s;
  const Vec2d transverse_velocity_m_per_s = velocity_in_part_m_per_s - axial_velocity_m_per_s;
  const double axial_area_m2 = axial_speed_m_per_s >= 0 ? aero.axial_front_m2 : aero.axial_rear_m2;
  return {
      (axial_area_m2 * axial_velocity_m_per_s + aero.transverse_m2 * transverse_velocity_m_per_s) *
          (-0.5 * density_kg_per_m3 * velocity_in_part_m_per_s.length()),
      -density_kg_per_m3 * aero.angular_damping_m5_per_s * angular_velocity_rad_per_s,
  };
}

} // namespace flop::craft
