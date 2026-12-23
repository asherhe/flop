#pragma once

#include "flop/math/vec2.hpp"
#include "flop/orbit/state.hpp"

namespace flop::craft {

enum class VelocityReference { orbital, surface };

enum class AutoSteerMode { manual, prograde, retrograde, radial_out, radial_in, maneuver };

struct AutoSteerDirections {
  Vec2d prograde;
  Vec2d radial_out;
};

[[nodiscard]] inline AutoSteerDirections auto_steer_directions(
    Vec2d native_velocity, int orbital_orientation
) {
  const auto basis = orbit::steering_basis(native_velocity, orbital_orientation);
  // At rest use up for radial out and its clockwise perpendicular for prograde.
  // For a radial trajectory with velocity, use its counterclockwise perpendicular.
  const Vec2d prograde = basis.prograde.value_or(Vec2d{1.0, 0.0});
  return {prograde, basis.radial_out.value_or(prograde.perpendicular())};
}

} // namespace flop::craft
