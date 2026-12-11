#pragma once

#include <cmath>
#include <numbers>

namespace flop {

[[nodiscard]] inline bool positive_finite(double value) {
  return std::isfinite(value) && value > 0;
}

// wrap an angle into [0, 2*pi)
[[nodiscard]] inline double wrap_angle(double angle_rad) {
  constexpr double TWO_PI = 2.0 * std::numbers::pi;
  double wrapped = std::fmod(angle_rad, TWO_PI);
  if (wrapped < 0.0) {
    wrapped += TWO_PI;
  }
  return wrapped;
}


// Signed turn from one angle to the other, with +pi at the half-turn.
[[nodiscard]] inline double shortest_angle_delta(double from, double to) {
  const double delta = wrap_angle(to - from);
  return delta > std::numbers::pi ? delta - 2.0 * std::numbers::pi : delta;
}

} // namespace flop
