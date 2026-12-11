#pragma once

#include <cmath>
#include <format>
#include <string>

namespace flop::view {

[[nodiscard]] inline std::string format_distance(double distance) {
  const double magnitude = std::abs(distance);
  const char *prefix = "";
  if (magnitude >= 1e9) {
    distance /= 1e9;
    prefix = "G";
  } else if (magnitude >= 1e6) {
    distance /= 1e6;
    prefix = "M";
  } else if (magnitude >= 1e3) {
    distance /= 1e3;
    prefix = "k";
  }
  // Unity's fixed-point display rounds midpoints away from zero.
  const double rounded = std::round(distance * 100) / 100;
  return std::format("{:.2f}{}m", rounded == 0 ? 0.0 : rounded, prefix);
}

} // namespace flop::view
