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

[[nodiscard]] inline std::string format_approach_eta(double seconds) {
  if (!std::isfinite(seconds)) return {};
  if (seconds <= 0) return "Now";

  const double remaining = std::ceil(seconds);
  const double minutes = std::floor(remaining / 60);
  const double hours = std::floor(minutes / 60);
  const double days = std::floor(hours / 24);
  if (days >= 1) return std::format("in {:.0f}d {:.0f}h", days, std::fmod(hours, 24));
  if (hours >= 1) return std::format("in {:.0f}h {:.0f}m", hours, std::fmod(minutes, 60));
  if (minutes >= 1) return std::format("in {:.0f}m {:.0f}s", minutes, std::fmod(remaining, 60));
  return std::format("in {:.0f}s", remaining);
}

} // namespace flop::view
