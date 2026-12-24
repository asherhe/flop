#include "flop/view/lighting.hpp"

#include <algorithm>
#include <cmath>

namespace flop::view {
Sunlight compute_sunlight(Vec2d to_sun) {
  Sunlight result;

  const auto x = static_cast<float>(to_sun.x);
  const auto y = static_cast<float>(to_sun.y);
  const float distance = std::hypot(x, y);
  if (!(distance > 0.0f) || !std::isfinite(distance)) return result;

  result.direction = {x / distance, y / distance, 0, 0};

  // dividing before squaring avoids overflowing float at ordinary orbital distances
  const float ratio = solar_reference_distance_meters / distance;
  const float intensity = ratio * ratio;
  if (!std::isfinite(intensity)) return Sunlight{};
  result.color = {intensity, intensity, intensity, 0};
  return result;
}

std::optional<SunAtmosphere> sun_atmosphere(
    const config::BodyVisualConfig &visual, double radius_meters
) {
  if (!visual.atmosphere || !(radius_meters > 0.0)) return std::nullopt;
  const auto &config = *visual.atmosphere;
  const auto &scattering = config.scattering;
  SunAtmosphere result;
  result.radius_meters = radius_meters;
  result.height_meters = config.height_meters;
  result.rayleigh_height_meters = scattering.rayleigh_height_meters;
  result.mie_height_meters = scattering.mie_height_meters;
  for (std::size_t i = 0; i < result.mie.size(); ++i) {
    result.rayleigh[i] = scattering.rayleigh[i];
    result.mie[i] = scattering.mie_scattering[i] + scattering.mie_absorption[i];
  }
  return result;
}

float SolarExposure::update(Vec2d to_sun, double ut_sec) {
  constexpr double compensation = 0.7;
  constexpr double min_stops = -8.0;
  constexpr double max_stops = 3.0;
  constexpr double adaptation_time_sec = 2.0;
  const double distance = to_sun.length();
  const double target =
      distance > 0.0 && std::isfinite(distance)
          ? std::clamp(
                2.0 * compensation * std::log2(distance / solar_reference_distance_meters),
                min_stops,
                max_stops
            )
          : 0.0;
  if (!last_ut_sec_ || ut_sec < *last_ut_sec_) {
    stops_ = target;
  } else {
    const double elapsed = ut_sec - *last_ut_sec_;
    stops_ += (target - stops_) * -std::expm1(-elapsed / adaptation_time_sec);
  }
  last_ut_sec_ = ut_sec;
  return static_cast<float>(stops_);
}

} // namespace flop::view
