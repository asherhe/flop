#pragma once

#include <optional>
#include <string>

namespace flop::world {

struct OrbitResonance {
  std::string body;
  double period_ratio;
};

struct BodyOrbitConfig {
  // the body this one is orbiting around
  std::string parent_name;
  double semimajor_axis_meters;
  double eccentricity;
  double longitude_periapsis_rad;
  double epoch_mean_anomaly_rad;
  double epoch_sec;
  std::optional<OrbitResonance> resonance;
};

struct AtmosphereConfig {
  double datum_pressure_pascals;
  double scale_height_meters;
  double extent_meters;
};

struct BodyConfig {
  // display name and unique identifier for body
  std::string name;
  double radius_meters;
  double surface_gravity_m_per_s2;
  double day_length_sec;
  // not given for root body
  std::optional<BodyOrbitConfig> orbit;
  bool tidal_locked = false;
  std::optional<AtmosphereConfig> atmosphere{};
};

} // namespace flop::world
