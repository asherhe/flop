#pragma once

#include <cmath>

#include "flop/math/vec2.hpp"

namespace flop::world {

struct Atmosphere {
  double datum_pressure_pascals;
  double scale_height_meters;
  double datum_gravity_m_per_s2;
  double extent_meters;

  [[nodiscard]] double pressure_pascals(double altitude_meters) const noexcept {
    return altitude_meters < extent_meters
               ? datum_pressure_pascals * std::exp(-altitude_meters / scale_height_meters)
               : 0.0;
  }

  [[nodiscard]] double density_kg_per_m3(double altitude_meters) const noexcept {
    return pressure_pascals(altitude_meters) / (datum_gravity_m_per_s2 * scale_height_meters);
  }
};

} // namespace flop::world
