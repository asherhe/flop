#pragma once

#include <optional>
#include <utility>

#include "flop/config/decode/body_orbit.hpp"
#include "flop/config/load.hpp"
#include "flop/world/body_config.hpp"

namespace flop::config {

template <> struct ConfigDecoder<world::BodyConfig> {
  [[nodiscard]] static world::BodyConfig decode(const ConfigView &document) {
    const auto orbit_field = document.required("orbit");
    std::optional<world::BodyOrbitConfig> orbit;
    if (orbit_field.type() == YAML::NodeType::Map) {
      orbit = ConfigDecoder<world::BodyOrbitConfig>::decode(orbit_field);
    } else if (orbit_field.as<bool>()) {
      orbit_field.fail(orbit_field.mark(), "Root body orbit must be false");
    }
    const auto radius = document.required("radius");
    const auto day_length = document.required("day_length");
    const bool tidal_locked = day_length.type() == YAML::NodeType::Scalar &&
                              day_length.as<std::string>() == "tidal_locked";
    if (tidal_locked && !orbit) {
      day_length.fail(day_length.mark(), "A tidally locked body must have an orbit");
    }
    std::optional<world::AtmosphereConfig> atmosphere;
    if (const auto air = document.optional("atmosphere")) {
      if (air->type() == YAML::NodeType::Map) {
        constexpr double pascals_per_atm = 101325.0;
        const auto pressure = air->required("sea_level_pressure");
        const auto scale_height = air->required("scale_height");
        const auto extent = air->required("height");
        atmosphere = world::AtmosphereConfig{
            pressure.checked_finite(pressure.positive_double() * pascals_per_atm),
            scale_height.checked_finite(scale_height.positive_double() * 1000),
            extent.checked_finite(extent.positive_double() * 1000),
        };
      } else if (air->as<bool>()) {
        air->fail(air->mark(), "Atmosphere must be a mapping or false");
      }
    }
    return {
        document.required("name").nonempty_string(),
        radius.checked_finite(radius.positive_double() * 1000),
        document.required("surface_gravity").positive_double(),
        tidal_locked ? 0.0 : day_length.checked_finite(day_length.positive_double() * 3600),
        std::move(orbit),
        tidal_locked,
        atmosphere,
    };
  }
};

} // namespace flop::config
