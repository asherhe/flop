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
    return {
        document.required("name").nonempty_string(),
        radius.checked_finite(radius.positive_double() * 1000),
        document.required("surface_gravity").positive_double(),
        tidal_locked ? 0.0 : day_length.checked_finite(day_length.positive_double() * 3600),
        std::move(orbit),
        tidal_locked,
    };
  }
};

} // namespace flop::config
