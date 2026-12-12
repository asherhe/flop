#pragma once

#include <numbers>
#include <charconv>
#include <utility>

#include "flop/config/load.hpp"
#include "flop/world/body_config.hpp"

namespace flop::config {

template <> struct ConfigDecoder<world::BodyOrbitConfig> {
  [[nodiscard]] static world::BodyOrbitConfig decode(const ConfigView &document) {
    auto parent_name = document.required("parent").nonempty_string();
    const auto eccentricity_field = document.required("eccentricity");
    const auto eccentricity = eccentricity_field.as<double>();
    if (eccentricity < 0 || eccentricity >= 1) {
      eccentricity_field.fail(eccentricity_field.mark(), "Body orbit must be bound");
    }
    const auto semimajor_axis = document.optional("semimajor_axis");
    const auto resonance_field = document.optional("resonance");
    if (semimajor_axis.has_value() == resonance_field.has_value()) {
      document.fail(document.mark(), "Specify exactly one of semimajor_axis and resonance");
    }
    double axis = 0;
    std::optional<world::OrbitResonance> resonance;
    if (semimajor_axis) {
      axis = semimajor_axis->checked_finite(semimajor_axis->positive_double() * 1000);
    } else {
      const auto ratio_field = resonance_field->required("period_ratio");
      const auto ratio = ratio_field.as<std::string>();
      const auto separator = ratio.find_first_of(":/");
      unsigned long long numerator = 0, denominator = 0;
      if (separator == std::string::npos) ratio_field.fail(ratio_field.mark(), "Expected a positive integer ratio such as 2:1");
      const auto first = std::from_chars(ratio.data(), ratio.data() + separator, numerator);
      const auto second = std::from_chars(ratio.data() + separator + 1, ratio.data() + ratio.size(), denominator);
      if (first.ec != std::errc{} || first.ptr != ratio.data() + separator || second.ec != std::errc{} || second.ptr != ratio.data() + ratio.size() || numerator == 0 || denominator == 0)
        ratio_field.fail(ratio_field.mark(), "Expected a positive integer ratio such as 2:1");
      resonance = world::OrbitResonance{resonance_field->required("body").nonempty_string(), static_cast<double>(numerator) / static_cast<double>(denominator)};
    }
    const auto longitude = document.required("longitude_periapsis");
    const auto mean_anomaly = document.required("epoch_mean_anom");
    return {
        std::move(parent_name),
        axis,
        eccentricity,
        longitude.checked_finite(longitude.as<double>() * (std::numbers::pi / 180)),
        mean_anomaly.checked_finite(mean_anomaly.as<double>() * (std::numbers::pi / 180)),
        document.required("epoch_time").as<double>(),
        std::move(resonance),
    };
  }
};

} // namespace flop::config
