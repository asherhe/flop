#pragma once

#include <array>
#include <optional>

#include "flop/config/body_visual_config.hpp"
#include "flop/math/vec2.hpp"

namespace flop::view {

inline constexpr float solar_reference_distance_meters = 9.219544e10f; // sqrt(8.5e21) metres

// direction points toward the sun in world xy and color is linear rgb
struct Sunlight {
  std::array<float, 4> direction{0, 0, 1, 0};
  std::array<float, 4> color{};
};

Sunlight compute_sunlight(Vec2d to_sun);

// extinction derived from the same prepared coefficients used for haze
struct SunAtmosphere {
  double radius_meters{};
  double height_meters{};
  double rayleigh_height_meters{};
  double mie_height_meters{};
  // extinction coefficients per meter, linear rgb
  std::array<float, 3> rayleigh{};
  std::array<float, 3> mie{};
};

[[nodiscard]] std::optional<SunAtmosphere> sun_atmosphere(
    const config::BodyVisualConfig &visual, double radius_meters
);

class SolarExposure {
public:
  [[nodiscard]] float update(Vec2d to_sun, double ut_sec);

private:
  std::optional<double> last_ut_sec_;
  double stops_{};
};
} // namespace flop::view
