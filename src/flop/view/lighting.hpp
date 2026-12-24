#pragma once

#include <array>
#include <optional>

#include "flop/config/body_visual_config.hpp"
#include "flop/math/vec2.hpp"

namespace flop::view {

inline constexpr float solar_reference_distance_meters = 9.219544e10f; // sqrt(8.5e21) metres

// direction points toward the sun in sprite-local xy with zero z
// color is linear rgb with intensity included and the fourth component reserved as zero
// zero color means unavailable sunlight and direction defaults to +z
struct SpriteSunlight {
  std::array<float, 4> direction{0, 0, 1, 0};
  std::array<float, 4> color{};
};

// direction points toward the sun in world xy and color is linear rgb
struct Sunlight {
  std::array<float, 4> direction{0, 0, 1, 0};
  std::array<float, 4> color{};
};

struct PlanetShine {
  std::array<float, 2> direction{};
  float intensity{};
  float spread{};
};

// local direction and spread are packed separately from linear rgb intensity
struct SpritePlanetShine {
  std::array<float, 4> direction_and_spread{};
  std::array<float, 4> color{};
};

// positions are relative vectors in metres and lighting calculations use floats
// returns no shine when inputs cannot describe an illuminated body
PlanetShine compute_planet_shine(
    std::array<float, 2> body_to_sun,
    std::array<float, 2> body_to_craft,
    float body_radius,
    float authored_intensity
);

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

// attenuate sun color by transmittance along the single ray from the shaded
// point toward the sun, disregarding terrain
[[nodiscard]] Sunlight attenuate_sunlight(
    Sunlight sunlight, Vec2d body_to_point, const SunAtmosphere &atmosphere
);

class SolarExposure {
public:
  [[nodiscard]] float update(Vec2d to_sun, double ut_sec);

private:
  std::optional<double> last_ut_sec_;
  double stops_{};
};
// visibility of the sun from a craft relative to its parent body
float sun_visibility(
    Vec2d craft_to_sun, Vec2d body_to_craft, double sun_radius, double body_radius
);
SpriteSunlight to_sprite_local(const Sunlight &sunlight, double sprite_angle);

// normal-less point light response; radii and distance share the same units
double point_light_falloff(
    double distance, double inner_radius, double outer_radius, double falloff
);

} // namespace flop::view
