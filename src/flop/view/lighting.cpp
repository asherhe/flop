#include "flop/view/lighting.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

namespace flop::view {
namespace {
constexpr float solar_reference_distance_meters = 9.219544e10f; // sqrt(8.5e21) metres
} // namespace

double point_light_falloff(
    double distance, double inner_radius, double outer_radius, double falloff
) {
  if (!(outer_radius > 0.0) || distance >= outer_radius) return 0.0;
  if (distance <= inner_radius) return 1.0;
  const double t = (distance - inner_radius) / (outer_radius - inner_radius);
  const double u = t + falloff * t * (1.0 - t);
  return 1.0 - u * u * (3.0 - 2.0 * u);
}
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
  const auto number = [&](const char *name, double fallback) {
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return fallback;
    const double value = YAML::Load(field->second.value).as<double>();
    if (!std::isfinite(value)) throw std::runtime_error(std::string("invalid atmosphere ") + name);
    return value;
  };
  const auto coefficient = [&](const char *name) {
    std::array<float, 3> result{};
    const auto field = config.material.properties.find(name);
    if (field == config.material.properties.end()) return result;
    const auto values = YAML::Load(field->second.value);
    if (!values.IsSequence() || values.size() < 3)
      throw std::runtime_error(std::string("expected three atmosphere coefficients for ") + name);
    for (int i = 0; i < 3; ++i) {
      const double value = values[i].as<double>();
      if (!std::isfinite(value) || value < 0.0)
        throw std::runtime_error(std::string("invalid atmosphere coefficient for ") + name);
      result[i] = static_cast<float>(value * config.sea_level_pressure_atm);
    }
    return result;
  };
  SunAtmosphere result;
  result.radius_meters = radius_meters;
  result.height_meters = config.height_meters;
  result.rayleigh_height_meters =
      std::max(1.0, number("_RayleighScaleHeight", config.scale_height_meters));
  result.mie_height_meters =
      std::max(1.0, number("_MieScaleHeight", config.scale_height_meters));
  result.rayleigh = coefficient("_RayleighScatteringCoeff");
  const auto mie_scattering = coefficient("_MieScatteringCoeff");
  const auto mie_absorption = coefficient("_MieAbsorptionCoeff");
  for (int i = 0; i < 3; ++i) result.mie[i] = mie_scattering[i] + mie_absorption[i];
  return result;
}

Sunlight attenuate_sunlight(
    Sunlight sunlight, Vec2d body_to_point, const SunAtmosphere &atmosphere
) {
  const Vec2d direction{sunlight.direction[0], sunlight.direction[1]};
  const double radius = atmosphere.radius_meters;
  const double shell = radius + atmosphere.height_meters;
  if (!(direction.length() > 0.0) || !(radius > 0.0) || !(atmosphere.height_meters > 0.0))
    return sunlight;
  // closest approach of the sun ray to the body center
  const double projection = -(body_to_point.x * direction.x + body_to_point.y * direction.y);
  const double impact_squared =
      std::max(0.0, body_to_point.dot(body_to_point) - projection * projection);
  if (projection > 0.0 && impact_squared < radius * radius) {
    // the body itself blocks the sun along this ray
    sunlight.color = {};
    return sunlight;
  }
  const double shell_squared = shell * shell;
  if (impact_squared >= shell_squared) return sunlight;
  const double half_chord = std::sqrt(shell_squared - impact_squared);
  const double begin = std::max(0.0, -projection - half_chord);
  const double end = -projection + half_chord;
  if (!(end > begin)) return sunlight;
  // integrate density along the ray with samples concentrated near the shaded
  // point, where density changes fastest
  constexpr int samples = 64;
  double rayleigh_column = 0.0;
  double mie_column = 0.0;
  const double span = end - begin;
  for (int i = 0; i < samples; ++i) {
    const double u0 = static_cast<double>(i) / samples;
    const double u1 = static_cast<double>(i + 1) / samples;
    const double u = 0.5 * (u0 + u1);
    const double distance = begin + span * u * u;
    const double segment = span * (u1 * u1 - u0 * u0);
    const Vec2d point = body_to_point + direction * distance;
    const double altitude = std::max(0.0, point.length() - radius);
    rayleigh_column += std::exp(-altitude / atmosphere.rayleigh_height_meters) * segment;
    mie_column += std::exp(-altitude / atmosphere.mie_height_meters) * segment;
  }
  for (int channel = 0; channel < 3; ++channel) {
    const double tau = atmosphere.rayleigh[channel] * rayleigh_column +
                       atmosphere.mie[channel] * mie_column;
    sunlight.color[channel] *= static_cast<float>(std::exp(-tau));
  }
  return sunlight;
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

float sun_visibility(
    Vec2d craft_to_sun, Vec2d body_to_craft, double sun_radius, double body_radius
) {
  const auto [sx, sy] = craft_to_sun;
  const auto [x, y] = body_to_craft;
  const double distance = std::hypot(sx, sy);
  if (!(distance > 0) || !std::isfinite(distance) || !std::isfinite(x) || !std::isfinite(y) ||
      !(sun_radius > 0) || !(body_radius > 0) || !std::isfinite(sun_radius) ||
      !std::isfinite(body_radius))
    return 1.0f;
  const double ux = sx / distance, uy = sy / distance;
  // find the closest point on the ray from the craft toward the sun
  const double t = std::max(-(ux * x + uy * y), 0.0);
  const double altitude = std::hypot(x + t * ux, y + t * uy) - body_radius;
  const double apparent_radius = (sun_radius / distance) * t;
  // at zero projected sun size use a hard horizon and define its boundary as half visible
  if (!(apparent_radius > 0)) return altitude > 0 ? 1.0f : (altitude < 0 ? 0.0f : 0.5f);
  const double h = std::clamp(altitude / apparent_radius, -1.0, 1.0);
  // the area of visible sun disk (in apparent radii) is the integral of 2 sqrt(1 - x^2) from -1 to
  // h
  return static_cast<float>(
      0.5 + (h * std::sqrt(std::max(0.0, 1.0 - h * h)) + std::asin(h)) / std::numbers::pi
  );
}

SpriteSunlight to_sprite_local(const Sunlight &sunlight, double sprite_angle) {
  const auto angle = static_cast<float>(sprite_angle);
  if (!std::isfinite(angle)) return {};
  const float c = std::cos(angle), s = std::sin(angle);
  const float x = sunlight.direction[0], y = sunlight.direction[1];
  return {
      {c * x + s * y, -s * x + c * y, sunlight.direction[2], sunlight.direction[3]}, sunlight.color
  };
}

PlanetShine compute_planet_shine(
    std::array<float, 2> body_to_sun,
    std::array<float, 2> body_to_craft,
    float body_radius,
    float authored_intensity
) {
  // based on the ksp planetshine mod
  //
  PlanetShine result;

  const float sun_distance = std::hypot(body_to_sun[0], body_to_sun[1]);
  const float distance = std::hypot(body_to_craft[0], body_to_craft[1]);
  if (!(sun_distance > 0) || !(distance > 0) || !(body_radius > 0) || !(authored_intensity > 0) ||
      !std::isfinite(sun_distance) || !std::isfinite(distance) || !std::isfinite(body_radius) ||
      !std::isfinite(authored_intensity))
    return result;

  // shrink the body slightly to avoid numerical issues
  const float radius = body_radius * 0.999f;

  // directions from the body center to the sun and craft
  const float sx = body_to_sun[0] / sun_distance, sy = body_to_sun[1] / sun_distance;
  const float ox = body_to_craft[0] / distance, oy = body_to_craft[1] / distance;

  // estimate the visible surface using similar triangles and clamp low altitudes
  const float visible = std::max(distance - radius, 1.0f) / distance;

  // fraction of the visible surface illuminated by the sun
  const float signed_angle = std::atan2(sx * oy - sy * ox, sx * ox + sy * oy);
  const float angle = std::abs(signed_angle);
  constexpr float pi = std::numbers::pi_v<float>;
  const float fraction = std::clamp((pi / 2 + 1 + visible - angle) / (2 * visible), 0.0f, 1.0f);

  // angle from the craft to the average center of the illuminated surface
  const float average = (pi / 2 * visible) * (1 - fraction * (1 - angle / pi));

  // diffuse reflection reduction includes unity's artistic 0.3 brightness boost
  const float angle_effect = std::clamp(1.3f - (angle - average) / (pi / 2), 0.0f, 1.0f);

  // direction from the craft to the average source of reflected light
  const float rotation = signed_angle > 0 ? -average : (signed_angle < 0 ? average : 0.0f);
  const float c = std::cos(rotation), s = std::sin(rotation);
  const float dx = radius * (c * ox - s * oy) - body_to_craft[0];
  const float dy = radius * (s * ox + c * oy) - body_to_craft[1];
  const float light_distance = std::hypot(dx, dy);
  if (!(light_distance > 0) || !std::isfinite(light_distance)) return result;

  // Use the apparent projected area once, scaled by incident sunlight and authored reflectance.
  const float sun_ratio = solar_reference_distance_meters / sun_distance;
  const float ratio = std::min(radius / distance, 1.0f);
  // Unity's 0.5 factor is an artistic compatibility scale.
  result.intensity =
      0.5f * fraction * sun_ratio * sun_ratio * angle_effect * ratio * ratio * authored_intensity;

  // estimate the body's apparent angular size and the illuminated portion
  const float angular_size = std::asin(ratio);
  const float light_size = angular_size * std::min(pi / 4, fraction * (1 - angle / pi));

  // modified diffuse reflectance uses spread + (1 - spread) * cos(theta)
  // choose spread so the response reaches zero at the edge of the light source
  const float sine = std::sin(light_size);
  result.spread = sine / (sine + 1);
  result.direction = {dx / light_distance, dy / light_distance};

  if (!std::isfinite(result.intensity) || !std::isfinite(result.spread)) return {};
  return result;
}

} // namespace flop::view
