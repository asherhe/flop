#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "flop/craft/aerodynamics.hpp"
#include "flop/craft/craft.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/world/celestial_body.hpp"

namespace flop::world {

struct AtmosphericState {
  orbit::OrbitState orbit;
  double angle_rad;
  double angular_velocity_rad_per_s;
};

// provisional integration tolerances, pending flight and prediction measurements
inline constexpr double atmospheric_max_step_sec = 2.0;
inline constexpr double atmospheric_surface_step_sec = 0.1;
inline constexpr double atmospheric_boundary_tolerance_meters = 1e-6;
inline constexpr double atmospheric_boundary_tolerance_sec = 1e-8;
inline constexpr double atmospheric_forecast_duration_sec = 1800.0;
inline constexpr double atmospheric_turn_rad = 0.06;
inline constexpr double atmospheric_fractional_speed_change = 0.03;
inline constexpr double atmospheric_speed_floor_m_per_s = 10.0;

[[nodiscard]] inline bool in_atmosphere(const CelestialBody &body, orbit::StateVectors state) {
  if (!body.atmosphere()) return false;
  const auto radius_meters = body.config().radius_meters + body.atmosphere()->extent_meters;
  const auto distance_meters = state.position.length() - radius_meters;
  if (std::abs(distance_meters) <= atmospheric_boundary_tolerance_meters)
    return state.position.dot(state.velocity) < 0;
  return distance_meters < 0;
}

[[nodiscard]] inline std::optional<double> atmospheric_entry_ut(
    const CelestialBody &body, const orbit::OrbitState &seed, double begin_ut, double end_ut
) {
  if (!body.atmosphere() || end_ut <= begin_ut) return {};
  const auto radius_meters = body.config().radius_meters + body.atmosphere()->extent_meters;
  const auto mu = body.gravitational_parameter();
  if (orbit::geometry(mu, seed).periapsis > radius_meters) return {};
  return orbit::first_radius_entry(mu, seed, radius_meters, begin_ut, end_ut).crossing_ut;
}

// march one uninterrupted passage. the caller owns terrain contact and orbital
// patch selection. motion at the shell is handed back in the original axes.
[[nodiscard]] inline AtmosphericState advance_atmosphere(
    const CelestialBody &body,
    const craft::Craft &craft,
    AtmosphericState state,
    double end_ut,
    std::vector<orbit::OrbitState> *samples = nullptr,
    const std::function<double(const orbit::OrbitState &)> &ground_clearance_meters = {}
) {
  const auto mass = craft.mass_properties();
  const auto &air = body.atmosphere().value();
  const auto mu = body.gravitational_parameter();
  const auto radius_meters = body.config().radius_meters;
  const auto air_spin = body.rotation().rate_rad_per_s();
  struct Rates {
    Vec2d velocity_m_per_s;
    Vec2d acceleration_m_per_s2;
    double spin_rad_per_s;
    double angular_acceleration_rad_per_s2;
  };
  const auto rates = [&](const AtmosphericState &s) {
    const auto [position, velocity] = s.orbit.state;
    const double distance_meters = position.length();
    const double density = air.density_kg_per_m3(distance_meters - radius_meters);
    Vec2d force_newtons;
    double torque_newton_meters = 0;
    for (const auto &part : craft.parts()) {
      const auto angle = s.angle_rad + part.angle_rad;
      const auto offset = (part.position_meters - mass.center_of_mass_meters).rotate(s.angle_rad) +
                          part.aero.application_point_meters.rotate(angle);
      const auto airspeed = velocity - body.air_velocity_m_per_s(position) +
                            (s.angular_velocity_rad_per_s - air_spin) * offset.perpendicular();
      const auto load = craft::aerodynamic_load(
          part.aero, density, airspeed.rotate(-angle), s.angular_velocity_rad_per_s - air_spin
      );
      const auto force = load.force_newtons.rotate(angle);
      force_newtons += force;
      torque_newton_meters += offset.cross(force) + load.torque_newton_meters;
    }
    return Rates{
        velocity,
        force_newtons / mass.total_mass_kg -
            (mu / distance_meters / distance_meters) * (position / distance_meters),
        s.angular_velocity_rad_per_s,
        mass.moment_of_inertia_kg_m2 > 0 ? torque_newton_meters / mass.moment_of_inertia_kg_m2 : 0,
    };
  };
  const auto offset_state = [](AtmosphericState s, const Rates &d, double dt_sec) {
    s.orbit.epoch += dt_sec;
    s.orbit.state.position += dt_sec * d.velocity_m_per_s;
    s.orbit.state.velocity += dt_sec * d.acceleration_m_per_s2;
    s.angle_rad = std::remainder(s.angle_rad + dt_sec * d.spin_rad_per_s, 2 * std::numbers::pi);
    s.angular_velocity_rad_per_s += dt_sec * d.angular_acceleration_rad_per_s2;
    return s;
  };
  const auto integrate = [&](const AtmosphericState &s, const Rates &first, double dt_sec) {
    const auto second = rates(offset_state(s, first, dt_sec / 2));
    const auto third = rates(offset_state(s, second, dt_sec / 2));
    const auto fourth = rates(offset_state(s, third, dt_sec));
    return offset_state(
        s,
        {(first.velocity_m_per_s + 2 * second.velocity_m_per_s + 2 * third.velocity_m_per_s +
          fourth.velocity_m_per_s) /
             6,
         (first.acceleration_m_per_s2 + 2 * second.acceleration_m_per_s2 +
          2 * third.acceleration_m_per_s2 + fourth.acceleration_m_per_s2) /
             6,
         (first.spin_rad_per_s + 2 * second.spin_rad_per_s + 2 * third.spin_rad_per_s +
          fourth.spin_rad_per_s) /
             6,
         (first.angular_acceleration_rad_per_s2 + 2 * second.angular_acceleration_rad_per_s2 +
          2 * third.angular_acceleration_rad_per_s2 + fourth.angular_acceleration_rad_per_s2) /
             6},
        dt_sec
    );
  };

  const auto continues = [&](const AtmosphericState &sample) {
    return in_atmosphere(body, sample.orbit.state) &&
           (!ground_clearance_meters || ground_clearance_meters(sample.orbit) > 0);
  };
  while (state.orbit.epoch < end_ut && continues(state)) {
    const auto d = rates(state);
    const auto &motion = state.orbit.state;
    const auto altitude = motion.position.length() - radius_meters;
    const auto speed = (motion.velocity - body.air_velocity_m_per_s(motion.position)).length();
    const auto density_ratio = air.pressure_pascals(altitude) / air.datum_pressure_pascals;
    const auto dt_sec = std::min({
        end_ut - state.orbit.epoch,
        atmospheric_max_step_sec /
            (1 + std::sqrt(density_ratio) * speed / atmospheric_speed_floor_m_per_s),
        atmospheric_fractional_speed_change * std::max(speed, atmospheric_speed_floor_m_per_s) /
            d.acceleration_m_per_s2.length(),
        atmospheric_turn_rad / std::abs(d.spin_rad_per_s),
        std::sqrt(atmospheric_turn_rad / std::abs(d.angular_acceleration_rad_per_s2)),
    });
    if (!(dt_sec > 0) || state.orbit.epoch + dt_sec == state.orbit.epoch)
      throw std::domain_error("Atmospheric integration cannot advance at this epoch");
    auto next = integrate(state, d, dt_sec);
    if (!continues(next)) {
      double inside_sec = 0;
      double outside_sec = dt_sec;
      while (outside_sec - inside_sec > atmospheric_boundary_tolerance_sec) {
        const double middle_sec = (inside_sec + outside_sec) / 2;
        auto middle = integrate(state, d, middle_sec);
        if (continues(middle)) {
          inside_sec = middle_sec;
        } else {
          outside_sec = middle_sec;
          next = middle;
        }
      }
    }
    state = next;
    if (samples) samples->push_back(state.orbit);
  }
  return state;
}

[[nodiscard]] inline AtmosphericState advance_atmospheric_interval(
    const CelestialBody &body, const craft::Craft &craft, AtmosphericState start, double end_ut
) {
  auto end = advance_atmosphere(body, craft, start, end_ut);
  if (end.orbit.epoch < end_ut) {
    const auto elapsed_sec = end_ut - end.orbit.epoch;
    end.orbit.state =
        orbit::UniversalPropagator(body.gravitational_parameter(), end.orbit).state_at(end_ut);
    end.orbit.epoch = end_ut;
    end.angle_rad += elapsed_sec * end.angular_velocity_rad_per_s;
  }
  return end;
}

} // namespace flop::world
