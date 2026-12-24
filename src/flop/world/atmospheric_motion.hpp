#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <stdexcept>
#include <utility>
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
inline constexpr double atmospheric_coast_step_limit_sec = 2.0;
inline constexpr double atmospheric_near_surface_interval_sec = 0.1;
inline constexpr double atmospheric_boundary_tolerance_meters = 1e-6;
inline constexpr double atmospheric_boundary_tolerance_sec = 1e-8;
inline constexpr double atmospheric_forecast_duration_sec = 1800.0;
inline constexpr double atmospheric_step_turn_limit_rad = 0.06;
inline constexpr double atmospheric_step_speed_change_fraction = 0.03;
inline constexpr double atmospheric_step_damping_fraction = 0.25;
inline constexpr double atmospheric_step_reference_speed_m_per_s = 10.0;

[[nodiscard]] inline bool in_atmosphere(const CelestialBody &body, orbit::StateVectors state) {
  if (!body.atmosphere()) return false;
  const auto radius_meters = body.config().radius_meters + body.atmosphere()->extent_meters;
  const auto distance_meters = state.position.length() - radius_meters;
  if (std::abs(distance_meters) <= atmospheric_boundary_tolerance_meters)
    return state.position.dot(state.velocity) < 0;
  return distance_meters < 0;
}

[[nodiscard]] inline orbit::SOISearchResult search_atmospheric_entry(
    const CelestialBody &body,
    const orbit::OrbitState &seed,
    double begin_ut_sec,
    double end_ut_sec,
    std::size_t search_steps = orbit::DEFAULT_ENCOUNTER_STEP_LIMIT
) {
  if (!body.atmosphere() || end_ut_sec <= begin_ut_sec) return {{}, end_ut_sec};
  const auto radius_meters = body.config().radius_meters + body.atmosphere()->extent_meters;
  const auto mu = body.gravitational_parameter();
  if (orbit::geometry(mu, seed).periapsis > radius_meters) return {{}, end_ut_sec};
  auto search =
      orbit::first_radius_entry(mu, seed, radius_meters, begin_ut_sec, end_ut_sec, search_steps);
  if (!search.crossing_ut && search.searched_through < end_ut_sec)
    search = orbit::first_radius_entry(
        mu, seed, radius_meters, search.searched_through, end_ut_sec, search_steps
    );
  return search;
}

class AtmosphericIntegrationError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

// march one uninterrupted passage. the caller owns terrain contact and orbital
// patch selection. motion at the shell is handed back in the original axes.
[[nodiscard]] inline AtmosphericState advance_atmosphere(
    const CelestialBody &body,
    const craft::Craft &craft,
    AtmosphericState state,
    double end_ut_sec,
    std::vector<orbit::OrbitState> *samples = nullptr,
    const std::function<double(const orbit::OrbitState &)> &ground_clearance_meters = {},
    double step_limit_sec = atmospheric_coast_step_limit_sec
) {
  const auto mass = craft.mass_properties();
  const auto &air = body.atmosphere().value();
  const auto mu = body.gravitational_parameter();
  const auto radius_meters = body.config().radius_meters;
  const auto air_spin_rad_per_s = body.rotation().rate_rad_per_s();
  struct Rates {
    Vec2d velocity_m_per_s;
    Vec2d acceleration_m_per_s2;
    double spin_rad_per_s;
    double angular_acceleration_rad_per_s2;
    double damping_rate_per_sec;
  };
  const auto rates = [&](const AtmosphericState &s) {
    const auto [position, velocity] = s.orbit.state;
    const double distance_meters = position.length();
    const double density_kg_per_m3 = air.density_kg_per_m3(distance_meters - radius_meters);
    Vec2d force_newtons;
    double torque_newton_meters = 0;
    double damping_rate_per_sec = 0;
    const auto relative_spin_rad_per_s = s.angular_velocity_rad_per_s - air_spin_rad_per_s;
    const auto inverse_mass_per_kg = 1 / mass.total_mass_kg;
    const auto inverse_inertia_per_kg_m2 =
        mass.moment_of_inertia_kg_m2 > 0 ? 1 / mass.moment_of_inertia_kg_m2 : 0;
    for (const auto &part : craft.parts()) {
      const auto angle_rad = s.angle_rad + part.angle_rad;
      const auto offset_meters =
          craft::aerodynamic_offset_meters(part, mass.center_of_mass_meters).rotate(s.angle_rad);
      const auto airspeed_m_per_s = velocity - body.air_velocity_m_per_s(position) +
                                    relative_spin_rad_per_s * offset_meters.perpendicular();
      const auto load = craft::aerodynamic_load(
          part.aero, density_kg_per_m3, airspeed_m_per_s.rotate(-angle_rad), relative_spin_rad_per_s
      );
      const auto force = load.force_newtons.rotate(angle_rad);
      force_newtons += force;
      torque_newton_meters += offset_meters.cross(force) + load.torque_newton_meters;

      // bound the coupled velocity and spin Jacobian in mass-normalized coordinates
      damping_rate_per_sec +=
          density_kg_per_m3 *
          (craft::maximum_aerodynamic_area_m2(part.aero) * airspeed_m_per_s.length() *
               (inverse_mass_per_kg +
                offset_meters.dot(offset_meters) * inverse_inertia_per_kg_m2) +
           part.aero.angular_damping_m5_per_s * inverse_inertia_per_kg_m2);
    }
    return Rates{
        velocity,
        force_newtons / mass.total_mass_kg -
            (mu / distance_meters / distance_meters) * (position / distance_meters),
        s.angular_velocity_rad_per_s,
        torque_newton_meters * inverse_inertia_per_kg_m2,
        damping_rate_per_sec,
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
    const auto endpoint = offset_state(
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
             6,
         0},
        dt_sec
    );
    return std::pair{
        endpoint,
        std::max(
            {first.damping_rate_per_sec,
             second.damping_rate_per_sec,
             third.damping_rate_per_sec,
             fourth.damping_rate_per_sec}
        )
    };
  };

  const auto continues = [&](const AtmosphericState &sample) {
    return in_atmosphere(body, sample.orbit.state) &&
           (!ground_clearance_meters || ground_clearance_meters(sample.orbit) > 0);
  };
  const auto valid = [](const AtmosphericState &sample) {
    return is_finite(sample.orbit.state.position) && is_finite(sample.orbit.state.velocity) &&
           std::isfinite(sample.angle_rad) && std::isfinite(sample.angular_velocity_rad_per_s);
  };
  while (state.orbit.epoch < end_ut_sec && continues(state)) {
    const auto d = rates(state);
    const auto &motion = state.orbit.state;
    const auto altitude_meters = motion.position.length() - radius_meters;
    const auto speed_m_per_s =
        (motion.velocity - body.air_velocity_m_per_s(motion.position)).length();
    const auto density_ratio = air.pressure_pascals(altitude_meters) / air.datum_pressure_pascals;
    auto dt_sec = std::min({
        end_ut_sec - state.orbit.epoch,
        step_limit_sec,
        atmospheric_coast_step_limit_sec / (1 + std::sqrt(density_ratio) * speed_m_per_s /
                                                    atmospheric_step_reference_speed_m_per_s),
        atmospheric_step_speed_change_fraction *
            std::max(speed_m_per_s, atmospheric_step_reference_speed_m_per_s) /
            d.acceleration_m_per_s2.length(),
        atmospheric_step_turn_limit_rad / std::abs(d.spin_rad_per_s),
        std::sqrt(atmospheric_step_turn_limit_rad / std::abs(d.angular_acceleration_rad_per_s2)),
        atmospheric_step_damping_fraction / d.damping_rate_per_sec,
    });
    const auto advances = [&](double step_sec) {
      return step_sec > 0 && state.orbit.epoch + step_sec > state.orbit.epoch;
    };
    if (!std::isfinite(d.damping_rate_per_sec) || !advances(dt_sec))
      throw AtmosphericIntegrationError("Atmospheric integration cannot advance at this epoch");
    auto [next, damping_rate_per_sec] = integrate(state, d, dt_sec);
    while (!valid(next) || dt_sec * damping_rate_per_sec > atmospheric_step_damping_fraction * 2) {
      dt_sec /= 2;
      if (!advances(dt_sec))
        throw AtmosphericIntegrationError("Atmospheric integration could not find a stable step");
      auto trial = integrate(state, d, dt_sec);
      next = trial.first;
      damping_rate_per_sec = trial.second;
    }
    if (!continues(next)) {
      double inside_sec = 0;
      double outside_sec = dt_sec;
      while (outside_sec - inside_sec > atmospheric_boundary_tolerance_sec) {
        const double middle_sec = (inside_sec + outside_sec) / 2;
        auto middle = integrate(state, d, middle_sec).first;
        if (!valid(middle))
          throw AtmosphericIntegrationError(
              "Atmospheric boundary refinement produced invalid motion"
          );
        if (middle.orbit.epoch == state.orbit.epoch || continues(middle)) {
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
    const CelestialBody &body, const craft::Craft &craft, AtmosphericState start, double end_ut_sec
) {
  while (start.orbit.epoch < end_ut_sec) {
    start = advance_atmosphere(body, craft, start, end_ut_sec);
    if (start.orbit.epoch >= end_ut_sec) break;

    // an outbound shell crossing can be followed by a short vacuum arc before reentry
    const auto entry = search_atmospheric_entry(body, start.orbit, start.orbit.epoch, end_ut_sec);
    if ((!entry.crossing_ut && entry.searched_through < end_ut_sec) ||
        entry.searched_through <= start.orbit.epoch)
      throw AtmosphericIntegrationError("Atmospheric integration could not verify the vacuum arc");

    const auto elapsed_sec = entry.searched_through - start.orbit.epoch;
    start.orbit.state = orbit::UniversalPropagator(body.gravitational_parameter(), start.orbit)
                            .state_at(entry.searched_through);
    start.orbit.epoch = entry.searched_through;
    start.angle_rad += elapsed_sec * start.angular_velocity_rad_per_s;
  }
  return start;
}

} // namespace flop::world
