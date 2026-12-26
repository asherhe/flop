#pragma once

#include <optional>

#include "flop/math/vec2.hpp"
#include "flop/orbit/origin_id.hpp"

namespace flop::orbit {

class OriginHierarchy;

// angular inputs to trigonometric functions use radians

// cartesian position and velocity in the same orbital origin at a single time
struct StateVectors {
  Vec2d position;
  Vec2d velocity;

  // exact component-wise equality, not a tolerant compare; use approx where
  // floating-point rounding is a concern
  friend constexpr bool operator==(const StateVectors &, const StateVectors &) = default;

  // tolerant compare of both vectors, using Vec2d::approx for position and velocity
  bool approx(
      const StateVectors &other, double rel_tolerance = 1e-9, double abs_floor = 1e-12
  ) const {
    return position.approx(other.position, rel_tolerance, abs_floor) &&
           velocity.approx(other.velocity, rel_tolerance, abs_floor);
  }
};

// represents a particular orbit around a reference center, given its cartesian
// state at epoch. propagation takes the center's gravitational parameter mu separately.
struct OrbitState {
  // time at which the position and velocity apply
  double epoch;
  // state vectors at epoch
  StateVectors state;
  // frame in which the state vectors are expressed
  OriginId origin_id{};

  friend constexpr bool operator==(const OrbitState &, const OrbitState &) = default;
};

// The sign of the specific angular momentum in the native frame.
[[nodiscard]] int orbital_orientation(const StateVectors &native_state);

struct SteeringBasis {
  std::optional<Vec2d> prograde;
  std::optional<Vec2d> radial_out;
};

// use sampled native velocity and the established orbit orientation from its seed.
// for zero orientation, choose the counterclockwise perpendicular to prograde.
[[nodiscard]] SteeringBasis steering_basis(Vec2d native_velocity, int orientation);

struct ConicSample {
  double ut_sec;
  OriginId native_origin_id;
  StateVectors state;
  // dimensionless unit directions, empty when undefined
  std::optional<Vec2d> prograde;
  std::optional<Vec2d> radial_out;
};

// evaluate one seed in its own frame using that frame's gravity
[[nodiscard]] ConicSample sample_conic(
    const OriginHierarchy &origins, const OrbitState &seed, double ut_sec
);

// elements used to construct a cartesian orbit state at epoch
struct OrbitalElements {
  // specific angular momentum around the reference center. positive is counterclockwise.
  double specific_angular_momentum;
  // orbit shape: 0 is circular, 0 < e < 1 is elliptic, 1 is parabolic, and e > 1 is hyperbolic
  double eccentricity;
  // angle in radians from the +x axis to the periapsis of the orbit
  double longitude_of_periapsis;
  // mean anomaly at epoch: radians for ellipses, dimensionless for hyperbolas and parabolas
  // the parabolic reference convention is M = D / 2 + D^3 / 6
  double mean_anomaly;
};

enum class ConicKind { bound, parabolic, unbound };

// derived orbital parameters computed by geometry() from a cartesian seed and
// the gravitational parameter. these describe the conic and its period.
struct OrbitGeometry {
  // specific angular momentum around the reference center. positive is counterclockwise.
  double specific_angular_momentum;
  // eccentricity; radial conics have eccentricity 1 at every energy
  double eccentricity;
  // semilatus rectum p = h^2 / mu, the distance at true anomaly +/-pi/2
  double semilatus_rectum;
  // periapsis distance from the central body
  double periapsis;
  // apoapsis distance from the central body, or infinity for an unbound orbit
  double apoapsis;
  // time for one revolution, or infinity for an unbound orbit
  double period;
  // energy-based classification, including when angular momentum is zero
  ConicKind kind{};
};

// construct an orbit from orbital elements using kepler's equation for e < 1 or e > 1,
// and barker's equation for exactly e == 1
// zero angular momentum is rejected: these elements do not specify the energy
// or length scale of a radial orbit; use a cartesian orbit state for radial flight
[[nodiscard]] OrbitState state_at_epoch_from_elements(
    double mu, double epoch, OrbitalElements elements, OriginId origin_id = {}
);
// calculate the derived orbital parameters for this seed and gravitational parameter
[[nodiscard]] OrbitGeometry geometry(double mu, const OrbitState &orbit);

struct OrbitApsisTimes {
  std::optional<double> periapsis_ut;
  std::optional<double> apoapsis_ut;
};

// Find the next apsides at or after the sampled state's epoch.
[[nodiscard]] OrbitApsisTimes next_apsis_times(double mu, const OrbitState &at_epoch);

} // namespace flop::orbit
