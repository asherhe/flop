#pragma once

#include <vector>

#include "flop/craft/ids.hpp"
#include "flop/math/vec2.hpp"

namespace flop::physics {

// Provisional rapid-pass response settings.
inline constexpr double INSTANT_FULL_SPEED_M_PER_S = 500.0;
inline constexpr double INSTANT_SEPARATION_FLOOR_M_PER_S = 1.0;
inline constexpr double INSTANT_SEPARATION_FRACTION = 0.01;
inline constexpr double INSTANT_TOUCHING_CLOSING_M_PER_S = 0.1;

// Part geometry sampled at the reference epoch in parallel axes relative to
// the craft's center of mass. Polygon points are relative to the part origin.
struct InstantPartGeometry {
  craft::PartId part;
  Vec2d position_meters;
  double angle_rad{};
  std::vector<std::vector<Vec2d>> polygons;
};

struct InstantCraftState {
  Vec2d center_meters;
  Vec2d velocity_m_per_s;
  double spin_rad_per_s{};
  double mass_kg{};
  double inertia_kg_m2{};
  double interaction_radius_meters{};
  std::vector<InstantPartGeometry> parts;
};

enum class InstantCastState { clear, hit, ordinary_contact, inconclusive };

struct InstantContactPoint {
  craft::PartId first_part;
  craft::PartId second_part;
  Vec2d point_from_first_meters;
  Vec2d first_lever_meters;
  Vec2d second_lever_meters;
  // Unit normal pointing from the first craft toward the second.
  Vec2d normal;

  bool operator==(const InstantContactPoint &) const = default;
};

struct InstantContact : InstantContactPoint {
  // Seconds from the reference epoch.
  double offset_sec{};
  bool at_window_start{};
  std::vector<InstantContactPoint> simultaneous;
};

struct InstantCast {
  InstantCastState state{InstantCastState::clear};
  InstantContact contact;
  // Minimum polygon separation over the cast window, within 1 mm for rotation.
  double clear_margin_meters{};
};

// Sweep linearly translating centers with the sampled angular velocities.
// The window extends one combined radius / relative speed on either side of
// the reference epoch (normally closest approach). Each radius is expanded
// to enclose all its polygons. A live touching query starts at the sample.
[[nodiscard]] InstantCast cast_instant_contact(
    const InstantCraftState &first, const InstantCraftState &second, bool start_at_sample = false
);

enum class InstantImpulseStatus { invalid, separating, applied, unreachable_separation };

struct InstantImpulse {
  InstantImpulseStatus status{InstantImpulseStatus::invalid};
  double normal_impulse_newton_sec{};
  double incoming_normal_m_per_s{};
  double incoming_tangential_m_per_s{};
  double first_angular_impulse_kg_m2_per_s{};
  double second_angular_impulse_kg_m2_per_s{};
  double severity_joules{};
  Vec2d first_delta_velocity_m_per_s;
  Vec2d second_delta_velocity_m_per_s;
  double first_delta_spin_rad_per_s{};
  double second_delta_spin_rad_per_s{};
};

// Combine simultaneous frictionless contacts into one rigid increment per
// craft. The center separation raise is limited by the energy budget and by
// the requirement that every contact continue to separate.
[[nodiscard]] InstantImpulse instant_impulse(
    const InstantCraftState &first, const InstantCraftState &second, const InstantContact &contact
);

} // namespace flop::physics
