#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "flop/craft/newtonian.hpp"
#include "flop/physics/instant_response.hpp"
#include "flop/world/celestial_body.hpp"
#include "flop/world/coord_frame.hpp"
#include "flop/world/terrain_profile.hpp"

namespace flop::world {

struct TerrainForecast {
  enum class State { clear, attention, certified_prefix, current_attention };
  enum class Clearance {
    global_radial_separation,
    local_bounds,
    detailed_sweep,
    resident_coverage
  };

  struct Motion {
    BodyId body{};
    BodyRotation rotation{};
    orbit::OrbitState trajectory{};
    double attitude_rad{};
    double attitude_ut_sec{};
    double spin_rad_per_s{};
    double max_angular_acceleration{};
    double extent_m{};
    // Bounds departure of the actual geometry from the sampled rigid pose.
    double position_uncertainty_m{};
    std::vector<physics::InstantPartGeometry> parts;
    std::vector<craft::PartLoad> prepared_loads;
  };

  enum class Fallback { unresolved_sweep, solver_motion, missing_motion };

  struct ContactPoint {
    std::int64_t segment;
    craft::PartId part;
    Vec2d point_body_fixed_m;
    Vec2d outward_normal_body_fixed;
    Vec2d incoming_body_fixed_m_per_s;
  };

  struct Contact : ContactPoint {
    bool approximate;
    std::vector<ContactPoint> simultaneous{};
    std::optional<Fallback> fallback{};
  };

  Motion motion;
  State state;
  double ut_sec;
  double certified_through_ut_sec;
  std::optional<Clearance> clearance;
  std::optional<Contact> contact;
  std::optional<Contact> possible_contact{};
};

// Samples and acceleration bounds describe the same body-relative motion in inertial
// axes. The bound covers the whole closed span. Missing data leaves the span unresolved.
[[nodiscard]] TerrainForecast forecast_terrain(
    TerrainProfile &terrain,
    TerrainForecast::Motion motion,
    double begin_ut_sec,
    double end_ut_sec,
    const std::function<std::optional<CoordState>(double)> &sample,
    const std::function<std::optional<double>(double, double)> &max_acceleration
);

} // namespace flop::world
