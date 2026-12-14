#pragma once

#include <optional>
#include <span>

namespace flop::craft {
class Craft;
}

namespace flop::physics {
struct PartColliders;
}

namespace flop::world {

// enclose the undeformed polygons about the point tracked by the orbit
[[nodiscard]] double interaction_radius_meters(
    const craft::Craft &craft, std::span<const physics::PartColliders> colliders
);

struct CraftApproach {
  double ut_sec;
  double distance_meters;
};

struct CraftInteraction {
  double distance_meters;
  bool within_baseline;
  // first overlap of the two circles assuming constant relative velocity
  std::optional<double> time_to_impact_sec;
  // first future minimum inside the combined radius, or an overlapping search endpoint
  std::optional<CraftApproach> encounter;
  double searched_through_ut_sec;
  bool complete;
};

} // namespace flop::world
