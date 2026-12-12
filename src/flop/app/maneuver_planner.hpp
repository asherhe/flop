#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {
class Universe;
}

namespace flop::app {

using ManeuverId = std::uint64_t;

struct ManeuverSite {
  double ut_sec;
  orbit::FrameId frame;
  orbit::StateVectors state;
};

struct ManeuverNode {
  ManeuverId id;
  world::CraftId craft;
  ManeuverSite site;
  Vec2d planned_delta_v;
  Vec2d delivered_delta_v;

  void refresh_site(const world::Universe &universe);
  [[nodiscard]] Vec2d components() const;
  [[nodiscard]] Vec2d remaining_delta_v() const { return planned_delta_v - delivered_delta_v; }
  [[nodiscard]] bool set_components(Vec2d value);
  [[nodiscard]] bool move_to(ManeuverSite destination);
};

struct ManeuverNeighbors {
  const ManeuverNode *previous{};
  const ManeuverNode *next{};

  [[nodiscard]] bool allows(double ut) const {
    return (!previous || ut > previous->site.ut_sec) && (!next || ut < next->site.ut_sec);
  }
};

class ManeuverPlanner {
public:
  [[nodiscard]] std::span<const ManeuverNode> nodes() const { return nodes_; }
  [[nodiscard]] const ManeuverNode *find(ManeuverId id) const;
  [[nodiscard]] ManeuverNode *find(ManeuverId id);
  [[nodiscard]] const ManeuverNode *earliest(world::CraftId craft) const;
  [[nodiscard]] ManeuverNeighbors neighbors(const ManeuverNode &node) const;
  ManeuverId add(world::CraftId craft, ManeuverSite site);
  void erase(ManeuverId id);
  void refresh_sites(const world::Universe &universe);

private:
  std::vector<ManeuverNode> nodes_;
  ManeuverId next_id_{1};
};

[[nodiscard]] const orbit::OrbitForecast *request_maneuver_coverage(
    world::Universe &universe, world::CraftId craft, double ut_sec
);

[[nodiscard]] std::optional<ManeuverSite> verified_maneuver_site(
    const world::Universe &universe, world::CraftId craft, double ut_sec
);

[[nodiscard]] std::optional<orbit::OrbitState> maneuver_preview_seed(
    const world::Universe &universe, const ManeuverNode &node
);

} // namespace flop::app
