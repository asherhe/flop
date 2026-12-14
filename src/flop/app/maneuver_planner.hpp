#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <vector>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {
class Universe;
struct TickResult;
} // namespace flop::world

namespace flop::craft {
class Craft;
}

namespace flop::app {

using ManeuverId = std::uint64_t;

struct ManeuverSite {
  double ut_sec;
  orbit::OriginId origin_id;
  orbit::StateVectors state;
};

struct ManeuverBurnWindow {
  orbit::OrbitState reference;
  double mu;
  double period;
  double start_ut;
  double end_ut;
  Vec2d start_direction;
  Vec2d end_direction;
  int orientation;

  [[nodiscard]] bool covers_time(double ut) const;
  [[nodiscard]] bool covers_position(Vec2d native_position) const;
};

struct ManeuverExecution {
  ManeuverBurnWindow window;
  orbit::OrbitState entry;
  orbit::OrbitState planned_exit;
  double last_impulse_ut;
};

struct ManeuverTimeRequest {
  double ut;
  std::optional<orbit::OrbitState> source;
};

enum class ManeuverEditStatus {
  ready,
  passed,
  crosses_neighbor,
  changed_orbit,
  unavailable,
  no_direction
};

struct ManeuverNode {
  ManeuverId id;
  world::CraftId craft;
  ManeuverSite site;
  Vec2d planned_delta_v;
  Vec2d delivered_delta_v;
  std::optional<ManeuverExecution> execution{};
  std::optional<orbit::OriginId> authored_origin{};

  std::optional<ManeuverTimeRequest> requested_time{};
  ManeuverEditStatus edit_status{};
  std::uint64_t edit_revision{};

  void refresh_site(const world::Universe &universe);
  [[nodiscard]] bool burn_satisfied() const;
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

struct TrackedManeuverBurn {
  world::CraftId craft;
  ManeuverId node;
  ManeuverBurnWindow window;
};

struct CompletedManeuverBurn {
  ManeuverNode node;
  orbit::OrbitState actual_exit;
};

class ManeuverPlanner {
public:
  [[nodiscard]] std::span<const ManeuverNode> nodes() const { return nodes_; }
  [[nodiscard]] const ManeuverNode *find(ManeuverId id) const;
  [[nodiscard]] const ManeuverNode *earliest(world::CraftId craft) const;
  [[nodiscard]] ManeuverNeighbors neighbors(const ManeuverNode &node) const;
  ManeuverId add(world::CraftId craft, ManeuverSite site);
  void erase(ManeuverId id);
  bool request_finish(ManeuverId id);
  bool commit_edit(const ManeuverNode &draft);
  void update_plans(world::Universe &universe);
  [[nodiscard]] const ManeuverNode *executing(world::CraftId craft) const;
  [[nodiscard]] const CompletedManeuverBurn *last_burn(world::CraftId craft) const;
  [[nodiscard]] bool missed_at_handoff(const ManeuverNode &node) const;
  bool finish_burn(ManeuverId id, world::Universe &universe);

  [[nodiscard]] std::optional<TrackedManeuverBurn> next_burn(
      const craft::Craft &craft,
      const world::Universe &universe,
      const ManeuverNode *draft = nullptr
  ) const;
  [[nodiscard]] std::optional<Vec2d> steering_direction(
      const craft::Craft &craft,
      const world::Universe &universe,
      const ManeuverNode *draft = nullptr
  ) const;
  void update_maneuver_holds(world::Universe &universe) const;
  [[nodiscard]] std::vector<TrackedManeuverBurn> prepare_burns(
      const world::Universe &universe
  ) const;
  void record_burns(
      std::span<const TrackedManeuverBurn> burns,
      world::Universe &universe,
      const world::TickResult &tick
  );

private:
  [[nodiscard]] ManeuverNode *mutable_node(ManeuverId id);
  struct IncomingOrbit {
    orbit::OrbitState seed;
    orbit::OrbitPatchSegments coverage;
  };
  std::unordered_map<ManeuverId, IncomingOrbit> incoming_;
  std::vector<ManeuverNode> nodes_;
  std::vector<ManeuverId> finish_requests_;
  std::vector<CompletedManeuverBurn> completed_burns_;
  ManeuverId next_id_{1};
};

[[nodiscard]] std::optional<double> estimate_burn_duration(
    const craft::Craft &craft, Vec2d delta_v
);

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
