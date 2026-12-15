#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <variant>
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
  // Committed state sampled before the step, in the craft's committed primary frame.
  // record_burns records it as the execution entry and skips a step whose before_ut has
  // already reached the new UT.
  double before_ut;
  orbit::OriginId before_origin_id;
  orbit::StateVectors before_state;
};

struct CompletedManeuverBurn {
  ManeuverNode node;
  orbit::OrbitState actual_exit;
};

// Maneuver guidance the planner computes for one craft. The app forwards it through every
// session it holds for that craft, so a detached guided burn keeps following the vector.
struct ManeuverGuidance {
  world::CraftId craft;
  std::optional<Vec2d> direction;
};

class ManeuverPlanner;

// The input side can reserve an ID for focus and submit changes. Only the
// planner can drain the queue, in order, during the shared game update.
class ManeuverRequests {
public:
  [[nodiscard]] ManeuverId create(
      world::CraftId craft, ManeuverSite site, const ManeuverNode *predecessor
  );
  [[nodiscard]] bool creating(ManeuverId id) const;
  std::uint64_t edit(const ManeuverNode &draft, std::uint64_t previous = 0);
  [[nodiscard]] const ManeuverNode *pending_edit(std::uint64_t ticket) const;
  void erase(const ManeuverNode &node, std::uint64_t previous = 0);
  void finish(const ManeuverNode &node);

private:
  friend class ManeuverPlanner;
  struct Target {
    world::CraftId craft;
    ManeuverId id;
    std::uint64_t revision;
    explicit Target(const ManeuverNode &node) :
        craft(node.craft), id(node.id), revision(node.edit_revision) {}
  };
  struct Create {
    ManeuverId id;
    world::CraftId craft;
    ManeuverSite site;
    std::optional<Target> predecessor;
  };
  struct Erase {
    Target target;
  };
  struct Finish {
    Target target;
  };
  std::vector<std::variant<Create, ManeuverNode, Erase, Finish>> pending_;
  std::uint64_t first_ticket_{1};
  ManeuverId next_id_{1};
};

struct ManeuverInput {
  const ManeuverPlanner &plan;
  ManeuverRequests &requests;
};

class ManeuverPlanner {
public:
  [[nodiscard]] std::span<const ManeuverNode> nodes() const { return nodes_; }
  [[nodiscard]] const ManeuverNode *find(ManeuverId id) const;
  [[nodiscard]] const ManeuverNode *earliest(world::CraftId craft) const;
  [[nodiscard]] ManeuverNeighbors neighbors(const ManeuverNode &node) const;
  ManeuverId add(world::CraftId craft, ManeuverSite site);
  void erase(ManeuverId id);
  [[nodiscard]] ManeuverInput input() { return {*this, requests_}; }
  [[nodiscard]] const ManeuverNode *first_in_route(world::CraftId craft) const;
  [[nodiscard]] bool can_insert(
      world::CraftId craft, std::optional<ManeuverId> predecessor, double ut
  ) const;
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
  // Compute maneuver guidance for every craft running autosteer in maneuver mode. The caller
  // forwards it through the sessions it holds; the planner never touches controls.
  [[nodiscard]] std::vector<ManeuverGuidance> maneuver_guidance(
      const world::Universe &universe
  ) const;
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
  void apply_requests(world::Universe &universe);
  ManeuverRequests requests_;
  std::vector<CompletedManeuverBurn> completed_burns_;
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
