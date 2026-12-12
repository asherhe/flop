#include "flop/app/maneuver_planner.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "flop/world/universe.hpp"

namespace flop::app {
namespace {

orbit::SteeringBasis site_basis(const ManeuverSite &site) {
  return orbit::steering_basis(site.state.velocity, orbit::orbital_orientation(site.state));
}

} // namespace

void ManeuverNode::refresh_site(const world::Universe &universe) {
  if (site.ut_sec <= universe.ut_sec()) return;
  if (const auto updated = verified_maneuver_site(universe, craft, site.ut_sec)) site = *updated;
}

Vec2d ManeuverNode::components() const {
  const auto basis = site_basis(site);
  return {
      planned_delta_v.dot(basis.prograde.value_or(Vec2d{})),
      planned_delta_v.dot(basis.radial_out.value_or(Vec2d{}))
  };
}

bool ManeuverNode::set_components(Vec2d value) {
  const auto basis = site_basis(site);
  if (!is_finite(value) || (value.x != 0 && !basis.prograde) || (value.y != 0 && !basis.radial_out))
    return false;
  const auto global =
      value.x * basis.prograde.value_or(Vec2d{}) + value.y * basis.radial_out.value_or(Vec2d{});
  if (!is_finite(global)) return false;
  planned_delta_v = global;
  return true;
}

bool ManeuverNode::move_to(ManeuverSite destination) {
  if (destination.ut_sec == site.ut_sec) return true;
  const auto original = components();
  auto moved = *this;
  moved.site = destination;
  if (!moved.set_components(original)) return false;
  moved.delivered_delta_v = {};
  *this = moved;
  return true;
}

const ManeuverNode *ManeuverPlanner::find(ManeuverId id) const {
  const auto match = std::ranges::find(nodes_, id, &ManeuverNode::id);
  return match == nodes_.end() ? nullptr : &*match;
}

ManeuverNode *ManeuverPlanner::find(ManeuverId id) {
  return const_cast<ManeuverNode *>(std::as_const(*this).find(id));
}

const ManeuverNode *ManeuverPlanner::earliest(world::CraftId craft) const {
  const ManeuverNode *first = nullptr;
  for (const auto &node : nodes_) {
    if (node.craft == craft && (!first || node.site.ut_sec < first->site.ut_sec)) first = &node;
  }
  return first;
}

ManeuverNeighbors ManeuverPlanner::neighbors(const ManeuverNode &node) const {
  const auto order = [](const ManeuverNode &value) {
    return std::pair{value.site.ut_sec, value.id};
  };
  ManeuverNeighbors result;
  for (const auto &other : nodes_) {
    if (other.craft != node.craft || other.id == node.id) continue;
    if (order(other) < order(node)) {
      if (!result.previous || order(other) > order(*result.previous)) result.previous = &other;
    } else if (!result.next || order(other) < order(*result.next)) {
      result.next = &other;
    }
  }
  return result;
}

ManeuverId ManeuverPlanner::add(world::CraftId craft, ManeuverSite site) {
  const auto id = next_id_++;
  nodes_.push_back({id, craft, site, {}, {}});
  return id;
}

void ManeuverPlanner::erase(ManeuverId id) {
  std::erase_if(nodes_, [id](const ManeuverNode &node) { return node.id == id; });
}

const orbit::OrbitForecast *request_maneuver_coverage(
    world::Universe &universe, world::CraftId id, double ut_sec
) {
  if (!std::isfinite(ut_sec) || ut_sec < universe.ut_sec()) return nullptr;
  auto crafts = universe.crafts();
  const auto craft = std::ranges::find_if(crafts, [id](const auto &value) {
    return static_cast<world::CraftId>(value.runtime_id()) == id;
  });
  if (craft == crafts.end()) return nullptr;
  return &(*craft).predict_patches(universe.ut_sec(), ut_sec, 1024);
}

void ManeuverPlanner::refresh_sites(const world::Universe &universe) {
  for (auto &node : nodes_)
    node.refresh_site(universe);
}

std::optional<ManeuverSite> verified_maneuver_site(
    const world::Universe &universe, world::CraftId id, double ut_sec
) {
  if (!std::isfinite(ut_sec) || ut_sec < universe.ut_sec()) return {};
  const auto committed = universe.sample_live_craft(id);
  if (!committed || !committed->craft) return {};
  if (ut_sec == committed->ut_sec)
    return ManeuverSite{ut_sec, committed->output_frame_id, committed->state};

  const auto *craft = universe.find_craft(id);
  const auto &forecast = craft->forecast();
  if (forecast.source_seed_revision != committed->craft->seed_revision) return {};
  const auto *patch = forecast.segments.patch_at(ut_sec);
  if (!patch) return {};
  const auto sample =
      forecast.segments.sample_at(ut_sec, patch->orbit.frame_id, universe.reference_frames());
  if (!sample) return {};
  return ManeuverSite{ut_sec, sample->native_frame_id, sample->state};
}

std::optional<orbit::OrbitState> maneuver_preview_seed(
    const world::Universe &universe, const ManeuverNode &node
) {
  const auto site = node.site.ut_sec <= universe.ut_sec()
                        ? std::optional{node.site}
                        : verified_maneuver_site(universe, node.craft, node.site.ut_sec);
  if (!site) return {};
  auto state = site->state;
  state.velocity += node.remaining_delta_v();
  if (!is_finite(state.velocity)) return {};
  return orbit::OrbitState{site->ut_sec, state, site->frame};
}

} // namespace flop::app
