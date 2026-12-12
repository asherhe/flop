#include "flop/app/maneuver_planner.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <numbers>
#include <utility>

#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {
namespace {

constexpr double burn_angle_margin = 15 * std::numbers::pi / 180;
constexpr double burn_settle_sec = 0.25;
constexpr double relative_burn_tolerance = 0.005;
constexpr double min_burn_tolerance_m_per_s = 0.01;
constexpr double max_burn_tolerance_m_per_s = 1.0;
constexpr double full_turn = 2 * std::numbers::pi;

double forward_angle(Vec2d from, Vec2d to, int orientation) {
  const double angle = std::atan2(orientation * from.cross(to), from.dot(to));
  return angle < 0 ? angle + full_turn : angle;
}

std::optional<ManeuverBurnWindow> make_burn_window(
    const ManeuverNode &node, const craft::Craft &craft, const world::Universe &universe
) {
  if (node.execution) return node.execution->window;
  const auto site =
      verified_maneuver_site(universe, node.craft, node.site.ut_sec).value_or(node.site);
  const auto orientation = orbit::orbital_orientation(site.state);
  if (orientation == 0) return {};
  const orbit::OrbitState reference{site.ut_sec, site.state, site.frame};
  const double mu = universe.reference_frames().frame(site.frame).gravitational_parameter;
  try {
    const double period = orbit::geometry(mu, reference).period;
    const double duration = estimate_burn_duration(craft, node.remaining_delta_v()).value_or(0);
    // Associate progress with the scheduled passage. Long multi-orbit burns need their own model.
    const double half = std::min(duration * 0.5, period * 0.25);
    const double start = site.ut_sec - half;
    const double end = site.ut_sec + half;
    const orbit::UniversalPropagator coast(mu, reference);
    return ManeuverBurnWindow{
        reference,
        mu,
        period,
        start,
        end,
        coast.position_at(start),
        coast.position_at(end),
        orientation
    };
  } catch (const std::exception &) {
    return {};
  }
}

orbit::SteeringBasis site_basis(const ManeuverSite &site) {
  return orbit::steering_basis(site.state.velocity, orbit::orbital_orientation(site.state));
}

} // namespace

bool ManeuverBurnWindow::covers_time(double ut) const {
  // Angular proximity repeats on a closed orbit. Compare only with the scheduled pass.
  if (std::abs(ut - reference.epoch) >= period * 0.5) return false;
  if (ut >= start_ut && ut <= end_ut) return true;
  try {
    const auto position = orbit::UniversalPropagator(mu, reference).position_at(ut);
    const double angle = ut < start_ut ? forward_angle(position, start_direction, orientation)
                                       : forward_angle(end_direction, position, orientation);
    return angle <= burn_angle_margin;
  } catch (const std::exception &) {
    return false;
  }
}

bool ManeuverBurnWindow::covers_position(Vec2d native_position) const {
  const double sweep = forward_angle(start_direction, end_direction, orientation);
  const double angle = forward_angle(start_direction, native_position, orientation);
  return angle <= sweep + burn_angle_margin || angle >= full_turn - burn_angle_margin;
}

bool ManeuverNode::burn_satisfied() const {
  const double planned = planned_delta_v.length();
  const double tolerance = std::min(
      0.1 * planned,
      std::clamp(
          relative_burn_tolerance * planned, min_burn_tolerance_m_per_s, max_burn_tolerance_m_per_s
      )
  );
  return remaining_delta_v().length() <= tolerance;
}

std::optional<double> estimate_burn_duration(const craft::Craft &craft, Vec2d delta_v) {
  constexpr double standard_gravity_m_per_s2 = 9.8; // Same conversion as EnginePlugin.
  const double magnitude = delta_v.length();
  if (magnitude == 0) return 0;
  Vec2d thrust;
  double mass_flow = 0;
  const auto parts = craft.parts();
  for (std::size_t i = 0; i < parts.size(); ++i) {
    for (const auto &plugin : parts[i].installed_plugins()) {
      const auto *engine = dynamic_cast<const craft::plugin::EnginePlugin *>(plugin.get());
      if (!engine || !engine->enabled()) continue;
      const auto &config = engine->config();
      if (!(config.thrust_newtons > 0 && config.isp_sec > 0) || config.propellant_ratio.empty())
        continue;
      const auto dry = std::ranges::any_of(config.propellant_ratio, [&](const auto &propellant) {
        return propellant.second > 0 && craft.resources().read(craft, i, propellant.first) <= 0;
      });
      if (dry) continue;
      thrust += config.thrust_newtons * config.thrust_direction.rotate(parts[i].angle_rad);
      mass_flow += config.thrust_newtons / (config.isp_sec * standard_gravity_m_per_s2);
    }
  }
  const double force = thrust.length();
  if (!(force > 0 && mass_flow > 0)) return {};
  const double exhaust_velocity = force / mass_flow;
  const double duration = craft.mass_properties().total_mass_kg / mass_flow *
                          -std::expm1(-magnitude / exhaust_velocity);
  if (!std::isfinite(duration)) return {};
  return duration;
}

void ManeuverNode::refresh_site(const world::Universe &universe) {
  if (execution || site.ut_sec <= universe.ut_sec()) return;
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
  if (execution) return false;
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
  if (execution) return false;
  const auto original = components();
  auto moved = *this;
  moved.site = destination;
  moved.authored_frame = destination.frame;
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
    if (other.craft != node.craft || other.id == node.id || missed_at_handoff(other)) continue;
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
  nodes_.push_back({id, craft, site, {}, {}, {}, site.frame});
  return id;
}

void ManeuverPlanner::erase(ManeuverId id) {
  std::erase_if(nodes_, [id](const ManeuverNode &node) {
    return node.id == id && !node.execution;
  });
}

const ManeuverNode *ManeuverPlanner::executing(world::CraftId craft) const {
  const auto node = std::ranges::find_if(nodes_, [craft](const auto &node) {
    return node.craft == craft && node.execution.has_value();
  });
  return node == nodes_.end() ? nullptr : &*node;
}

const CompletedManeuverBurn *ManeuverPlanner::last_burn(world::CraftId craft) const {
  for (auto it = completed_burns_.rbegin(); it != completed_burns_.rend(); ++it)
    if (it->node.craft == craft) return &*it;
  return nullptr;
}

bool ManeuverPlanner::missed_at_handoff(const ManeuverNode &node) const {
  const auto *completed = last_burn(node.craft);
  return completed && node.site.ut_sec < completed->actual_exit.epoch;
}

bool ManeuverPlanner::finish_burn(ManeuverId id, world::Universe &universe) {
  const auto *node = find(id);
  if (!node || !node->execution) return false;
  const auto craft_id = node->craft;
  const auto actual = universe.sample_live_craft(craft_id);
  if (!actual) return false;
  completed_burns_.push_back({*node, {actual->ut_sec, actual->state, actual->output_frame_id}});
  std::erase_if(nodes_, [id](const auto &node) { return node.id == id; });
  for (auto &craft : universe.crafts()) {
    if (static_cast<world::CraftId>(craft.runtime_id()) != craft_id) continue;
    if (auto *command = craft.find_auto_steer_command();
        command && command->auto_steer_mode() == craft::AutoSteerMode::maneuver)
      command->set_auto_steer_mode(craft::AutoSteerMode::manual);
    break;
  }
  return true;
}

std::optional<TrackedManeuverBurn> ManeuverPlanner::next_burn(
    const craft::Craft &craft, const world::Universe &universe, const ManeuverNode *draft
) const {
  const auto id = static_cast<world::CraftId>(craft.runtime_id());
  if (const auto *active = executing(id))
    return TrackedManeuverBurn{id, active->id, active->execution->window};
  const double now = universe.ut_sec();
  std::optional<TrackedManeuverBurn> result;
  const ManeuverNode *picked = nullptr;
  for (const auto &committed : nodes_) {
    const auto &node = draft && draft->id == committed.id ? *draft : committed;
    if (node.craft != id || node.burn_satisfied() || missed_at_handoff(node)) continue;
    if (picked &&
        std::pair{picked->site.ut_sec, picked->id} <= std::pair{node.site.ut_sec, node.id})
      continue;
    const auto window = make_burn_window(node, craft, universe);
    if (!window || (now > window->end_ut && !window->covers_time(now))) continue;
    result = TrackedManeuverBurn{id, node.id, *window};
    picked = &node;
  }
  return result;
}

std::optional<Vec2d> ManeuverPlanner::steering_direction(
    const craft::Craft &craft, const world::Universe &universe, const ManeuverNode *draft
) const {
  const auto burn = next_burn(craft, universe, draft);
  if (!burn) return {};
  const auto *node = find(burn->node);
  if (node && !node->execution && draft && draft->id == node->id) node = draft;
  if (!node || node->burn_satisfied()) return {};
  const auto remaining = node->remaining_delta_v();
  const auto magnitude = remaining.length();
  if (!std::isfinite(magnitude)) return {};
  return remaining / magnitude;
}

void ManeuverPlanner::update_maneuver_holds(world::Universe &universe) const {
  for (auto &craft : universe.crafts()) {
    auto *command = craft.find_auto_steer_command();
    if (!command || !command->auto_steer_enabled() ||
        command->auto_steer_mode() != craft::AutoSteerMode::maneuver)
      continue;
    const auto direction = steering_direction(craft, universe);
    if (direction || !executing(static_cast<world::CraftId>(craft.runtime_id())))
      command->track_maneuver_direction(direction);
  }
}

std::vector<TrackedManeuverBurn> ManeuverPlanner::prepare_burns(
    const world::Universe &universe
) const {
  std::vector<TrackedManeuverBurn> burns;
  if (nodes_.empty()) return burns;
  for (const auto &craft : universe.crafts()) {
    if (const auto burn = next_burn(craft, universe)) burns.push_back(*burn);
  }
  return burns;
}

void ManeuverPlanner::record_burns(
    std::span<const TrackedManeuverBurn> burns,
    world::Universe &universe,
    const world::TickResult &tick
) {
  if (burns.empty() || tick.blocked) return;
  for (const auto &fact : tick.facts) {
    const auto *impulse = std::get_if<world::AppliedDeltaV>(&fact);
    if (!impulse || impulse->global_delta_v_m_per_s == Vec2d{}) continue;
    const auto burn = std::ranges::find(burns, impulse->craft_id, &TrackedManeuverBurn::craft);
    if (burn == burns.end()) continue;
    auto *node = find(burn->node);
    if (!node) continue;
    if (node->execution) node->execution->last_impulse_ut = impulse->ut_sec;
    if (!burn->window.covers_time(impulse->ut_sec)) continue;
    const auto reference_frame = burn->window.reference.frame_id;
    const auto position =
        impulse->before.position + universe.reference_frames()
                                       .offset(impulse->frame, reference_frame, impulse->ut_sec)
                                       .position;
    if (!burn->window.covers_position(position)) continue;

    if (!node->execution) {
      const auto &reference = burn->window.reference;
      auto planned_exit = reference;
      planned_exit.state.velocity += node->planned_delta_v - node->delivered_delta_v;
      node->site = {reference.epoch, reference.frame_id, reference.state};
      node->execution = ManeuverExecution{
          burn->window,
          {impulse->ut_sec, impulse->before, impulse->frame},
          planned_exit,
          impulse->ut_sec
      };
    }
    node->delivered_delta_v += impulse->global_delta_v_m_per_s;
  }

  for (const auto &burn : burns) {
    const auto *node = find(burn.node);
    if (node && node->execution && node->burn_satisfied() &&
        universe.ut_sec() - node->execution->last_impulse_ut >= burn_settle_sec)
      (void)finish_burn(burn.node, universe);
  }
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
  if (node.execution) return node.execution->planned_exit;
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
