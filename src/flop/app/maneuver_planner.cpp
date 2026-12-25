#include "flop/app/maneuver_planner.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <numbers>
#include <tuple>
#include <utility>

#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {
namespace {

constexpr double burn_angle_margin = 15 * std::numbers::pi / 180;
constexpr double burn_settle_sec = 0.25;
// Observed delta-v below this magnitude is coasting noise from differencing two
// independently propagated states; it neither records nor resets the settle timer.
constexpr double min_observed_delta_v_m_per_s = 1e-6;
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
  const orbit::OrbitState reference{site.ut_sec, site.state, site.origin_id};
  const double mu = universe.orbital_origins().origin(site.origin_id).gravitational_parameter;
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
  if (orientation == 0) return ut >= start_ut && ut <= end_ut;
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
  if (orientation == 0) {
    const auto reference_position = reference.state.position;
    return native_position.dot(reference_position) > 0 &&
           std::abs(
               std::atan2(
                   native_position.cross(reference_position),
                   native_position.dot(reference_position)
               )
           ) <= burn_angle_margin;
  }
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
  moved.authored_origin = destination.origin_id;
  if (!moved.set_components(original)) return false;
  moved.delivered_delta_v = {};
  *this = moved;
  return true;
}

const ManeuverNode *ManeuverPlanner::find(ManeuverId id) const {
  const auto match = std::ranges::find(nodes_, id, &ManeuverNode::id);
  return match == nodes_.end() ? nullptr : &*match;
}

ManeuverNode *ManeuverPlanner::mutable_node(ManeuverId id) {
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
  const auto id = requests_.next_id_++;
  nodes_.push_back({id, craft, site, {}, {}, {}, site.origin_id});
  return id;
}

void ManeuverPlanner::erase(ManeuverId id) {
  incoming_.erase(id);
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

ManeuverId ManeuverRequests::create(
    world::CraftId craft, ManeuverSite site, const ManeuverNode *predecessor
) {
  const auto id = next_id_++;
  pending_.emplace_back(
      Create{id, craft, site, predecessor ? std::optional{Target{*predecessor}} : std::nullopt}
  );
  return id;
}

bool ManeuverRequests::creating(ManeuverId id) const {
  return std::ranges::any_of(pending_, [id](const auto &request) {
    const auto *create = std::get_if<Create>(&request);
    return create && create->id == id;
  });
}

std::uint64_t ManeuverRequests::edit(const ManeuverNode &draft, std::uint64_t previous) {
  if (const auto *prior = pending_edit(previous); prior && prior->id == draft.id) {
    pending_[previous - first_ticket_] = draft;
    return previous;
  }
  pending_.emplace_back(draft);
  return first_ticket_ + pending_.size() - 1;
}

const ManeuverNode *ManeuverRequests::pending_edit(std::uint64_t ticket) const {
  if (ticket < first_ticket_) return nullptr;
  const auto index = ticket - first_ticket_;
  return index < pending_.size() ? std::get_if<ManeuverNode>(&pending_[index]) : nullptr;
}

void ManeuverRequests::erase(const ManeuverNode &node, std::uint64_t previous) {
  // Deleting immediately after editing cancels this editor's pending draft.
  if (const auto *prior = pending_edit(previous); prior && prior->id == node.id)
    pending_[previous - first_ticket_] = Erase{Target{node}};
  else pending_.emplace_back(Erase{Target{node}});
}

void ManeuverRequests::finish(const ManeuverNode &node) {
  pending_.emplace_back(Finish{Target{node}});
}

const ManeuverNode *ManeuverPlanner::first_in_route(world::CraftId craft) const {
  if (const auto *active = executing(craft)) return active;
  const ManeuverNode *first = nullptr;
  for (const auto &node : nodes_) {
    if (node.craft == craft && !missed_at_handoff(node) &&
        (!first || std::pair{node.site.ut_sec, node.id} < std::pair{first->site.ut_sec, first->id}))
      first = &node;
  }
  return first;
}

bool ManeuverPlanner::can_insert(
    world::CraftId craft, std::optional<ManeuverId> predecessor, double ut
) const {
  if (!std::isfinite(ut)) return false;
  if (!predecessor) {
    const auto *first = first_in_route(craft);
    return !first || (!first->execution && ut < first->site.ut_sec);
  }
  const auto *producer = find(*predecessor);
  if (!producer || producer->craft != craft || missed_at_handoff(*producer) ||
      ut <= producer->site.ut_sec)
    return false;
  const auto producer_order = std::pair{producer->site.ut_sec, producer->id};
  return std::ranges::none_of(nodes_, [&](const auto &node) {
    return node.craft == craft && !missed_at_handoff(node) && node.site.ut_sec <= ut &&
           std::pair{node.site.ut_sec, node.id} > producer_order;
  });
}

void ManeuverPlanner::apply_requests(world::Universe &universe) {
  using Requests = ManeuverRequests;
  const auto current = [&](const Requests::Target &target) {
    const auto *node = find(target.id);
    return node && node->craft == target.craft && node->edit_revision == target.revision;
  };
  for (const auto &request : requests_.pending_) {
    if (const auto *create = std::get_if<Requests::Create>(&request)) {
      const auto &parent = create->predecessor;
      const auto &site = create->site;
      if (!universe.find_craft(create->craft) || site.ut_sec < universe.ut_sec() ||
          !universe.orbital_origins().has_origin(site.origin_id) ||
          !is_finite(site.state.position) || !is_finite(site.state.velocity) ||
          (parent && !current(*parent)) ||
          !can_insert(
              create->craft, parent ? std::optional{parent->id} : std::nullopt, site.ut_sec
          ))
        continue;
      nodes_.push_back({create->id, create->craft, site, {}, {}, {}, site.origin_id});
    } else if (const auto *draft = std::get_if<ManeuverNode>(&request)) {
      const auto *node = find(draft->id);
      if (node &&
          (draft->site.ut_sec == node->site.ut_sec || draft->site.ut_sec >= universe.ut_sec()))
        commit_edit(*draft);
    } else if (const auto *remove = std::get_if<Requests::Erase>(&request)) {
      if (current(remove->target)) erase(remove->target.id);
    } else {
      const auto &target = std::get<Requests::Finish>(request).target;
      if (current(target)) finish_burn(target.id, universe);
    }
  }
  requests_.first_ticket_ += requests_.pending_.size();
  requests_.pending_.clear();
}

bool ManeuverPlanner::finish_burn(ManeuverId id, world::Universe &universe) {
  const auto *node = find(id);
  if (!node || !node->execution) return false;
  const auto craft_id = node->craft;
  const auto actual = universe.sample_live_craft(craft_id);
  if (!actual) return false;
  incoming_.erase(id);
  completed_burns_.push_back({*node, {actual->ut_sec, actual->state, actual->output_origin_id}});
  std::erase_if(nodes_, [id](const auto &node) { return node.id == id; });
  return true;
}

std::optional<TrackedManeuverBurn> ManeuverPlanner::next_burn(
    const craft::Craft &craft, const world::Universe &universe, const ManeuverNode *draft
) const {
  const auto id = static_cast<world::CraftId>(craft.runtime_id());
  const auto track = [&](ManeuverId node, const ManeuverBurnWindow &window) {
    return TrackedManeuverBurn{id, node, window, {}};
  };
  if (const auto *active = executing(id)) return track(active->id, active->execution->window);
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
    result = track(node.id, *window);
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

std::vector<ManeuverGuidance> ManeuverPlanner::maneuver_guidance(
    const world::Universe &universe
) const {
  std::vector<ManeuverGuidance> guidance;
  for (const auto &craft : universe.crafts()) {
    const auto *command = craft.find_auto_steer_command();
    if (!command || !command->auto_steer_enabled() ||
        command->auto_steer_mode() != craft::AutoSteerMode::maneuver)
      continue;
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    if (next_burn(craft, universe)) guidance.push_back({id, steering_direction(craft, universe)});
  }
  return guidance;
}

std::vector<TrackedManeuverBurn> ManeuverPlanner::prepare_burns(
    const world::Universe &universe
) const {
  std::vector<TrackedManeuverBurn> burns;
  if (nodes_.empty()) return burns;
  for (const auto &craft : universe.crafts()) {
    auto burn = next_burn(craft, universe);
    if (!burn) continue;
    // Capture the pre-step committed state for the execution entry record. An
    // unrepresentable seed leaves no sample; that craft's burn records nothing this step.
    try {
      if (const auto before = universe.sample_live_craft(burn->craft)) {
        burn->before = orbit::OrbitState{before->ut_sec, before->state, before->output_origin_id};
      }
    } catch (const std::exception &) {
      // leave the observation unavailable
    }
    burns.push_back(*burn);
  }
  return burns;
}

void ManeuverPlanner::record_burns(
    std::span<const TrackedManeuverBurn> burns, world::Universe &universe, bool blocked
) {
  if (burns.empty() || blocked) return;
  const double now = universe.ut_sec();
  const auto &origins = universe.orbital_origins();
  for (const auto &burn : burns) {
    if (!burn.before || burn.before->epoch >= now || universe.craft_is_frozen(burn.craft)) continue;
    auto *node = mutable_node(burn.node);
    if (!node) continue;

    // Measure burn progress as the velocity still needed to reach the planned post-burn
    // orbit, evaluated at the maneuver's scheduled UT. Coast the craft's current committed
    // state along its own conic to t_ref and compare with the target velocity there. This
    // depends only on the current state, so thrust in any direction is accounted for.
    const auto &window_reference = burn.window.reference;
    const double t_ref = window_reference.epoch;
    const auto reference_frame = window_reference.origin_id;
    const auto to_reference =
        [&](const orbit::StateVectors &state, orbit::OriginId from, double ut) {
          if (from == reference_frame) return state;
          const auto offset = origins.offset(from, reference_frame, ut);
          return orbit::StateVectors{
              state.position + offset.position, state.velocity + offset.velocity
          };
        };

    orbit::StateVectors current_at_ref;
    std::optional<orbit::StateVectors> before_reference;
    try {
      const auto after = universe.sample_live_craft(burn.craft);
      if (!after) continue;
      const orbit::OrbitState current{now, after->state, after->output_origin_id};
      const auto sample = orbit::sample_conic(origins, current, t_ref);
      current_at_ref = to_reference(sample.state, sample.native_origin_id, t_ref);
      if (!node->execution)
        before_reference =
            to_reference(burn.before->state, burn.before->origin_id, burn.before->epoch);
    } catch (const std::exception &) {
      continue;
    }
    const auto target_velocity = window_reference.state.velocity + node->planned_delta_v;
    const auto remaining = target_velocity - current_at_ref.velocity;
    const auto delivered = node->planned_delta_v - remaining;

    // A step that effected thrust changes the remaining-to-target; otherwise the craft
    // only coasted and the remaining is unchanged (settle window keeps ticking).
    const bool effected =
        (delivered - node->delivered_delta_v).length() >= min_observed_delta_v_m_per_s;
    if (node->execution && effected) node->execution->last_impulse_ut = now;
    if (burn.window.covers_time(now) && burn.window.covers_position(current_at_ref.position)) {
      if (!node->execution && effected) {
        // freeze the planned exit at the first eligible observation.
        auto planned_exit = window_reference;
        planned_exit.state.velocity += node->planned_delta_v;
        node->site = {window_reference.epoch, window_reference.origin_id, window_reference.state};
        node->execution = ManeuverExecution{
            burn.window, {burn.before->epoch, *before_reference, reference_frame}, planned_exit, now
        };
      }
      if (node->execution) node->delivered_delta_v = delivered;
    }

    if (node->execution && node->burn_satisfied() &&
        now - node->execution->last_impulse_ut >= burn_settle_sec)
      (void)finish_burn(burn.node, universe);
  }
}

const orbit::OrbitForecast *request_maneuver_coverage(
    world::Universe &universe, world::CraftId id, double ut_sec
) {
  return universe.predict_craft(id, ut_sec, 1024);
}

bool ManeuverPlanner::commit_edit(const ManeuverNode &draft) {
  auto *node = mutable_node(draft.id);
  if (!node || node->execution || node->craft != draft.craft ||
      node->edit_revision != draft.edit_revision || !is_finite(draft.planned_delta_v))
    return false;
  if (node->site.ut_sec != draft.site.ut_sec) {
    if (!std::isfinite(draft.site.ut_sec) || !neighbors(*node).allows(draft.site.ut_sec))
      return false;
    node->site = draft.site;
    node->authored_origin = draft.authored_origin;
    node->delivered_delta_v = {};
  }
  node->planned_delta_v = draft.planned_delta_v;
  node->requested_time = draft.requested_time;
  node->edit_status = ManeuverEditStatus::ready;
  ++node->edit_revision;
  return true;
}

// resolve the chain in flight order, independently of display horizons and redraws
void ManeuverPlanner::update_plans(world::Universe &universe) {
  apply_requests(universe);
  if (nodes_.empty()) return;
  std::vector<ManeuverNode *> ordered;
  for (auto &node : nodes_) {
    if (missed_at_handoff(node)) continue;
    if (const auto *active = executing(node.craft);
        active && std::pair{node.site.ut_sec, node.id} < std::pair{active->site.ut_sec, active->id})
      continue;
    ordered.push_back(&node);
  }
  std::ranges::sort(ordered, {}, [](const auto *node) {
    return std::tuple{node->craft, node->site.ut_sec, node->id};
  });
  const auto &origins = universe.orbital_origins();
  const ManeuverNode *previous = nullptr;
  bool chain_valid = true;
  for (auto *node : ordered) {
    if (previous && previous->craft != node->craft) {
      previous = nullptr;
      chain_valid = true;
    }
    const auto *parent = std::exchange(previous, node);
    if (!chain_valid) continue;
    if (node->execution) {
      node->requested_time.reset();
      continue;
    }
    auto &request = node->requested_time;
    const auto fail = [&](ManeuverEditStatus status) {
      request.reset();
      node->edit_status = status;
    };
    if (request && (!std::isfinite(request->ut) || request->ut < universe.ut_sec()))
      fail(ManeuverEditStatus::passed);
    if (request && !neighbors(*node).allows(request->ut))
      fail(ManeuverEditStatus::crosses_neighbor);
    if (!request && node->site.ut_sec < universe.ut_sec()) continue;

    const double ut = request ? request->ut : node->site.ut_sec;
    try {
      const orbit::OrbitPatchSegments *coverage = nullptr;
      if (!parent) {
        const auto *forecast = request_maneuver_coverage(universe, node->craft, ut);
        if (forecast) coverage = &forecast->segments;
      } else {
        orbit::OrbitState seed{parent->site.ut_sec, parent->site.state, parent->site.origin_id};
        seed.state.velocity += parent->remaining_delta_v();
        if (parent->execution) seed = parent->execution->planned_exit;
        auto it = incoming_.find(node->id);
        if (it == incoming_.end() || it->second.seed != seed) {
          it =
              incoming_
                  .insert_or_assign(
                      node->id,
                      IncomingOrbit{seed, orbit::build_patches(origins, seed, seed.epoch, ut, 1024)}
                  )
                  .first;
        } else if (it->second.coverage.searched_through < ut) {
          (void)orbit::extend_patches(origins, it->second.coverage, ut, 1024);
        }
        coverage = &it->second.coverage;
      }
      const auto point = coverage ? coverage->sample_at(ut, origins) : std::nullopt;
      if (!point) {
        chain_valid = false;
        if (request &&
            (!coverage || !coverage->endpoint_resolved || coverage->searched_through >= ut))
          fail(ManeuverEditStatus::unavailable);
        continue;
      }
      ManeuverSite site{ut, point->native_origin_id, point->state};
      if (!request) node->site = site;
      else {
        const auto *patch = coverage->patch_at(ut);
        if (request->source && (!patch || patch->orbit != *request->source))
          fail(ManeuverEditStatus::changed_orbit);
        else if (!node->move_to(site)) fail(ManeuverEditStatus::no_direction);
        else {
          request.reset();
          ++node->edit_revision;
        }
      }
    } catch (const std::exception &) {
      if (request) fail(ManeuverEditStatus::unavailable);
      chain_valid = false;
    }
  }
}

std::optional<ManeuverSite> verified_maneuver_site(
    const world::Universe &universe, world::CraftId id, double ut_sec
) {
  if (!std::isfinite(ut_sec) || ut_sec < universe.ut_sec() || universe.landed_state(id)) return {};
  const auto committed = universe.sample_live_craft(id);
  if (!committed || !committed->craft) return {};
  if (ut_sec == committed->ut_sec)
    return ManeuverSite{ut_sec, committed->output_origin_id, committed->state};

  const auto *craft = universe.find_craft(id);
  const auto &forecast = craft->forecast();
  if (forecast.source_seed_revision != committed->craft->seed_revision) return {};
  const auto sample = forecast.segments.sample_at(ut_sec, universe.orbital_origins());
  if (!sample) return {};
  return ManeuverSite{ut_sec, sample->native_origin_id, sample->state};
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
  return orbit::OrbitState{site->ut_sec, state, site->origin_id};
}

} // namespace flop::app
