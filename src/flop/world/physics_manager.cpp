#include "flop/world/physics_manager.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"

namespace flop::world {
namespace {

constexpr double RELEASE_MARGIN_METERS = 1.0;
constexpr double RAILS_POSITION_ERROR_METERS = 0.001;
constexpr double RAILS_ANGLE_ERROR_RAD = 0.001;
constexpr double RAILS_VELOCITY_ERROR_M_PER_S = 0.01;
constexpr double RAILS_SPIN_ERROR_RAD_PER_S = 0.01;

// Apply the entry lead and release hysteresis to tracked neighbors.
bool needs_assembly(
    Universe &universe,
    CraftId anchor,
    double anchor_radius,
    CraftId id,
    bool resident,
    double horizon
) {
  const double radius = anchor_radius + universe.craft_interaction_radius_meters(id).value();
  const double margin = resident ? RELEASE_MARGIN_METERS : 0;
  const double forecast_end = std::ceil(horizon / ADMISSION_LEAD_SEC) * ADMISSION_LEAD_SEC;
  const auto pair = universe.predict_craft_interaction(anchor, id, radius + margin, forecast_end);
  // keep an existing shadow when the search could not clear the release interval
  if (resident && !pair.complete && pair.searched_through_ut_sec <= horizon) return true;
  return pair.within_baseline || (pair.encounter && pair.encounter->ut_sec <= horizon) ||
         (pair.time_to_impact_sec && *pair.time_to_impact_sec <= horizon - universe.ut_sec());
}

bool fits_rails_motion(
    const craft::Craft &craft,
    const physics::PhysicsNeighborhood &world,
    const orbit::OrbitState &center_of_mass
) {
  const auto rigid = craft.sample_parts(center_of_mass, world.snapshot());
  for (std::size_t index = 0; index < rigid.size(); ++index) {
    const auto actual = world.part_state(static_cast<CraftId>(craft.runtime_id()), index);
    const auto &expected = rigid[index];
    const bool within_tolerance =
        (actual.pose.position_meters - expected.pose.position_meters).length() <=
            RAILS_POSITION_ERROR_METERS &&
        std::abs(shortest_angle_delta(actual.pose.angle_rad, expected.pose.angle_rad)) <=
            RAILS_ANGLE_ERROR_RAD &&
        (actual.velocity_m_per_s - expected.velocity_m_per_s).length() <=
            RAILS_VELOCITY_ERROR_M_PER_S &&
        std::abs(actual.angular_velocity_rad_per_s - expected.angular_velocity_rad_per_s) <=
            RAILS_SPIN_ERROR_RAD_PER_S;
    if (!within_tolerance) {
      return false;
    }
  }
  return true;
}

} // namespace

PhysicsManager::Active::Active(
    CraftId anchor,
    int count,
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &state,
    const RecenterThresholds &thresholds
) :
    anchor_id(anchor), substeps(count), recenter(thresholds), frame(state, thresholds),
    world(origins, frame.snapshot()) {}

void PhysicsManager::Active::add(
    Universe::CraftEntry &entry,
    const orbit::OrbitState &center,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    LocalPhysicsPolicy policy
) {
  auto &craft = *entry.craft;
  const auto id = static_cast<CraftId>(craft.runtime_id());
  if (waiting.contains(id)) throw std::invalid_argument("Craft is already tracked");
  std::vector<physics::PartColliders> geometry(colliders.begin(), colliders.end());
  const auto [it, inserted] =
      members.try_emplace(id, Member{weld, policy, policy == LocalPhysicsPolicy::manual});
  if (!inserted) throw std::invalid_argument("Craft is already in local physics");
  try {
    world.add_craft(craft, center, colliders, weld);
    entry.colliders = std::move(geometry);
  } catch (...) {
    if (world.contains(id)) world.remove_craft(id);
    members.erase(it);
    throw;
  }
}

bool PhysicsManager::Step::contains(CraftId id) const {
  return std::ranges::any_of(neighborhoods, [&](const auto &item) {
    return item.second.inputs.contains(id);
  });
}

const PhysicsManager::Outcome *PhysicsManager::Step::outcome(CraftId id) const {
  for (const auto &[local, step] : neighborhoods) {
    if (const auto it = step.outcomes.find(id); it != step.outcomes.end()) return &it->second;
  }
  return nullptr;
}

void PhysicsManager::Outcome::coast_if_needed(craft::Craft &craft, double dt_sec) const {
  if (motion) return;
  // plugins already ran during the solve, so only the analytical coast remains
  craft.newtonian().coast(rails_start_inertia, dt_sec);
  craft.newtonian().coast(craft.mass_properties().moment_of_inertia_kg_m2, 0);
}

std::optional<BlockedTick> PhysicsManager::Active::prepare(
    Universe &universe,
    NeighborhoodStep &step,
    double next_ut_sec,
    bool retry,
    std::span<const CraftId> excluded
) {
  step.frame_step = frame.prepare_step(universe.origins_, next_ut_sec, retry);
  if (!step.frame_step) {
    return BlockedTick{
        anchor_id,
        next_ut_sec,
        std::nullopt,
        TickBlockReason::incomplete_coverage,
        "Local physics frame did not reach the requested UT"
    };
  }
  const double horizon = std::max(next_ut_sec, universe.ut_sec_ + ADMISSION_LEAD_SEC);
  const auto unavailable = [&](CraftId id) {
    return std::ranges::find(excluded, id) != excluded.end();
  };
  const bool anchor_excluded = unavailable(anchor_id);
  std::optional<double> anchor_radius;
  const auto needed = [&](CraftId id) {
    if (!anchor_radius) anchor_radius = universe.craft_interaction_radius_meters(anchor_id).value();
    const bool resident = world.contains(id);
    if (needs_assembly(universe, anchor_id, *anchor_radius, id, resident, horizon)) return true;
    // keep a boundary admission while its existing neighbor still needs the same solver
    return resident && std::ranges::any_of(members, [&](const auto &item) {
             const auto &[other_id, member] = item;
             if (other_id == id || unavailable(other_id)) return false;
             if (member.admission_neighbor != id && members.at(id).admission_neighbor != other_id)
               return false;
             const double radius = universe.craft_interaction_radius_meters(other_id).value();
             return needs_assembly(universe, other_id, radius, id, true, horizon);
           });
  };

  CraftId current = anchor_id;
  const auto prepare_input = [&](CraftId id) {
    step.inputs[id].accelerations_m_per_s2 =
        world.effective_accelerations(id, step.frame_step->motion(), universe);
  };
  try {
    for (const auto &[id, member] : members) {
      current = id;
      if (unavailable(id)) {
        step.excludes_member = true;
        continue;
      }
      if (!anchor_excluded && member.automatic && !member.authoritative &&
          !universe.physics_manager_->controlled(universe, id) &&
          universe.physics_manager_->can_return_to_rails(universe, id) && !needed(id)) {
        step.leaving.push_back(id);
      } else {
        prepare_input(id);
      }
    }
    for (const auto &[id, member] : waiting) {
      current = id;
      if (anchor_excluded || unavailable(id) || universe.physics_manager_->find(id) || !needed(id))
        continue;
      const auto center = universe.sample_live_craft(id).value();
      step.entering.push_back(id);
      world.add_craft(
          universe.craft(id),
          {center.ut_sec, center.state, center.output_origin_id},
          universe.craft_.at(id).colliders,
          member.weld
      );
      prepare_input(id);
    }
  } catch (const std::domain_error &error) {
    return BlockedTick{
        current, next_ut_sec, std::nullopt, TickBlockReason::invalid_trajectory, error.what()
    };
  }
  return std::nullopt;
}

void PhysicsManager::Active::rollback_preparation(const NeighborhoodStep &step) {
  for (const auto id : step.entering)
    if (world.contains(id)) world.remove_craft(id);
}

void PhysicsManager::Active::apply_membership(Universe &universe, const NeighborhoodStep &step) {
  for (const auto id : step.leaving) {
    universe.physics_manager_->transfer_to_rails(universe, id);
    waiting.insert(members.extract(id));
  }
  for (const auto id : step.entering)
    members.insert(waiting.extract(id));
}

void PhysicsManager::Active::collect_inputs(
    Universe &universe, NeighborhoodStep &step, double dt_sec, bool pilot_locked
) {
  for (const auto &[id, member] : members) {
    auto &registered = *universe.craft_.at(id).craft;
    auto &outcome = step.outcomes[id];
    if (!member.authoritative) {
      outcome.rails_start_inertia = registered.mass_properties().moment_of_inertia_kg_m2;
    }
    const auto &start = registered.orbit_state();
    const auto start_state = registered.state_at(universe.ut_sec_);
    registered.tick_part_plugins({
        universe.ut_sec_,
        dt_sec,
        start.origin_id,
        start_state,
        pilot_locked,
        orbit::orbital_orientation(start_state),
    });

    auto &input = step.inputs.at(id);
    auto &part_masses_kg = input.part_masses_kg;
    part_masses_kg.reserve(registered.parts().size());
    for (const auto &part : registered.parts()) {
      part_masses_kg.push_back(registered.resources().part_mass_kg(part));
    }

    input.loads = registered.newtonian().pending_part_loads();
    outcome.physics_event = std::ranges::any_of(input.loads, [](const craft::PartLoad &load) {
      return load.force_in_part_newtons != Vec2d{} || load.torque_newton_meters != 0;
    });
  }
}

void PhysicsManager::Active::solve(Universe &universe, NeighborhoodStep &step) {
  const auto &candidate = step.frame_step->motion().end();
  world.step_in_frame(step.inputs, candidate, substeps);
  for (auto &[id, outcome] : step.outcomes) {
    auto &registered = *universe.craft_.at(id).craft;
    registered.newtonian().clear_part_loads();
    outcome.physics_event = outcome.physics_event || world.had_contact_impulse(id);
    if (members.at(id).authoritative || outcome.physics_event) {
      const auto assembly = world.assembly_motion(id);
      outcome.motion = SolvedLocalMotion{
          candidate.from_local(
              universe.origins_, assembly.center_of_mass, candidate.origin.origin_id
          ),
          assembly.angular_momentum_kg_m2_per_s,
      };
    }
  }
}

void PhysicsManager::Active::finish(
    Universe &universe, NeighborhoodStep &step, double next_ut_sec
) {
  const auto &anchor = universe.craft(anchor_id);
  const auto anchor_result = step.outcomes.find(anchor_id);
  const auto anchor_endpoint =
      anchor_result != step.outcomes.end() && anchor_result->second.motion
          ? anchor_result->second.motion->center_of_mass
          : orbit::OrbitState{next_ut_sec, anchor.state_at(next_ut_sec), anchor.origin_id()};
  const auto committed_frame = frame.finish_step(std::move(*step.frame_step), anchor_endpoint);
  world.finish_frame_step(*committed_frame);

  for (const auto &[id, outcome] : step.outcomes) {
    commit(id, universe.craft_.at(id), outcome, next_ut_sec);
  }
}

void PhysicsManager::Active::commit(
    CraftId id, Universe::CraftEntry &entry, const Outcome &outcome, double next_ut_sec
) {
  auto &registered = *entry.craft;
  auto &member = members.at(id);
  bool stays_authoritative = outcome.motion.has_value();
  if (outcome.motion) {
    const auto parts = registered.parts();
    const auto command_part = std::ranges::find_if(parts, [](const craft::Part &part) {
      return part.get_plugin<craft::plugin::CommandPlugin>() != nullptr;
    });
    const auto heading_index = command_part == parts.end() ? 0 : command_part - parts.begin();
    const auto heading = world.part_state(id, heading_index);
    auto &newtonian = registered.newtonian();
    newtonian.set_solved_attitude(
        heading.pose.angle_rad - registered.parts()[heading_index].angle_rad,
        heading.angular_velocity_rad_per_s,
        outcome.motion->angular_momentum_kg_m2_per_s
    );
    registered.install_orbit_seed(outcome.motion->center_of_mass);
    const bool quiet = !outcome.physics_event && !world.has_touching_contacts(id) &&
                       fits_rails_motion(registered, world, outcome.motion->center_of_mass);
    if (!quiet) {
      member.quiet_since_ut.reset();
    } else if (!member.quiet_since_ut) {
      member.quiet_since_ut = next_ut_sec;
    } else if (
        member.policy == LocalPhysicsPolicy::event_driven &&
        next_ut_sec - *member.quiet_since_ut >= RAILS_QUIET_SEC
    ) {
      newtonian.coast(registered.mass_properties().moment_of_inertia_kg_m2, 0);
      stays_authoritative = false;
      member.quiet_since_ut.reset();
    }
  } else {
    const orbit::OrbitState rails_endpoint{
        next_ut_sec, registered.state_at(next_ut_sec), registered.origin_id()
    };
    if (!fits_rails_motion(registered, world, rails_endpoint)) {
      world.reseed(registered, rails_endpoint, entry.colliders, member.weld);
    }
  }

  member.authoritative = stays_authoritative;
}

std::vector<CoordState> Universe::sample_craft_parts(
    CraftId id, const CoordFrameSnapshot &frame
) const {
  if (frame.origin.epoch != ut_sec_) {
    throw std::invalid_argument("Part sampling requires a frame at committed UT");
  }
  const auto &registered = craft(id);
  if (physics_manager_->authoritative(id)) {
    const auto &world = *physics_manager_->neighborhood(id);
    const auto transform = CoordTransform::between(origins_, world.snapshot(), frame);
    auto states = world.part_states(id);
    for (auto &state : states)
      state = transform.transform_state(state);
    return states;
  }

  const auto sample = sample_live_craft(id).value();
  return registered.sample_parts({sample.ut_sec, sample.state, sample.output_origin_id}, frame);
}

void PhysicsManager::start(
    Universe &universe,
    CraftId craft_id,
    CraftId anchor_id,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    const RecenterThresholds &thresholds,
    int substeps,
    LocalPhysicsPolicy policy
) {
  if (find(craft_id)) throw std::logic_error("Craft already has a local physics world");
  if (substeps <= 0) throw std::invalid_argument("Local physics requires a positive substep count");

  auto &entry = universe.craft_.at(craft_id);
  const auto anchor = universe.sample_live_craft(anchor_id);
  if (!anchor) throw std::domain_error("Local physics anchor has no committed orbital state");
  const auto center = universe.sample_live_craft(craft_id);
  if (!center) throw std::domain_error("Local physics craft has no committed orbital state");
  const orbit::OrbitState anchor_state{universe.ut_sec_, anchor->state, anchor->output_origin_id};
  const orbit::OrbitState center_state{universe.ut_sec_, center->state, center->output_origin_id};
  auto local =
      std::make_unique<Active>(anchor_id, substeps, universe.origins_, anchor_state, thresholds);
  radius_cache_.erase(craft_id);
  local->add(entry, center_state, colliders, weld, policy);
  active_.push_back(std::move(local));
}

void PhysicsManager::add_craft(
    Universe &universe,
    CraftId craft_id,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    LocalPhysicsPolicy policy
) {
  if (!primary()) throw std::logic_error("Start a local physics world before adding craft");
  if (find(craft_id)) throw std::invalid_argument("Craft is already in local physics");
  auto &entry = universe.craft_.at(craft_id);
  const auto center = universe.sample_live_craft(craft_id).value();
  radius_cache_.erase(craft_id);
  primary()->add(
      entry, {universe.ut_sec_, center.state, center.output_origin_id}, colliders, weld, policy
  );
}

void PhysicsManager::track_craft(
    Universe &universe,
    CraftId craft_id,
    std::vector<physics::PartColliders> colliders,
    const physics::WeldSettings &weld
) {
  if (!primary() || !primary()->members.contains(primary()->anchor_id))
    throw std::logic_error("Tracking requires a local physics anchor with colliders");
  auto &local = *primary();
  auto &entry = universe.craft_.at(craft_id);
  auto &registered = *entry.craft;
  if (find(craft_id) || local.waiting.contains(craft_id))
    throw std::invalid_argument("Craft is already tracked or in local physics");

  physics::validate_assembly_setup(registered, colliders, weld);
  radius_cache_.erase(craft_id);
  local.waiting.emplace(craft_id, Member{weld, LocalPhysicsPolicy::event_driven, false, {}, true});
  entry.colliders = std::move(colliders);
}

bool PhysicsManager::can_return_to_rails(const Universe &universe, CraftId craft_id) const {
  const auto *local = find(craft_id);
  if (!local || local->world.snapshot().origin.epoch != universe.ut_sec_) return false;
  const auto found = local->members.find(craft_id);
  const auto &member = found->second;
  if (member.authoritative &&
      (!member.quiet_since_ut || universe.ut_sec_ - *member.quiet_since_ut < RAILS_QUIET_SEC)) {
    return false;
  }
  const auto &registered = universe.craft(craft_id);
  return !local->world.has_touching_contacts(craft_id) && registered.control().throttle() == 0 &&
         registered.control().manual_steering() == 0 &&
         registered.newtonian().pending_part_loads().empty();
}

bool PhysicsManager::return_to_rails(Universe &universe, CraftId craft_id) {
  if (!can_return_to_rails(universe, craft_id)) return false;
  release_craft(universe, craft_id);
  return true;
}

bool PhysicsManager::return_to_rails_for_warp(Universe &universe) {
  if (active_.empty() || std::ranges::any_of(active_, [&](const auto &local) {
        return local->world.snapshot().origin.epoch != universe.ut_sec_;
      }))
    return false;
  for (const auto &local : active_)
    for (const auto &[id, member] : local->members)
      publish_rails_motion(universe, id);
  active_.clear();
  return true;
}

void PhysicsManager::publish_rails_motion(Universe &universe, CraftId craft_id) {
  if (authoritative(craft_id)) {
    auto &entry = universe.craft_.at(craft_id);
    auto &craft = *entry.craft;
    auto &newtonian = craft.newtonian();

    // The tick publishes the solved COM before narrowing the rebased part states.
    const auto sample = universe.sample_craft_orbit(entry, entry.published_seed.origin_id);
    const orbit::OrbitState seed{universe.ut_sec_, sample.state, sample.output_origin_id};
    const auto mu = universe.origins_.origin(seed.origin_id).gravitational_parameter;
    (void)orbit::UniversalPropagator(mu, seed);

    const double inertia = craft.mass_properties().moment_of_inertia_kg_m2;
    craft.install_orbit_seed(seed);
    // Keep the published command heading and assembly momentum. Rails uses rigid inertia.
    newtonian.coast(inertia, 0);
    entry.published_seed = craft.orbit_state();
    entry.published_seed_revision = craft.seed_revision();
  }
}

void PhysicsManager::copy_assembly(
    const Universe &universe,
    CraftId id,
    const physics::PhysicsNeighborhood &source,
    physics::PhysicsNeighborhood &destination
) {
  assert(source.snapshot().origin.epoch == universe.ut_sec_);
  assert(&source == &destination || !destination.contains(id));
  const auto assembly = source.export_assembly(id);
  const auto transform =
      CoordTransform::between(universe.origins_, assembly.frame, destination.snapshot());
  destination.import_assembly(universe.craft(id), assembly, transform);
}

void PhysicsManager::transfer_assembly(
    const Universe &universe,
    CraftId id,
    physics::PhysicsNeighborhood &source,
    physics::PhysicsNeighborhood &destination
) {
  copy_assembly(universe, id, source, destination);
  if (&source != &destination) source.remove_craft(id);
}

void PhysicsManager::transfer_to_rails(Universe &universe, CraftId craft_id) {
  publish_rails_motion(universe, craft_id);
  find(craft_id)->world.remove_craft(craft_id);
}

void PhysicsManager::release_craft(Universe &universe, CraftId craft_id) {
  auto *local = find(craft_id);
  transfer_to_rails(universe, craft_id);
  local->members.erase(craft_id);
  if (craft_id == local->anchor_id) {
    local->waiting.clear();
    if (!local->members.empty()) choose_anchor(universe, *local);
    for (auto &[id, member] : local->members)
      member.automatic = false;
  }
  if (local->members.empty())
    std::erase_if(active_, [&](const auto &item) { return item.get() == local; });
}

void PhysicsManager::choose_anchor(const Universe &universe, Active &local) const {
  std::optional<std::tuple<bool, double, CraftId>> best;
  for (const auto &[id, member] : local.members) {
    const auto center = local.world.assembly_motion(id).center_of_mass;
    double max_offset = 0;
    for (const auto &[other, neighbor] : local.members) {
      if (id == other) continue;
      const auto state = local.world.assembly_motion(other).center_of_mass;
      max_offset = std::max({
          max_offset,
          (state.position - center.position).length() / local.recenter.position_meters,
          (state.velocity - center.velocity).length() / local.recenter.velocity_m_per_s,
      });
    }
    const auto score = std::tuple{!controlled(universe, id), max_offset, id};
    if (!best || score < *best) best = score;
  }
  local.anchor_id = std::get<2>(*best);
}

PhysicsManager::Active *PhysicsManager::primary() const noexcept {
  return active_.empty() ? nullptr : active_.front().get();
}

PhysicsManager::Active *PhysicsManager::find(CraftId id) const noexcept {
  for (const auto &local : active_)
    if (local->members.contains(id)) return local.get();
  return nullptr;
}

const physics::PhysicsNeighborhood *PhysicsManager::neighborhood(CraftId id) const noexcept {
  const auto *local = find(id);
  return local ? &local->world : nullptr;
}

bool PhysicsManager::authoritative(CraftId craft_id) const noexcept {
  const auto *local = find(craft_id);
  return local && local->members.at(craft_id).authoritative;
}

double interaction_radius_meters(
    const craft::Craft &craft, std::span<const physics::PartColliders> colliders
) {
  const auto parts = craft.parts();
  if (parts.empty() || parts.size() != colliders.size()) {
    throw std::invalid_argument("Interaction bounds require colliders for each installed part");
  }
  const auto center = craft.mass_properties().center_of_mass_meters;
  double radius = 0;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const auto &part = parts[i];
    const auto offset = part.position_meters - center;
    if (colliders[i].polygons.empty()) throw std::invalid_argument("Missing part colliders");
    for (const auto &polygon : colliders[i].polygons) {
      if (polygon.size() < 3) throw std::invalid_argument("Invalid collider polygon");
      for (const auto vertex : polygon) {
        const double distance = (offset + vertex.rotate(part.angle_rad)).length();
        if (!std::isfinite(distance)) throw std::invalid_argument("Invalid collider vertex");
        radius = std::max(radius, distance);
      }
    }
  }
  return radius;
}

PhysicsManager::PhysicsManager(PhysicsSettings settings) : settings_(settings) {
  const auto &weld = settings.weld;
  for (const double value : std::array<double, 6>{
           weld.linear_frequency_hz,
           weld.angular_frequency_hz,
           weld.linear_damping_ratio,
           weld.angular_damping_ratio,
           settings.recenter.position_meters,
           settings.recenter.velocity_m_per_s
       }) {
    if (!(value > 0) || !std::isfinite(value))
      throw std::invalid_argument("Physics settings require positive finite values");
  }
  if (settings.substeps <= 0 || settings.step_cap <= 0)
    throw std::invalid_argument("Physics step and substep counts must be positive");
}

bool PhysicsManager::has_geometry(const craft::Craft &craft) {
  return !craft.parts().empty() && std::ranges::all_of(craft.parts(), [](const auto &part) {
    return !part.colliders.polygons.empty();
  });
}

std::optional<double> PhysicsManager::interaction_radius(
    const Universe &universe, CraftId id
) const {
  const auto &entry = universe.craft_.at(id);
  const auto &craft = *entry.craft;
  if (entry.colliders.empty() && (!settings_.enabled || !has_geometry(craft))) return {};
  const auto center = craft.mass_properties().center_of_mass_meters;
  const auto found = radius_cache_.find(id);
  if (found != radius_cache_.end() && found->second.first == center) return found->second.second;
  const auto radius = entry.colliders.empty()
                          ? interaction_radius_meters(craft, craft.part_colliders())
                          : interaction_radius_meters(craft, entry.colliders);
  radius_cache_.insert_or_assign(id, std::pair{center, radius});
  return radius;
}

std::optional<BlockedTick> PhysicsManager::prepare(
    Universe &universe,
    Step &step,
    double next_ut_sec,
    bool retry,
    std::span<const CraftId> excluded,
    const std::map<CraftId, orbit::OrbitState> &waking
) {
  const auto original_size = active_.size();
  std::vector<CraftId> releasing;
  std::vector<Transfer> transfers;
  CraftId current = CraftId::invalid;
  const auto rollback = [&] {
    for (const auto &[id, source, destination] : transfers)
      if (destination && destination->world.contains(id)) destination->world.remove_craft(id);
    for (auto &[local, prepared] : step.neighborhoods)
      local->rollback_preparation(prepared);
    active_.resize(original_size);
  };
  try {
    ensure_members(universe, current, excluded, waking);
    step.neighborhoods.reserve(active_.size());
    for (const auto &local : active_) {
      current = local->anchor_id;
      if (!excluded.empty() && std::ranges::all_of(local->members, [&](const auto &item) {
            return std::ranges::find(excluded, item.first) != excluded.end();
          }))
        continue;
      const auto anchor = local->members.find(current);
      if (local->members.size() == 1 && anchor != local->members.end() && anchor->second.managed &&
          !controlled(universe, current) && !requires_physics(universe, current, true)) {
        const auto radius = interaction_radius(universe, current).value();
        const auto ids = universe.craft_ids();
        if (std::ranges::none_of(ids, [&](CraftId other) {
              return other != current && std::ranges::find(excluded, other) == excluded.end() &&
                     !universe.craft_is_frozen(other) && interaction_radius(universe, other) &&
                     needs_assembly(
                         universe,
                         current,
                         radius,
                         other,
                         false,
                         universe.ut_sec() + ADMISSION_LEAD_SEC
                     );
            })) {
          releasing.push_back(current);
          continue;
        }
      }
      auto &entry = step.neighborhoods.emplace_back(local.get(), NeighborhoodStep{});
      if (auto blocked = local->prepare(universe, entry.second, next_ut_sec, retry, excluded)) {
        rollback();
        return blocked;
      }
    }
    if (settings_.enabled && !rails_only_) {
      if (auto blocked = stage_regrouping(universe, step, next_ut_sec, transfers, current, retry)) {
        rollback();
        return blocked;
      }
    }
  } catch (const std::domain_error &error) {
    rollback();
    return BlockedTick{
        current, next_ut_sec, std::nullopt, TickBlockReason::invalid_trajectory, error.what()
    };
  } catch (...) {
    rollback();
    throw;
  }
  for (const auto &[local, prepared] : step.neighborhoods)
    local->apply_membership(universe, prepared);
  commit_transfers(universe, step, transfers);
  for (const auto id : excluded) {
    auto *local = find(id);
    if (!local) continue;
    // The frozen checkpoint was staged before preflight. Removing a solver body
    // must not publish a different orbit or consume pending craft inputs.
    local->world.remove_craft(id);
    local->members.erase(id);
    if (!local->members.empty() && local->anchor_id == id) choose_anchor(universe, *local);
  }
  if (!excluded.empty())
    std::erase_if(active_, [](const auto &local) { return local->members.empty(); });
  for (const auto id : releasing)
    release_craft(universe, id);
  for (const auto &local : active_) {
    for (auto &[id, member] : local->members)
      member.managed |= settings_.enabled && member.policy == LocalPhysicsPolicy::event_driven &&
                        controlled(universe, id);
    std::erase_if(local->waiting, [&](const auto &item) { return find(item.first) != nullptr; });
  }
  return std::nullopt;
}

std::optional<BlockedTick> PhysicsManager::stage_regrouping(
    Universe &universe,
    Step &step,
    double next_ut_sec,
    std::vector<Transfer> &transfers,
    CraftId &current,
    bool retry
) {
  const auto link = [&](CraftId a, CraftId b, bool releasing) {
    current = a;
    return needs_assembly(
        universe,
        a,
        interaction_radius(universe, a).value(),
        b,
        releasing,
        releasing ? universe.ut_sec() + ADMISSION_LEAD_SEC
                  : std::max(next_ut_sec, universe.ut_sec() + ADMISSION_LEAD_SEC)
    );
  };
  const auto used = [&](const Active *local) {
    return std::ranges::any_of(transfers, [&](const Transfer &move) {
      return move.source == local || move.destination == local;
    });
  };
  const auto unsettled_membership = [](const NeighborhoodStep &prepared) {
    return prepared.excludes_member || !prepared.entering.empty() || !prepared.leaving.empty();
  };
  // Reuse an existing solver on approach. Consider each world at most once per interval.
  const auto count = step.neighborhoods.size();
  for (std::size_t a = 0; a < count; ++a) {
    auto &[first, first_step] = step.neighborhoods[a];
    if (used(first) || unsettled_membership(first_step)) continue;
    for (std::size_t b = a + 1; b < count; ++b) {
      auto &[second, second_step] = step.neighborhoods[b];
      if (used(second) || unsettled_membership(second_step)) continue;
      const bool linked = std::ranges::any_of(first->members, [&](const auto &left) {
        return std::ranges::any_of(second->members, [&](const auto &right) {
          return (controlled(universe, left.first) || controlled(universe, right.first)) &&
                 link(left.first, right.first, false);
        });
      });
      if (!linked) continue;
      const auto bodies = [&](const Active &local) {
        std::size_t count = 0;
        for (const auto &[id, member] : local.members)
          count += universe.craft(id).parts().size();
        return count;
      };
      auto *source = second;
      auto *destination = first;
      if (bodies(*source) > bodies(*destination)) std::swap(source, destination);
      for (const auto &[id, member] : source->members)
        transfers.push_back({id, source, destination});
      break;
    }
  }

  // Keep the current anchor's world for a separated pair when that member still needs it.
  for (std::size_t index = 0; index < count; ++index) {
    auto *source = step.neighborhoods[index].first;
    if (used(source) || unsettled_membership(step.neighborhoods[index].second) ||
        source->members.size() != 2 || !source->members.contains(source->anchor_id))
      continue;
    const auto anchor = source->anchor_id;
    const auto first = source->members.begin()->first;
    const auto other = first == anchor ? source->members.rbegin()->first : first;
    if ((!source->members.at(anchor).managed && !source->members.at(other).managed) ||
        link(anchor, other, true))
      continue;

    const bool keep_anchor =
        controlled(universe, anchor) || requires_physics(universe, anchor, true);
    const bool other_busy = requires_physics(universe, other, true);
    if (!keep_anchor) transfers.push_back({anchor, source, nullptr});
    if (!other_busy && !controlled(universe, other)) {
      transfers.push_back({other, source, nullptr});
    } else if (keep_anchor && !other_busy) {
      current = other;
      const auto sample = universe.sample_live_craft(other);
      if (!sample) throw std::domain_error("Departing craft has no committed orbital state");
      auto split = std::make_unique<Active>(
          other,
          source->substeps,
          universe.origins_,
          orbit::OrbitState{sample->ut_sec, sample->state, sample->output_origin_id},
          source->recenter
      );
      auto *destination = split.get();
      active_.push_back(std::move(split));
      auto &prepared = step.neighborhoods.emplace_back(destination, NeighborhoodStep{}).second;
      if (auto blocked = destination->prepare(universe, prepared, next_ut_sec, retry, {}))
        return blocked;
      transfers.push_back({other, source, destination});
    }
  }

  // The original bodies stay in their solvers until every destination clears preflight.
  const auto prepared = [&](const Active *local) -> NeighborhoodStep & {
    return std::ranges::find(
               step.neighborhoods, local, &std::pair<Active *, NeighborhoodStep>::first
    )
        ->second;
  };
  for (const auto &[id, source, destination] : transfers) {
    current = id;
    if (destination) {
      copy_assembly(universe, id, source->world, destination->world);
      auto &target = prepared(destination);
      target.inputs[id].accelerations_m_per_s2 =
          destination->world.effective_accelerations(id, target.frame_step->motion(), universe);
    }
    prepared(source).inputs.erase(id);
  }
  return {};
}

void PhysicsManager::commit_transfers(
    Universe &universe, Step &step, std::span<const Transfer> transfers
) {
  if (transfers.empty()) return;
  for (const auto &[id, source, destination] : transfers) {
    if (!destination) publish_rails_motion(universe, id);
    source->world.remove_craft(id);
    auto member = source->members.extract(id);
    if (destination) {
      member.mapped().managed = true;
      member.mapped().automatic = false;
      destination->members.insert(std::move(member));
    }
  }
  for (const auto &local : active_) {
    if (local->members.empty()) continue;
    if (std::ranges::any_of(transfers, [&](const Transfer &move) {
          return move.destination == local.get() ||
                 (move.source == local.get() && move.id == local->anchor_id);
        }))
      choose_anchor(universe, *local);
  }
  std::erase_if(step.neighborhoods, [](const auto &item) { return item.second.inputs.empty(); });
  std::erase_if(active_, [](const auto &local) { return local->members.empty(); });
}

void PhysicsManager::collect_inputs(
    Universe &universe, Step &step, double dt_sec, bool pilot_locked
) {
  for (auto &[local, prepared] : step.neighborhoods)
    local->collect_inputs(universe, prepared, dt_sec, pilot_locked);
}

void PhysicsManager::solve(Universe &universe, Step &step) {
  for (auto &[local, prepared] : step.neighborhoods)
    local->solve(universe, prepared);
}

void PhysicsManager::finish(
    Universe &universe, Step &step, double next_ut_sec, std::vector<TickFact> &facts
) {
  for (auto &[local, prepared] : step.neighborhoods) {
    if (prepared.frame_step->used_numerical_fallback())
      facts.emplace_back(NumericalFallback{local->anchor_id, next_ut_sec, true});
    local->finish(universe, prepared, next_ut_sec);
  }
}

PhysicsManager::Subdivision PhysicsManager::subdivision(const WarpStatus &warp) const {
  const int intervals =
      warp.rails_only ? 1 : std::min(static_cast<int>(warp.warp), settings_.step_cap);
  return {intervals, warp.warp * NOMINAL_STEP_SEC / intervals};
}

bool PhysicsManager::requires_controllable_warp(Universe &universe, bool preview_held) {
  if (std::ranges::any_of(universe.craft_ids(), [&](CraftId id) {
        return requires_physics(universe, id, preview_held);
      }))
    return true;
  return std::ranges::any_of(
      boundaries(universe, universe.ut_sec()), [&](const Boundary &boundary) {
        return boundary.kind != BoundaryKind::warning &&
               can_admit(universe, boundary.pair, boundary.ut_sec);
      }
  );
}

bool PhysicsManager::controlled(const Universe &universe, CraftId id) const noexcept {
  return universe.session_for_craft(id) != ControlSessionId::invalid;
}

void PhysicsManager::ensure_members(
    Universe &universe,
    CraftId &current,
    std::span<const CraftId> excluded,
    const std::map<CraftId, orbit::OrbitState> &waking
) {
  if (!settings_.enabled || rails_only_) return;
  for (const auto id : universe.craft_ids()) {
    auto &entry = universe.craft_.at(id);
    if (find(id) || std::ranges::find(excluded, id) != excluded.end()) continue;
    const bool has_session = controlled(universe, id);
    if (!has_session && !requires_physics(universe, id, true)) continue;
    current = id;
    if (entry.colliders.empty() && !has_geometry(*entry.craft)) {
      if (has_session) throw std::domain_error("Controlled craft has no physics colliders");
      continue;
    }
    const auto colliders =
        entry.colliders.empty() ? entry.craft->part_colliders() : entry.colliders;
    if (const auto resume = waking.find(id); resume != waking.end()) {
      auto local = std::make_unique<Active>(
          id, settings_.substeps, universe.origins_, resume->second, settings_.recenter
      );
      local->add(
          entry, resume->second, colliders, settings_.weld, LocalPhysicsPolicy::event_driven
      );
      active_.push_back(std::move(local));
    } else {
      start(
          universe,
          id,
          id,
          colliders,
          settings_.weld,
          settings_.recenter,
          settings_.substeps,
          LocalPhysicsPolicy::event_driven
      );
    }
    active_.back()->members.at(id).managed = true;
  }
}

bool PhysicsManager::requires_physics(Universe &universe, CraftId id, bool preview_held) const {
  if (universe.craft_is_frozen(id)) return false;
  const auto &craft = universe.craft(id);
  auto control = craft.control();
  control.reset_steering();
  if (preview_held) {
    const auto *session = universe.control(universe.session_for_craft(id));
    if (session && session->attached()) {
      const auto &input = session->held();
      if (std::isfinite(input.throttle_delta) && std::isfinite(input.steering) &&
          (!input.throttle_set || std::isfinite(*input.throttle_set))) {
        if (input.throttle_set) control.set_throttle(*input.throttle_set);
        else control.integrate_throttle(input.throttle_delta);
        control.set_steering(input.steering);
      }
    }
  }

  for (const auto &part : craft.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      const auto *pod = dynamic_cast<const craft::plugin::CommandPlugin *>(plugin.get());
      if (!pod || !pod->enabled() || !pod->auto_steer_enabled()) continue;
      // Invalid live trajectories are handled by preflight, before the pilot can actuate.
      std::optional<LiveOrbitSample> sample;
      try {
        sample = universe.sample_live_craft(id);
      } catch (const std::domain_error &) {
        continue;
      } catch (const std::runtime_error &) {
        continue;
      } catch (const std::invalid_argument &) {
        continue;
      }
      if (sample) {
        pod->preview_steering(
            craft,
            control,
            {sample->ut_sec,
             NOMINAL_STEP_SEC,
             sample->output_origin_id,
             sample->state,
             false,
             orbit::orbital_orientation(sample->state)}
        );
      }
    }
  }
  // Actuator eligibility reads manual steering. Supply the realized control response.
  control.set_steering(control.steering());
  if (craft.requires_controllable_warp(control) || !craft.newtonian().pending_part_loads().empty())
    return true;

  const auto *local = find(id);
  if (!local) return false;
  const auto &member = local->members.at(id);
  return local->world.has_touching_contacts(id) || local->world.had_contact_impulse(id) ||
         (member.authoritative &&
          (!member.quiet_since_ut || universe.ut_sec() - *member.quiet_since_ut < RAILS_QUIET_SEC));
}


void PhysicsManager::select_regime(Universe &universe, bool rails_only) {
  if (rails_only && !rails_only_ && !active_.empty()) {
    for (const auto &local : active_) {
      if (std::ranges::any_of(local->members, [](const auto &item) { return item.second.managed; }))
        continue;
      suspended_.push_back(
          {local->anchor_id, local->substeps, local->recenter, local->members, local->waiting}
      );
    }
    if (!return_to_rails_for_warp(universe)) {
      throw std::logic_error("Local physics is not at committed UT");
    }
  } else if (!rails_only && rails_only_) {
    for (const auto &setup : suspended_) {
      const auto anchor = universe.sample_live_craft(setup.anchor).value();
      auto local = std::make_unique<Active>(
          setup.anchor,
          setup.substeps,
          universe.origins_,
          orbit::OrbitState{anchor.ut_sec, anchor.state, anchor.output_origin_id},
          setup.recenter
      );
      local->waiting = setup.waiting;
      for (const auto &[id, member] : setup.members) {
        if (member.automatic) {
          local->waiting.emplace(id, Member{member.weld, member.policy, false, {}, true});
        } else {
          auto &entry = universe.craft_.at(id);
          const auto sample = universe.sample_live_craft(id).value();
          local->add(
              entry,
              {sample.ut_sec, sample.state, sample.output_origin_id},
              entry.colliders,
              member.weld,
              member.policy
          );
        }
      }
      active_.push_back(std::move(local));
    }
    suspended_.clear();
  }
  rails_only_ = rails_only;
}

} // namespace flop::world
