#include "flop/world/local_physics.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/world/warp_manager.hpp"

namespace flop::world {
namespace {

constexpr double RELEASE_MARGIN_METERS = 1.0;
constexpr double RAILS_POSITION_ERROR_METERS = 0.001;
constexpr double RAILS_ANGLE_ERROR_RAD = 0.001;
constexpr double RAILS_VELOCITY_ERROR_M_PER_S = 0.01;
constexpr double RAILS_SPIN_ERROR_RAD_PER_S = 0.01;

// Use the same entry lead and release hysteresis for ordinary ticks and anchor changes.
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
    const physics::LocalPhysicsWorld &world,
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

Universe::LocalPhysics::LocalPhysics(
    CraftId anchor,
    int count,
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &state,
    const RecenterThresholds &thresholds
) :
    anchor_id(anchor), substeps(count), recenter(thresholds), frame(state, thresholds),
    world(origins, frame.snapshot()) {}

void Universe::LocalPhysics::add(
    CraftEntry &entry,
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
    const auto inertia = world.part_inertia_per_mass_m2(id);
    craft.part_inertia_per_mass_m2_.assign(inertia.begin(), inertia.end());
    if (!it->second.authoritative) {
      craft.newtonian().coast(craft.mass_properties().moment_of_inertia_kg_m2, 0);
    }
    entry.colliders = std::move(geometry);
  } catch (...) {
    if (world.contains(id)) world.remove_craft(id);
    members.erase(it);
    throw;
  }
}

const Universe::LocalPhysics::Outcome *Universe::LocalPhysics::Step::outcome(CraftId id) const {
  const auto it = outcomes.find(id);
  return it == outcomes.end() ? nullptr : &it->second;
}

void Universe::LocalPhysics::Outcome::coast_if_needed(craft::Craft &craft, double dt_sec) const {
  if (motion) return;
  // plugins already ran during the solve, so only the analytical coast remains
  craft.newtonian().coast(rails_start_inertia, dt_sec);
  craft.newtonian().coast(craft.mass_properties().moment_of_inertia_kg_m2, 0);
}

std::optional<BlockedTick> Universe::LocalPhysics::prepare(
    Universe &universe, Step &step, double next_ut_sec
) {
  step.frame_step = frame.prepare_step(universe.origins_, next_ut_sec);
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
  std::optional<double> anchor_radius;
  const auto needed = [&](CraftId id) {
    if (!anchor_radius) anchor_radius = universe.craft_interaction_radius_meters(anchor_id).value();
    const bool resident = world.contains(id);
    if (needs_assembly(universe, anchor_id, *anchor_radius, id, resident, horizon)) return true;
    // keep a boundary admission while its existing neighbor still needs the same solver
    return resident && std::ranges::any_of(members, [&](const auto &item) {
             const auto &[other_id, member] = item;
             if (other_id == id) return false;
             if (member.admission_neighbor != id && members.at(id).admission_neighbor != other_id)
               return false;
             const double radius = universe.craft_interaction_radius_meters(other_id).value();
             return needs_assembly(universe, other_id, radius, id, true, horizon);
           });
  };

  std::vector<CraftId> entering;
  std::vector<CraftId> leaving;
  CraftId current = anchor_id;
  const auto prepare_input = [&](CraftId id) {
    step.inputs[id].accelerations_m_per_s2 =
        world.effective_accelerations(id, step.frame_step->motion(), universe);
  };
  // keep the previous membership intact until all new assemblies pass preflight
  const auto rollback = [&] {
    for (const auto id : entering)
      if (world.contains(id)) world.remove_craft(id);
  };
  try {
    for (const auto &[id, member] : members) {
      current = id;
      if (member.automatic && !member.authoritative && universe.can_return_to_rails(id) &&
          !needed(id)) {
        leaving.push_back(id);
      } else {
        prepare_input(id);
      }
    }
    for (const auto &[id, member] : waiting) {
      current = id;
      if (!needed(id)) continue;
      const auto center = universe.sample_live_craft(id).value();
      entering.push_back(id);
      world.add_craft(
          universe.craft(id),
          {center.ut_sec, center.state, center.output_origin_id},
          universe.craft_.at(id).colliders,
          member.weld
      );
      prepare_input(id);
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
  for (const auto id : leaving) {
    world.remove_craft(id);
    waiting.insert(members.extract(id));
  }
  for (const auto id : entering)
    members.insert(waiting.extract(id));
  return std::nullopt;
}

// all craft actuate from the same committed time before the shared solve
void Universe::LocalPhysics::solve(
    Universe &universe, Step &step, double dt_sec, bool pilot_locked
) {
  const auto &candidate = step.frame_step->motion().end();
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

void Universe::LocalPhysics::finish(Universe &universe, Step &step, double next_ut_sec) {
  const auto &anchor = universe.craft(anchor_id);
  const auto *anchor_result = step.outcome(anchor_id);
  const auto anchor_endpoint =
      anchor_result && anchor_result->motion
          ? anchor_result->motion->center_of_mass
          : orbit::OrbitState{next_ut_sec, anchor.state_at(next_ut_sec), anchor.origin_id()};
  const auto committed_frame = frame.finish_step(std::move(*step.frame_step), anchor_endpoint);
  world.finish_frame_step(*committed_frame);

  for (const auto &[id, outcome] : step.outcomes) {
    commit(id, universe.craft_.at(id), outcome, next_ut_sec);
  }
}

void Universe::LocalPhysics::commit(
    CraftId id, CraftEntry &entry, const Outcome &outcome, double next_ut_sec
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
  if (local_physics_authoritative(id)) {
    const auto &world = local_physics_->world;
    const auto transform = CoordTransform::between(origins_, world.snapshot(), frame);
    auto states = world.part_states(id);
    for (auto &state : states)
      state = transform.transform_state(state);
    return states;
  }

  const auto sample = sample_live_craft(id).value();
  return registered.sample_parts({sample.ut_sec, sample.state, sample.output_origin_id}, frame);
}

void Universe::enable_local_physics(
    CraftId craft_id,
    CraftId anchor_id,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    const RecenterThresholds &thresholds,
    int substeps,
    LocalPhysicsPolicy policy
) {
  if (local_physics_) throw std::logic_error("Universe already has a local physics world");
  if (substeps <= 0) throw std::invalid_argument("Local physics requires a positive substep count");

  auto &entry = craft_.at(craft_id);
  const auto anchor = sample_live_craft(anchor_id);
  if (!anchor) throw std::out_of_range("Unknown local physics anchor");
  const auto center = sample_live_craft(craft_id).value();
  const orbit::OrbitState anchor_state{ut_sec_, anchor->state, anchor->output_origin_id};
  const orbit::OrbitState center_state{ut_sec_, center.state, center.output_origin_id};
  auto local =
      std::make_unique<LocalPhysics>(anchor_id, substeps, origins_, anchor_state, thresholds);
  local->add(entry, center_state, colliders, weld, policy);
  local_physics_ = std::move(local);
}

void Universe::add_local_physics_craft(
    CraftId craft_id,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    LocalPhysicsPolicy policy
) {
  if (!local_physics_) throw std::logic_error("Start a local physics world before adding craft");
  auto &entry = craft_.at(craft_id);
  const auto center = sample_live_craft(craft_id).value();
  local_physics_->add(
      entry, {ut_sec_, center.state, center.output_origin_id}, colliders, weld, policy
  );
}

void Universe::track_local_physics_craft(
    CraftId craft_id,
    std::vector<physics::PartColliders> colliders,
    const physics::WeldSettings &weld
) {
  if (!local_physics_ || !local_physics_->members.contains(local_physics_->anchor_id))
    throw std::logic_error("Tracking requires a local physics anchor with colliders");
  auto &local = *local_physics_;
  auto &entry = craft_.at(craft_id);
  auto &registered = *entry.craft;
  if (local.members.contains(craft_id) || local.waiting.contains(craft_id))
    throw std::invalid_argument("Craft is already tracked or in local physics");

  // give a coasting craft the same rigid inertia before, during and after admission
  auto inertias = physics::collider_inertias_per_mass_m2(registered, colliders, weld);
  local.waiting.emplace(
      craft_id, LocalPhysics::Member{weld, LocalPhysicsPolicy::event_driven, false, {}, true}
  );
  entry.colliders = std::move(colliders);
  registered.part_inertia_per_mass_m2_ = std::move(inertias);
  registered.newtonian().coast(registered.mass_properties().moment_of_inertia_kg_m2, 0);
}

std::optional<CraftId> Universe::local_physics_anchor() const noexcept {
  if (!local_physics_) return {};
  return local_physics_->anchor_id;
}

std::optional<CraftId> Universe::switch_local_physics_anchor(CraftId destination) {
  if (warp().rails_only) {
    warp_manager_->switch_rails_anchor(destination);
    return {};
  }
  if (!local_physics_ || !local_physics_->members.contains(local_physics_->anchor_id))
    throw std::logic_error("Switching requires a self-anchored physics world");
  auto &local = *local_physics_;
  if (local.anchor_id == destination) return {};
  if (!local.members.contains(destination) && !local.waiting.contains(destination))
    throw std::invalid_argument("Destination is not tracked by local physics");

  const double radius = craft_interaction_radius_meters(destination).value();
  const auto needed = [&](CraftId id, bool resident) {
    return id == destination ||
           needs_assembly(*this, destination, radius, id, resident, ut_sec_ + ADMISSION_LEAD_SEC);
  };
  std::vector<CraftId> leaving;
  for (const auto &[id, member] : local.members) {
    if (needed(id, true)) continue;
    if (!can_return_to_rails(id)) return id;
    leaving.push_back(id);
  }

  // Keep solved poses, joints and contacts in place whenever the neighborhoods overlap.
  // A disjoint destination needs its own origin before any positions narrow to float.
  std::unique_ptr<LocalPhysics> replacement;
  if (leaving.size() == local.members.size()) {
    const auto center = sample_live_craft(destination).value();
    replacement = std::make_unique<LocalPhysics>(
        destination,
        local.substeps,
        origins_,
        orbit::OrbitState{ut_sec_, center.state, center.output_origin_id},
        local.recenter
    );
  }
  auto &world = replacement ? replacement->world : local.world;
  std::vector<CraftId> entering;
  try {
    for (const auto &[id, member] : local.waiting) {
      if (!needed(id, false)) continue;
      const auto center = sample_live_craft(id).value();
      entering.push_back(id);
      world.add_craft(
          craft(id),
          {ut_sec_, center.state, center.output_origin_id},
          craft_.at(id).colliders,
          member.weld
      );
    }
  } catch (...) {
    for (const auto id : entering)
      if (world.contains(id)) world.remove_craft(id);
    throw;
  }

  for (const auto id : leaving) {
    publish_rails_motion(id);
    local.world.remove_craft(id);
    auto node = local.members.extract(id);
    node.mapped() =
        LocalPhysics::Member{node.mapped().weld, LocalPhysicsPolicy::event_driven, false, {}, true};
    local.waiting.insert(std::move(node));
  }
  for (const auto id : entering)
    local.members.insert(local.waiting.extract(id));
  for (auto &[id, member] : local.members) {
    member.automatic = id != destination;
    if (member.automatic) member.policy = LocalPhysicsPolicy::event_driven;
  }
  local.anchor_id = destination;
  if (replacement) {
    replacement->members.swap(local.members);
    replacement->waiting.swap(local.waiting);
    local_physics_ = std::move(replacement);
  }
  return {};
}

bool Universe::can_return_to_rails(CraftId craft_id) const {
  if (!local_physics_ || local_physics_->world.snapshot().origin.epoch != ut_sec_) return false;
  const auto found = local_physics_->members.find(craft_id);
  if (found == local_physics_->members.end()) return false;
  const auto &member = found->second;
  if (member.authoritative &&
      (!member.quiet_since_ut || ut_sec_ - *member.quiet_since_ut < RAILS_QUIET_SEC)) {
    return false;
  }
  const auto &registered = craft(craft_id);
  return !local_physics_->world.has_touching_contacts(craft_id) &&
         registered.control().throttle() == 0 && registered.control().manual_steering() == 0 &&
         registered.newtonian().pending_part_loads().empty();
}

bool Universe::return_to_rails(CraftId craft_id) {
  if (!can_return_to_rails(craft_id)) return false;
  release_local_craft(craft_id);
  return true;
}

bool Universe::return_to_rails_for_warp() {
  if (!local_physics_ || local_physics_->world.snapshot().origin.epoch != ut_sec_) return false;
  while (local_physics_)
    release_local_craft(local_physics_->members.begin()->first);
  return true;
}

void Universe::publish_rails_motion(CraftId craft_id) {
  if (local_physics_authoritative(craft_id)) {
    auto &entry = craft_.at(craft_id);
    auto &craft = *entry.craft;
    auto &newtonian = craft.newtonian();

    // The tick publishes the solved COM before narrowing the rebased part states.
    const auto sample = sample_craft_orbit(entry, entry.published_seed.origin_id);
    const orbit::OrbitState seed{ut_sec_, sample.state, sample.output_origin_id};
    const auto mu = origins_.origin(seed.origin_id).gravitational_parameter;
    (void)orbit::UniversalPropagator(mu, seed);

    const double inertia = craft.mass_properties().moment_of_inertia_kg_m2;
    craft.install_orbit_seed(seed);
    // Keep the published command heading and assembly momentum. Rails uses rigid inertia.
    newtonian.coast(inertia, 0);
    entry.published_seed = craft.orbit_state();
    entry.published_seed_revision = craft.seed_revision();
  }
}

void Universe::release_local_craft(CraftId craft_id) {
  publish_rails_motion(craft_id);
  local_physics_->world.remove_craft(craft_id);
  local_physics_->members.erase(craft_id);
  if (craft_id == local_physics_->anchor_id) {
    local_physics_->waiting.clear();
    for (auto &[id, member] : local_physics_->members)
      member.automatic = false;
  }
  if (local_physics_->members.empty()) local_physics_.reset();
}

const physics::LocalPhysicsWorld *Universe::local_physics_world() const noexcept {
  return local_physics_ ? &local_physics_->world : nullptr;
}

bool Universe::local_physics_authoritative(CraftId craft_id) const noexcept {
  if (!local_physics_) return false;
  const auto found = local_physics_->members.find(craft_id);
  return found != local_physics_->members.end() && found->second.authoritative;
}

} // namespace flop::world
