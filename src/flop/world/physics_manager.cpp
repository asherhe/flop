#include "flop/world/physics_manager.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <memory>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "flop/craft/aerodynamics.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/contact_settings.hpp"
#include "flop/world/atmospheric_motion.hpp"
#include "flop/world/warp_manager.hpp"

namespace flop::world {
namespace {

constexpr double RELEASE_MARGIN_METERS = 1.0;
constexpr double ENCOUNTER_COOLDOWN_SEC = 0.125;
using physics::CONTACT_EPISODE_RELEASE_SEC;
constexpr double SHADOW_RELEASE_GRACE_REAL_SEC = 3.0;
constexpr double RAILS_POSITION_ERROR_METERS = 0.001;
constexpr double RAILS_ANGLE_ERROR_RAD = 0.001;
constexpr double RAILS_VELOCITY_ERROR_M_PER_S = 0.01;
constexpr double RAILS_SPIN_ERROR_RAD_PER_S = 0.01;
// provisional until representative contact and transfer measurements are available
constexpr double SURFACE_ENTRY_CLEARANCE_METERS = 45.0;
constexpr double SURFACE_RELEASE_CLEARANCE_METERS = 90.0;
constexpr double SURFACE_ENTRY_SPEED_M_PER_S = 55.0;
constexpr double SURFACE_RELEASE_SPEED_M_PER_S = 85.0;
constexpr double SURFACE_ENTRY_PART_SPEED_M_PER_S = 75.0;
constexpr double SURFACE_RELEASE_PART_SPEED_M_PER_S = 125.0;
constexpr double SURFACE_PREPARATION_LEAD_SEC = 0.5;
constexpr double SURFACE_GROUP_EXTENT_METERS = 8000.0;
// provisional: roughly one terrain chunk for entry, with the terrain retention margin for release
constexpr double SURFACE_PROXIMITY_RADIUS_METERS = 512.0;
constexpr double SURFACE_PROXIMITY_RELEASE_MARGIN_METERS = 64.0;
constexpr int SURFACE_ADMISSION_SAMPLES = 16;
constexpr int SURFACE_ADMISSION_REFINEMENTS = 12;
constexpr double SURFACE_ADMISSION_SPEED_MARGIN_M_PER_S = 0.25;
constexpr double SURFACE_APPROACH_SPEED_ALLOWANCE_M_PER_S = 1000.0;
constexpr double TERRAIN_COVERAGE_DURATION_SEC = 0.5;
constexpr double TERRAIN_INSTALL_MARGIN_METERS = 8.0;
constexpr double TERRAIN_RETENTION_MARGIN_METERS = 64.0;


void combine_hash(std::size_t &digest, auto value) {
  digest ^= std::hash<decltype(value)>{}(value) + 0x9e3779b9 + (digest << 6) + (digest >> 2);
}

std::size_t geometry_hash(
    const craft::Craft &craft, std::span<const physics::PartColliders> override_colliders
) {
  std::size_t digest = 0;
  const auto parts = craft.parts();
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const auto &part = parts[i];
    combine_hash(digest, part.part_id());
    combine_hash(digest, part.position_meters.x);
    combine_hash(digest, part.position_meters.y);
    combine_hash(digest, part.angle_rad);
    const auto &colliders = override_colliders.empty() ? part.colliders : override_colliders[i];
    combine_hash(digest, colliders.polygons.size());
    for (const auto &polygon : colliders.polygons) {
      combine_hash(digest, polygon.size());
      for (const auto &vertex : polygon) {
        combine_hash(digest, vertex.x);
        combine_hash(digest, vertex.y);
      }
    }
  }
  return digest;
}

bool has_actuation(std::span<const craft::PartLoad> loads) {
  return std::ranges::any_of(loads, [](const craft::PartLoad &load) {
    return load.force_in_part_newtons != Vec2d{} || load.torque_newton_meters != 0;
  });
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
    const RecenterThresholds &thresholds,
    CollisionRepresentation representation,
    std::optional<Frame> requested_frame
) :
    anchor_id(anchor), substeps(count), recenter(thresholds),
    frame(requested_frame ? std::move(*requested_frame) : Frame{ComovingFrame(state, thresholds)}),
    world(
        origins,
        std::visit([](const auto &value) { return value.snapshot(); }, frame),
        representation,
        std::holds_alternative<SurfaceFrame>(frame)
    ) {}

PhysicsManager::Active::Active(
    const Active &source,
    const orbit::OriginHierarchy &origins,
    CollisionRepresentation representation,
    std::optional<Frame> replacement
) :
    anchor_id(source.anchor_id), substeps(source.substeps), recenter(source.recenter),
    frame(replacement ? std::move(*replacement) : source.frame),
    world(
        origins,
        std::visit([](const auto &value) { return value.snapshot(); }, frame),
        representation,
        std::holds_alternative<SurfaceFrame>(frame)
    ),
    surface_admitted(source.surface_admitted && std::holds_alternative<SurfaceFrame>(frame)) {}

std::optional<PhysicsManager::PreparedFrameStep> PhysicsManager::Active::prepare_frame(
    const orbit::OriginHierarchy &origins, double next_ut_sec, bool retry
) const {
  if (const auto *surface = std::get_if<SurfaceFrame>(&frame))
    return PreparedFrameStep{surface->prepare_step(next_ut_sec)};
  auto prepared = std::get<ComovingFrame>(frame).prepare_step(origins, next_ut_sec, retry);
  if (!prepared) return {};
  return PreparedFrameStep{std::move(*prepared)};
}

void PhysicsManager::Active::add(
    Universe::CraftEntry &entry,
    const orbit::OrbitState &center,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    LocalPhysicsPolicy policy
) {
  auto &craft = *entry.craft;
  const auto id = static_cast<CraftId>(craft.runtime_id());
  std::vector<physics::PartColliders> geometry(colliders.begin(), colliders.end());
  const auto [it, inserted] = members.try_emplace(id, Member{weld, policy});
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
  step.frame_step = prepare_frame(universe.origins_, next_ut_sec, retry);
  if (!step.frame_step) {
    return BlockedTick{
        anchor_id,
        next_ut_sec,
        std::nullopt,
        TickBlockReason::incomplete_coverage,
        "Local physics frame did not reach the requested UT"
    };
  }
  const auto unavailable = [&](CraftId id) {
    return std::ranges::find(excluded, id) != excluded.end();
  };
  CraftId current = anchor_id;
  const auto prepare_input = [&](CraftId id) {
    step.inputs[id].accelerations_m_per_s2 =
        world.effective_accelerations(id, step.frame_step->motion(), universe);
  };
  try {
    for (const auto &[id, member] : members) {
      current = id;
      if (!unavailable(id)) prepare_input(id);
    }
  } catch (const std::domain_error &error) {
    return BlockedTick{
        current, next_ut_sec, std::nullopt, TickBlockReason::invalid_trajectory, error.what()
    };
  }
  return std::nullopt;
}

void PhysicsManager::Active::collect_inputs(Universe &universe, NeighborhoodStep &step) {
  for (const auto &member_entry : members) {
    const auto id = member_entry.first;
    auto &registered = *universe.craft_.at(id).craft;
    auto &outcome = step.outcomes[id];

    auto &input = step.inputs.at(id);
    auto &part_masses_kg = input.part_masses_kg;
    part_masses_kg.reserve(registered.parts().size());
    for (const auto &part : registered.parts()) {
      part_masses_kg.push_back(registered.resources().part_mass_kg(part));
    }

    const auto loads = registered.newtonian().pending_part_loads();
    input.loads = loads;
    if (!loads.empty()) {
      auto &prepared = universe.prepared_plugins_->neighborhoods.at(id);
      auto &angles = prepared.load_angles;
      const auto part_angle = [&](std::size_t index) {
        return world.part_state(id, index).pose.angle_rad + world.snapshot().orientation_rad;
      };
      if (angles.empty()) {
        angles.reserve(registered.parts().size());
        for (std::size_t i = 0; i < registered.parts().size(); ++i)
          angles.push_back(part_angle(i));
      } else {
        // The solve integrates the prepared force in inertial axes. Keep the
        // same force and moment when a checkpoint changes the part frame.
        auto &rotated = prepared.rotated_loads;
        rotated.assign(loads.begin(), loads.end());
        for (auto &load : rotated) {
          const auto angle = angles.at(load.part_index) - part_angle(load.part_index);
          if (angle == 0) continue;
          load.force_in_part_newtons = load.force_in_part_newtons.rotate(angle);
          load.point_in_part_meters = load.point_in_part_meters.rotate(angle);
        }
        input.loads = rotated;
      }
    }
    outcome.physics_event = has_actuation(input.loads);
  }
}

std::set<CraftId> PhysicsManager::Active::solve(
    Universe &universe, NeighborhoodStep &step, bool checkpoint
) {
  const auto requested = step.frame_step->motion().end();
  const auto begin = step.frame_step->motion().begin();
  const auto origin_id = begin.origin.origin_id;
  const auto &body = universe.body(origin_id);
  std::set<CraftId> exposed;
  if (body.atmosphere()) {
    for (const auto &[id, input] : step.inputs) {
      const auto motion = world.assembly_motion(id).center_of_mass;
      const auto state = begin.from_local(universe.origins_, motion, origin_id).state;
      const auto altitude_meters = state.position.length() - body.config().radius_meters;
      const auto travel_meters =
          state.velocity.length() * (requested.origin.epoch - begin.origin.epoch);
      if (altitude_meters <= body.atmosphere()->extent_meters + travel_meters) exposed.insert(id);
    }
  }
  physics::AerodynamicSample aerodynamics;
  if (!exposed.empty()) {
    step.certified_coast.clear();
    aerodynamics = [&](CraftId id, std::size_t index, const CoordState &part, double ut_sec) {
      craft::PartLoad result{index, {}, {}, 0};
      if (!exposed.contains(id)) return result;
      const auto frame = step.frame_step->snapshot_at(ut_sec);
      if (!frame) throw std::domain_error("Atmospheric solve exceeded frame coverage");
      const auto &aero = universe.craft(id).parts()[index].aero;
      result.point_in_part_meters = aero.application_point_meters;
      const auto offset = aero.application_point_meters.rotate(part.pose.angle_rad);
      const auto sample = frame
                              ->from_local(
                                  universe.origins_,
                                  {part.pose.position_meters + offset,
                                   part.velocity_m_per_s +
                                       part.angular_velocity_rad_per_s * offset.perpendicular()},
                                  origin_id
                              )
                              .state;
      const auto density = body.atmosphere()->density_kg_per_m3(
          sample.position.length() - body.config().radius_meters
      );
      const auto velocity = sample.velocity - body.air_velocity_m_per_s(sample.position);
      const auto spin = part.angular_velocity_rad_per_s + frame->angular_velocity_rad_per_s -
                        body.rotation().rate_rad_per_s();
      const auto load = craft::aerodynamic_load(
          aero, density, velocity.rotate(-part.pose.angle_rad - frame->orientation_rad), spin
      );
      result.force_in_part_newtons = load.force_newtons;
      result.torque_newton_meters = load.torque_newton_meters;
      return result;
    };
  }
  std::set<CraftId> changed;
  if (!compound()) {
    changed = world.step_in_frame(
        step.inputs,
        requested,
        [&](double ut) { return step.frame_step->snapshot_at(ut); },
        substeps,
        checkpoint,
        aerodynamics
    );
  } else if (step.certified_coast.empty()) {
    changed = world.step_compound(
        step.inputs,
        step.frame_step->motion(),
        universe,
        universe.origins_,
        [&](double ut) { return step.frame_step->snapshot_at(ut); },
        substeps,
        checkpoint,
        !step.ground_certified,
        aerodynamics
    );
  } else {
    std::map<CraftId, CoordState> states;
    for (const auto &[id, endpoint] : step.certified_coast) {
      const auto &craft = universe.craft(id);
      const auto motion = requested.to_local(universe.origins_, endpoint);
      const auto inertia = craft.mass_properties().moment_of_inertia_kg_m2;
      const auto spin = craft.newtonian().angular_momentum_kg_m2_per_s() / inertia;
      const auto dt = endpoint.epoch - world.snapshot().origin.epoch;
      states.emplace(
          id,
          CoordState{
              {motion.position,
               craft.newtonian().angle_rad() + dt * spin - requested.orientation_rad},
              motion.velocity,
              spin - requested.angular_velocity_rad_per_s
          }
      );
    }
    world.synchronize_compound(step.inputs, requested, states);
  }
  if (world.snapshot().origin.epoch != requested.origin.epoch)
    step.frame_step->limit_to(world.snapshot().origin.epoch);
  const auto &candidate = step.frame_step->motion().end();
  step.contacts = world.take_contact_samples();
  std::set<CraftId> ground_impacts;
  for (auto &sample : step.contacts) {
    if (sample.impulses.empty() && sample.terrain.empty()) continue;
    const auto time = sample.start_ut_sec;
    const auto snapshot = step.frame_step->snapshot_at(time);
    auto frame = snapshot.value_or(step.frame_step->motion().begin());
    if (!snapshot) {
      const double elapsed = time - frame.origin.epoch;
      frame.origin.state.position += elapsed * frame.origin.state.velocity;
      frame.origin.epoch = time;
    }
    for (auto &impulse : sample.impulses) {
      impulse.frame = frame;
      impulse.approximate_frame = !snapshot;
    }
    for (auto &contact : sample.terrain) {
      contact.frame = frame;
      contact.approximate_frame = !snapshot;
      if (contact.first_impact) ground_impacts.insert(contact.part.craft);
    }
  }
  for (auto &[id, outcome] : step.outcomes) {
    outcome.physics_event = exposed.contains(id) || outcome.physics_event ||
                            world.had_contact_impulse(id, false) || ground_impacts.contains(id);
    if (universe.craft_.at(id).solver_owns_motion() || outcome.physics_event ||
        world.had_contact_impulse(id)) {
      const auto assembly = world.assembly_motion(id);
      outcome.motion = SolvedLocalMotion{
          candidate.from_local(
              universe.origins_, assembly.center_of_mass, candidate.origin.origin_id
          ),
          assembly.angular_momentum_kg_m2_per_s,
      };
    }
  }
  return changed;
}

void PhysicsManager::Active::finish(
    Universe &universe, NeighborhoodStep &step, double next_ut_sec, const std::set<CraftId> *changed
) {
  if (auto *surface = std::get_if<SurfaceFrame>(&frame)) {
    const auto shift = world.recenter_offset(SurfaceFrame::RECENTER_METERS);
    world.finish_frame_step(*surface->finish_step(
        std::get<SurfaceFrame::PreparedStep>(std::move(step.frame_step->step)),
        universe.origins_,
        shift
    ));
  } else {
    const auto &anchor = universe.craft(anchor_id);
    const auto anchor_result = step.outcomes.find(anchor_id);
    const auto anchor_endpoint =
        anchor_result != step.outcomes.end() && anchor_result->second.motion
            ? anchor_result->second.motion->center_of_mass
            : orbit::OrbitState{next_ut_sec, anchor.state_at(next_ut_sec), anchor.origin_id()};
    world.finish_frame_step(*std::get<ComovingFrame>(frame).finish_step(
        std::get<ComovingFrame::PreparedStep>(std::move(step.frame_step->step)), anchor_endpoint
    ));
  }

  for (const auto &[id, outcome] : step.outcomes) {
    commit(id, universe.craft_.at(id), outcome, next_ut_sec, !changed || changed->contains(id));
  }
}

void PhysicsManager::Active::commit(
    CraftId id,
    Universe::CraftEntry &entry,
    const Outcome &outcome,
    double next_ut_sec,
    bool publish_motion
) {
  auto &registered = *entry.craft;
  auto &member = members.at(id);
  member.shadow_quiet_interrupted |= entry.solver_owns_motion() || outcome.physics_event ||
                                     !registered.newtonian().pending_part_loads().empty() ||
                                     world.has_touching_contacts(id) || members.size() != 1;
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
        heading.pose.angle_rad + world.snapshot().orientation_rad -
            registered.parts()[heading_index].angle_rad,
        heading.angular_velocity_rad_per_s + world.snapshot().angular_velocity_rad_per_s,
        outcome.motion->angular_momentum_kg_m2_per_s
    );
    if (publish_motion) registered.install_orbit_seed(outcome.motion->center_of_mass);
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
      member.shadow_quiet_interrupted = true;
      world.align_shadow(registered, rails_endpoint);
    }
  }

  if (stays_authoritative) assign_solver_authority(entry, *this);
  else entry.motion_authority = Universe::MotionAuthority::rails;
}

std::vector<CoordState> Universe::sample_craft_parts(
    CraftId id, const CoordFrameSnapshot &frame
) const {
  if (frame.origin.epoch != ut_sec_) {
    throw std::invalid_argument("Part sampling requires a frame at committed UT");
  }
  const auto &registered = craft(id);
  if (const auto *landed = landed_state(id); landed && !landed->part_poses.empty()) {
    const auto transform = CoordTransform::between(origins_, landed_frame(*landed, ut_sec_), frame);
    std::vector<CoordState> states;
    states.reserve(landed->part_poses.size());
    for (const auto &pose : landed->part_poses)
      states.push_back(transform.transform_state({pose, {}}));
    return states;
  }
  if (craft_.at(id).solver_owns_motion()) {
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
  if (policy == LocalPhysicsPolicy::manual) assign_solver_authority(entry, *active_.back());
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
  for (const auto &[other, member] : primary()->members)
    if (other != craft_id && !member.managed) mandatory_links_.insert(std::minmax(craft_id, other));
  if (policy == LocalPhysicsPolicy::manual) assign_solver_authority(entry, *primary());
}

void PhysicsManager::install_geometry(
    Universe &universe, CraftId id, std::vector<physics::PartColliders> colliders
) {
  auto &entry = universe.craft_.at(id);
  if (find(id) || !entry.colliders.empty())
    throw std::invalid_argument("Craft already has registered physics geometry");
  (void)interaction_radius_meters(*entry.craft, colliders);
  entry.colliders = std::move(colliders);
}

bool PhysicsManager::can_return_to_rails(const Universe &universe, CraftId craft_id) const {
  const auto *local = find(craft_id);
  if (!local || local->world.snapshot().origin.epoch != universe.ut_sec_) return false;
  const auto found = local->members.find(craft_id);
  const auto &member = found->second;
  if (universe.craft_.at(craft_id).solver_owns_motion() &&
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
  handoff_to_rails(universe, craft_id);
  release_craft(universe, craft_id);
  return true;
}

bool PhysicsManager::return_to_rails_for_warp(Universe &universe) {
  if (active_.empty() || std::ranges::any_of(active_, [&](const auto &local) {
        return local->world.snapshot().origin.epoch != universe.ut_sec_;
      }))
    return false;
  for (const auto &local : active_) {
    if (local->compound()) continue;
    for (const auto &[id, member] : local->members)
      handoff_to_rails(universe, id);
  }
  std::erase_if(active_, [](const auto &local) { return !local->compound(); });
  return true;
}

void PhysicsManager::handoff_to_rails(Universe &universe, CraftId craft_id) {
  auto &entry = universe.craft_.at(craft_id);
  if (entry.solver_owns_motion()) {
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
    entry.motion_authority = Universe::MotionAuthority::rails;
    invalidate_encounter_envelopes();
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
  destination.import_assembly(
      universe.craft(id), assembly, transform, universe.craft_.at(id).colliders
  );
}

bool PhysicsManager::transfer_frame(
    Universe &universe, CraftId member, std::optional<std::string_view> body
) {
  if (const auto *landed = universe.landed_state(member)) {
    const auto current_body =
        universe.bodies_.at(static_cast<std::uint32_t>(landed->body) - 1).name();
    if (!wake_landed(universe, member, LandedWakeReason::authority_change)) return false;
    if (body && *body == current_body) return true;
  }
  auto *source = find(member);
  if (physics::PhysicsNeighborhood::at_world_capacity()) return false;
  if (!source) {
    if (!settings_.enabled || !universe.find_craft(member) || universe.craft_is_frozen(member) ||
        (rails_only_ && (!body || controlled(universe, member))))
      return false;
    const auto &entry = universe.craft_.at(member);
    if (entry.colliders.empty() && !has_geometry(*entry.craft)) return false;
    const auto sample = universe.sample_live_craft(member);
    if (!sample) return false;
    const auto surface = body ? std::optional{universe.origin_id(*body)} : std::nullopt;
    auto awake = make_managed_shadow(
        universe,
        member,
        {sample->ut_sec, sample->state, sample->output_origin_id},
        surface,
        rails_only_ ? CollisionRepresentation::compound : CollisionRepresentation::detailed
    );
    if (!awake->world.rigid_increment_within_cap(member, {}, 0)) return false;
    active_.push_back(std::move(awake));
    released_shadows_.erase(member);
    return true;
  }
  if (source->world.snapshot().origin.epoch != universe.ut_sec_) return false;

  const auto &current_frame = source->world.snapshot();
  const auto origin =
      body ? universe.origin_id(*body) : universe.craft(source->anchor_id).origin_id();
  const auto center = current_frame.from_local(
      universe.origins_, source->world.assembly_motion(source->anchor_id).center_of_mass, origin
  );
  Active::Frame frame = body ? Active::Frame{SurfaceFrame(universe.body(*body).rotation(), center)}
                             : Active::Frame{ComovingFrame(center, source->recenter)};
  auto destination = std::make_unique<Active>(
      *source, universe.origins_, source->world.representation(), std::move(frame)
  );
  // Stage the entire group before replacing the resident solver. A frame
  // with unrepresentable local motion leaves ownership and state untouched.
  for (const auto &[id, state] : source->members) {
    copy_assembly(universe, id, source->world, destination->world);
    if (!destination->world.rigid_increment_within_cap(id, {}, 0)) return false;
  }
  auto timing = source->world.contact_timing();
  if (!std::holds_alternative<SurfaceFrame>(source->frame) ||
      !std::holds_alternative<SurfaceFrame>(destination->frame) ||
      source->world.snapshot().origin.origin_id != destination->world.snapshot().origin.origin_id) {
    timing.terrain_contacts.clear();
    timing.terrain_episodes.clear();
  }
  destination->world.inherit_contact_timing(std::move(timing));
  destination->members = std::move(source->members);
  for (auto &[id, resident] : destination->members)
    resident.shadow_quiet_real_sec = 0;
  *std::ranges::find(active_, source, &std::unique_ptr<Active>::get) = std::move(destination);
  return true;
}

void PhysicsManager::transfer_assembly(
    const Universe &universe,
    CraftId id,
    physics::PhysicsNeighborhood &source,
    physics::PhysicsNeighborhood &destination
) {
  copy_assembly(universe, id, source, destination);
  if (&source != &destination) {
    auto timing = source.contact_timing();
    source.remove_craft(id);
    destination.inherit_contact_timing(std::move(timing));
  }
}

void PhysicsManager::release_craft(Universe &universe, CraftId craft_id) {
  auto *local = find(craft_id);
  assert(!universe.craft_.at(craft_id).solver_owns_motion());
  local->world.remove_craft(craft_id);
  local->members.erase(craft_id);
  if (craft_id == local->anchor_id) {
    if (!local->members.empty()) choose_anchor(universe, *local);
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

void PhysicsManager::assign_solver_authority(Universe::CraftEntry &entry, const Active &local) {
  entry.motion_authority = local.compound() ? Universe::MotionAuthority::compound
                                            : Universe::MotionAuthority::neighborhood;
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
  if (entry.landed && !entry.landed->part_poses.empty()) {
    double radius_meters = 0;
    for (std::size_t i = 0; i < craft.parts().size(); ++i) {
      const auto &pose = entry.landed->part_poses[i];
      const auto &collider =
          entry.colliders.empty() ? craft.parts()[i].colliders : entry.colliders[i];
      for (const auto &polygon : collider.polygons)
        for (const auto vertex : polygon)
          radius_meters = std::max(
              radius_meters, (pose.position_meters + vertex.rotate(pose.angle_rad)).length()
          );
    }
    return radius_meters;
  }
  const auto center = craft.mass_properties().center_of_mass_meters;
  const auto geometry = geometry_hash(craft, entry.colliders);
  const auto found = radius_cache_.find(id);
  if (found != radius_cache_.end() && found->second.center == center &&
      found->second.geometry == geometry)
    return found->second.radius;
  const auto radius = entry.colliders.empty()
                          ? interaction_radius_meters(craft, craft.part_colliders())
                          : interaction_radius_meters(craft, entry.colliders);
  radius_cache_.insert_or_assign(id, InteractionRadius{center, geometry, radius});
  return radius;
}

std::optional<BlockedTick> PhysicsManager::prepare(
    Universe &universe,
    Step &step,
    double next_ut_sec,
    bool retry,
    std::span<const CraftId> excluded,
    const std::map<CraftId, orbit::OrbitState> &waking,
    std::span<const Pair> forced_links,
    bool checkpoint,
    std::span<const Pair> prepared_links
) {
  const auto original_size = active_.size();
  const bool advances = next_ut_sec > universe.ut_sec();
  std::vector<Transfer> transfers;
  std::vector<CraftId> deferred;
  std::map<Pair, double> linked_until;
  std::set<Pair> mandatory_links;
  std::set<Pair> proximity_links;
  CraftId current = CraftId::invalid;
  const auto rollback = [&] {
    for (const auto &[id, source, destination, geometry, incoming] : transfers)
      if (destination && destination->world.contains(id)) destination->world.remove_craft(id);
    active_.resize(original_size);
  };
  try {
    if (advances) {
      for (const auto id : universe.craft_order()) {
        const auto &entry = universe.craft_.at(id);
        if (!entry.landed) continue;
        const auto session_id = universe.session_for_craft(id);
        const auto *session = universe.control(session_id);
        const bool acquired =
            session && session->attached() &&
            entry.landed_control != std::pair{session_id, session->attachment_revision()};
        if (!acquired && (rails_only_ || !requires_physics(universe, id, true))) continue;
        current = id;
        const auto reason =
            acquired ? LandedWakeReason::control_acquisition : LandedWakeReason::actuation;
        if (physics::PhysicsNeighborhood::at_world_capacity()) {
          rollback();
          universe.landed_facts_.emplace_back(
              LandedWakeDiagnostic{
                  id, entry.landed->body, universe.ut_sec(), reason, TickBlockReason::world_capacity
              }
          );
          return BlockedTick{
              id,
              next_ut_sec,
              universe.ut_sec(),
              TickBlockReason::world_capacity,
              "Landed craft cannot wake at Box2D world capacity"
          };
        }
        active_.push_back(make_landed_neighbor(universe, id));
        step.landed_wakes.emplace(id, reason);
      }
      ensure_members(universe, current, excluded, waking, deferred);
    }
    step.neighborhoods.reserve(active_.size());
    for (const auto &local : active_) {
      current = local->anchor_id;
      if (std::ranges::all_of(local->members, [&](const auto &item) {
            return std::ranges::find(excluded, item.first) != excluded.end();
          }))
        continue;
      auto &entry = step.neighborhoods.emplace_back(local.get(), NeighborhoodStep{}).second;
      if (advances) {
        if (auto blocked = local->prepare(universe, entry, next_ut_sec, retry, excluded)) {
          rollback();
          return blocked;
        }
      }
    }
    {
      if (auto blocked = stage_regrouping(
              universe,
              step,
              next_ut_sec,
              transfers,
              current,
              retry,
              excluded,
              waking,
              forced_links,
              linked_until,
              mandatory_links,
              proximity_links,
              checkpoint,
              prepared_links
          )) {
        rollback();
        return blocked;
      }
    }
    if (advances) {
      for (auto &[local, entry] : step.neighborhoods)
        if (local->compound()) certify_coast(universe, *local, entry, next_ut_sec);
    }
    universe.landed_facts_.reserve(universe.landed_facts_.size() + step.landed_wakes.size());
  } catch (const std::domain_error &error) {
    rollback();
    return BlockedTick{
        current, next_ut_sec, std::nullopt, TickBlockReason::invalid_trajectory, error.what()
    };
  } catch (...) {
    rollback();
    throw;
  }
  commit_transfers(universe, step, transfers);
  for (const auto &[id, reason] : step.landed_wakes)
    complete_landed_wake(universe, id, *find(id), reason);
  linked_until_ = std::move(linked_until);
  mandatory_links_ = std::move(mandatory_links);
  proximity_links_ = std::move(proximity_links);
  for (const auto id : deferred)
    if (!find(id)) remember_released_shadow(universe, id);
  std::erase_if(released_shadows_, [&](const auto &entry) {
    return find(entry.first) || !controlled(universe, entry.first);
  });
  for (const auto id : excluded) {
    auto *local = find(id);
    if (!local) continue;
    // The frozen checkpoint is already staged.
    universe.craft_.at(id).motion_authority = Universe::MotionAuthority::rails;
    local->world.remove_craft(id);
    local->members.erase(id);
    if (!local->members.empty() && local->anchor_id == id) choose_anchor(universe, *local);
  }
  if (!excluded.empty())
    std::erase_if(active_, [](const auto &local) { return local->members.empty(); });
  return {};
}

std::optional<BlockedTick> PhysicsManager::stage_regrouping(
    Universe &universe,
    Step &step,
    double next_ut_sec,
    std::vector<Transfer> &transfers,
    CraftId &current,
    bool retry,
    std::span<const CraftId> excluded,
    const std::map<CraftId, orbit::OrbitState> &waking,
    std::span<const Pair> forced_links,
    std::map<Pair, double> &linked_until,
    std::set<Pair> &mandatory_links,
    std::set<Pair> &proximity_links,
    bool checkpoint,
    std::span<const Pair> prepared_links
) {
  const auto now = universe.ut_sec();
  const bool advances = next_ut_sec > now;
  std::vector<CraftId> ids;
  std::vector<double> radii;
  std::vector<Active *> owners;
  std::vector<std::size_t> envelope_indices;
  const auto order = universe.craft_order();
  for (std::size_t i = 0; i < order.size(); ++i) {
    const auto id = order[i];
    if ((universe.craft_is_frozen(id) && !waking.contains(id)) ||
        std::ranges::find(excluded, id) != excluded.end())
      continue;
    const auto radius = interaction_radius(universe, id);
    auto *owner = find(id);
    if (!radius && !owner) continue;
    ids.push_back(id);
    radii.push_back(radius.value_or(0));
    owners.push_back(owner);
    envelope_indices.push_back(i);
  }

  std::vector<std::size_t> parent(ids.size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto root = [&](std::size_t index) {
    while (parent[index] != index) {
      parent[index] = parent[parent[index]];
      index = parent[index];
    }
    return index;
  };
  const auto link_mandatory = [&](std::size_t a, std::size_t b) {
    mandatory_links.insert(std::minmax(ids[a], ids[b]));
    parent[root(b)] = root(a);
  };
  std::map<const Active *, std::vector<std::size_t>> proximity_worlds;
  for (const auto &[first, second] : proximity_links_) {
    auto *owner = find(first);
    if (owner && owner == find(second)) proximity_worlds.try_emplace(owner);
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto found = proximity_worlds.find(owners[i]);
    if (found != proximity_worlds.end()) found->second.push_back(i);
  }
  for (const auto &[first, second] : mandatory_links_) {
    const auto a = std::ranges::find(ids, first) - ids.begin();
    const auto b = std::ranges::find(ids, second) - ids.begin();
    if (a < std::ssize(ids) && b < std::ssize(ids) && owners[a] && owners[a] == owners[b])
      link_mandatory(a, b);
  }
  if (checkpoint) {
    linked_until = linked_until_;
    for (const auto &[local, members] : proximity_worlds) {
      for (std::size_t i = 0; i < members.size(); ++i) {
        for (std::size_t j = i + 1; j < members.size(); ++j) {
          const auto a = members[i];
          const auto b = members[j];
          if (local->world.has_touching_contacts(ids[a], ids[b])) link_mandatory(a, b);
        }
      }
    }
    for (const auto &[first, second] : forced_links) {
      const auto a = std::ranges::find(ids, first);
      const auto b = std::ranges::find(ids, second);
      if (a == ids.end() || b == ids.end()) continue;
      // Known limitation (audit c2aa72c, finding 3). Checkpoint regrouping
      // honors forced links even for suppressed pairs. This is deferred.
      link_mandatory(a - ids.begin(), b - ids.begin());
      linked_until[{first, second}] = now + ENCOUNTER_COOLDOWN_SEC;
    }
  } else {
    // a shared solver can contain several independent mandatory components
    // use their previous connectivity for interaction retention and cooldown
    std::vector<std::size_t> previous_component(ids.size());
    for (std::size_t i = 0; i < ids.size(); ++i)
      previous_component[i] = root(i);
    std::iota(parent.begin(), parent.end(), 0);
    mandatory_links.clear();
    const double resident_horizon = now + ADMISSION_LEAD_SEC;
    const double other_horizon = std::max(next_ut_sec, resident_horizon);
    const double resident_end =
        std::ceil(resident_horizon / ADMISSION_LEAD_SEC) * ADMISSION_LEAD_SEC;
    const double other_end = std::ceil(other_horizon / ADMISSION_LEAD_SEC) * ADMISSION_LEAD_SEC;
    const EnvelopeRow *resident_row = nullptr;
    const EnvelopeRow *other_row = nullptr;
    for (std::size_t a = 0; a < ids.size(); ++a) {
      for (std::size_t b = a + 1; b < ids.size(); ++b) {
        if (universe.landed_state(ids[a]) && universe.landed_state(ids[b]) && !owners[a] &&
            !owners[b])
          continue;
        const bool shared = owners[a] && owners[a] == owners[b];
        const bool resident = shared && (!proximity_worlds.contains(owners[a]) ||
                                         previous_component[a] == previous_component[b]);
        const Pair pair{ids[a], ids[b]};
        const bool pinned = resident && !owners[a]->members.at(ids[a]).managed &&
                            !owners[b]->members.at(ids[b]).managed;
        const bool touching = shared && owners[a]->world.has_touching_contacts(ids[a], ids[b]);
        const bool forced =
            std::ranges::find(forced_links, Pair{ids[a], ids[b]}) != forced_links.end();
        current = ids[a];
        const double horizon = resident ? resident_horizon : other_horizon;
        const double forecast_end = resident ? resident_end : other_end;
        const double radius =
            radii[a] + radii[b] + BASELINE_MARGIN_METERS + (resident ? RELEASE_MARGIN_METERS : 0);
        bool linked = touching || forced || std::ranges::binary_search(prepared_links, pair);
        const auto plan = instant_plans_.find(pair);
        const bool retain_shared =
            resident && plan != instant_plans_.end() && plan->second.pending_event();
        // Known limitation (audit c2aa72c, finding 3). A forced admission
        // involving either craft can release suppression for a resolved pair.
        // Maintaining suppression across forced regrouping is deferred.
        if (plan != instant_plans_.end() && plan->second.kind == InstantPlan::Kind::resolved &&
            std::ranges::any_of(forced_links, [&](const Pair &link) {
              return link.first == ids[a] || link.second == ids[a] || link.first == ids[b] ||
                     link.second == ids[b];
            }))
          plan->second.kind = InstantPlan::Kind::ordinary_handoff;
        if (!pinned && !linked && !instant_suppressed(pair) && radii[a] > 0 && radii[b] > 0) {
          auto *&row = resident ? resident_row : other_row;
          if (!row) row = &prepare_envelope_row(universe, forecast_end);
          if (!clearly_separated(
                  (*row)[envelope_indices[a]], (*row)[envelope_indices[b]], radius
              )) {
            const auto pair_state = universe.predict_craft_interaction(
                ids[a],
                ids[b],
                radii[a] + radii[b] + (resident ? RELEASE_MARGIN_METERS : 0),
                forecast_end
            );
            linked = pair_state.within_baseline ||
                     (pair_state.encounter && pair_state.encounter->ut_sec <= horizon) ||
                     (pair_state.time_to_impact_sec &&
                      *pair_state.time_to_impact_sec <= ADMISSION_LEAD_SEC);
            const bool unclear =
                !pair_state.complete && pair_state.searched_through_ut_sec <= horizon;
            if (resident && unclear) linked = true;
            if (!resident && !linked && unclear && advances &&
                pair_state.searched_through_ut_sec <= next_ut_sec && !waking.contains(ids[a]) &&
                !waking.contains(ids[b])) {
              return BlockedTick{
                  ids[a],
                  next_ut_sec,
                  pair_state.searched_through_ut_sec,
                  TickBlockReason::incomplete_coverage,
                  "Craft interaction search could not clear the requested interval"
              };
            }
          }
        }
        if (linked) linked_until[pair] = now + ENCOUNTER_COOLDOWN_SEC;
        if (resident && !linked) {
          const auto last = linked_until_.find(pair);
          if (last != linked_until_.end() && last->second > now) linked_until[pair] = last->second;
        }
        if (pinned || retain_shared || linked_until.contains(pair)) link_mandatory(a, b);
      }
    }

    std::vector<std::size_t> component_sizes(ids.size());
    for (std::size_t i = 0; i < ids.size(); ++i)
      ++component_sizes[root(i)];
    // Keep a settling singleton in the anchor solver until it can leave cleanly.
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const auto *local = owners[i];
      if (!local || local->anchor_id == ids[i] || component_sizes[root(i)] != 1 ||
          !requires_physics(universe, ids[i], true))
        continue;
      const auto anchor = std::ranges::find(ids, local->anchor_id);
      if (anchor != ids.end() &&
          (!proximity_worlds.contains(local) ||
           previous_component[i] == previous_component[anchor - ids.begin()]))
        link_mandatory(anchor - ids.begin(), i);
    }
  }

  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto id = ids[i];
    if (owners[i] || !universe.landed_state(id) ||
        std::ranges::none_of(mandatory_links, [&](const Pair &pair) {
          return pair.first == id || pair.second == id;
        }))
      continue;
    current = id;
    if (physics::PhysicsNeighborhood::at_world_capacity()) {
      universe.landed_facts_.emplace_back(
          LandedWakeDiagnostic{
              id,
              universe.landed_state(id)->body,
              now,
              LandedWakeReason::encounter,
              TickBlockReason::world_capacity
          }
      );
      return BlockedTick{
          id,
          next_ut_sec,
          now,
          TickBlockReason::world_capacity,
          "Landed encounter cannot wake at Box2D world capacity"
      };
    }
    auto local = make_landed_neighbor(universe, id);
    auto &prepared = step.neighborhoods.emplace_back(local.get(), NeighborhoodStep{}).second;
    if (advances)
      if (auto blocked = local->prepare(universe, prepared, next_ut_sec, retry, {})) return blocked;
    owners[i] = local.get();
    active_.push_back(std::move(local));
    step.landed_wakes.emplace(id, LandedWakeReason::encounter);
  }

  const auto sample = [&](CraftId id) {
    if (const auto found = waking.find(id); found != waking.end()) return found->second;
    const auto state = universe.sample_live_craft(id);
    if (!state) throw std::domain_error("Neighborhood member has no committed orbital state");
    return orbit::OrbitState{state->ut_sec, state->state, state->output_origin_id};
  };
  const auto body_frame = [&](const Active &local) {
    const auto &frame = local.world.snapshot();
    return CoordFrameSnapshot{
        {now, {}, frame.origin.origin_id}, frame.orientation_rad, frame.angular_velocity_rad_per_s
    };
  };
  const auto surface_position = [&](std::size_t member, const CoordFrameSnapshot &frame) {
    const auto *owner = owners[member];
    if (!owner) return frame.to_local(universe.origins_, sample(ids[member])).position;
    return CoordTransform::between(universe.origins_, owner->world.snapshot(), frame)
        .transform_point(owner->world.assembly_motion(ids[member]).center_of_mass.position);
  };
  const auto surface_extent_meters = [&](std::span<const std::size_t> members,
                                         const CoordFrameSnapshot &frame) {
    std::vector<Vec2d> positions;
    positions.reserve(members.size());
    double extent_meters = 0;
    for (const auto member : members) {
      const auto position = surface_position(member, frame);
      for (std::size_t i = 0; i < positions.size(); ++i) {
        extent_meters = std::max(
            extent_meters, (position - positions[i]).length() + radii[member] + radii[members[i]]
        );
      }
      extent_meters = std::max(extent_meters, 2 * radii[member]);
      positions.push_back(position);
    }
    return extent_meters;
  };
  using Decline = SurfaceGrouping::Decline;
  const auto surface_fit = [&](std::span<const std::size_t> members,
                               const Active &local,
                               bool proximity,
                               bool retaining) -> std::optional<Decline> {
    const auto &frame = local.world.snapshot();
    for (const auto member : members) {
      const auto *owner = owners[member];
      if (proximity && (!owner || !owner->surface_admitted)) return Decline::motion;
      if (owner && owner->surface_admitted &&
          owner->world.snapshot().origin.origin_id != frame.origin.origin_id)
        return Decline::body;
      const auto id = ids[member];
      const auto &vehicle = universe.craft(id);
      const auto &geometry = universe.craft_.at(id).colliders;
      const auto transform = owner ? std::optional{CoordTransform::between(
                                         universe.origins_, owner->world.snapshot(), frame
                                     )}
                                   : std::nullopt;
      if (proximity) {
        const auto center =
            transform->transform_motion(owner->world.assembly_motion(id).center_of_mass);
        const auto limit_m_per_s =
            retaining ? SURFACE_RELEASE_SPEED_M_PER_S : SURFACE_ENTRY_SPEED_M_PER_S;
        if (center.velocity.length() > limit_m_per_s) return Decline::motion;
        if (center.position.length() + radii[member] > SURFACE_GROUP_EXTENT_METERS)
          return Decline::extent;
        const auto position_meters = surface_position(member, body_frame(local));
        const auto &body = universe.body(universe.origins_.origin(frame.origin.origin_id).name);
        auto &terrain = terrain_profiles_.at(body.id());
        const auto longitude_rad = std::atan2(position_meters.y, position_meters.x);
        const auto clearance_meters = position_meters.length() - body.config().radius_meters -
                                      terrain.elevation(longitude_rad) - radii[member];
        if (clearance_meters > SURFACE_RELEASE_CLEARANCE_METERS) return Decline::motion;
      }
      const auto sampled =
          owner ? std::vector<CoordState>{} : vehicle.sample_parts(sample(id), frame);
      for (std::size_t part = 0; part < vehicle.parts().size(); ++part) {
        const auto state =
            owner ? transform->transform_state(owner->world.part_state(id, part)) : sampled[part];
        const auto &polygons =
            geometry.empty() ? vehicle.parts()[part].colliders.polygons : geometry[part].polygons;
        double radius_meters = 0;
        for (const auto &polygon : polygons)
          for (const auto vertex : polygon)
            radius_meters = std::max(radius_meters, vertex.length());
        const auto speed_m_per_s = state.velocity_m_per_s.length() +
                                   std::abs(state.angular_velocity_rad_per_s) * radius_meters;
        if (!(speed_m_per_s < physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S))
          return Decline::representability;
        if (proximity && speed_m_per_s > (retaining ? SURFACE_RELEASE_PART_SPEED_M_PER_S
                                                    : SURFACE_ENTRY_PART_SPEED_M_PER_S))
          return Decline::motion;
      }
    }
    return {};
  };

  std::vector<std::vector<std::size_t>> components(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i)
    components[root(i)].push_back(i);

  std::vector<bool> proximity_components(ids.size());
  struct ProximityLink {
    std::size_t first;
    std::size_t second;
    double distance_meters;
    bool retained;
  };
  std::vector<ProximityLink> candidates;
  for (std::size_t a = 0; a < ids.size(); ++a) {
    if (!owners[a]) continue;
    for (std::size_t b = a + 1; b < ids.size(); ++b) {
      if (!owners[b] || root(a) == root(b)) continue;
      const auto *surface = owners[a]->surface_admitted ? owners[a] : owners[b];
      if (!surface->surface_admitted) continue;
      const auto frame = body_frame(*surface);
      const auto distance_meters =
          (surface_position(a, frame) - surface_position(b, frame)).length();
      const bool retained =
          owners[a] == owners[b] && proximity_links_.contains(Pair{ids[a], ids[b]});
      if (retained || distance_meters <= SURFACE_PROXIMITY_RADIUS_METERS)
        candidates.push_back({a, b, distance_meters, retained});
    }
  }
  // favor still-valid links before considering new neighbors, then prefer shorter links
  std::ranges::sort(candidates, {}, [](const ProximityLink &link) {
    return std::tuple{!link.retained, link.distance_meters, link.first, link.second};
  });
  for (const auto &[a, b, distance_meters, retained] : candidates) {
    const auto first = root(a);
    const auto second = root(b);
    if (first == second) continue;
    const auto *surface = owners[a]->surface_admitted ? owners[a] : owners[b];
    auto members = components[first];
    members.insert(members.end(), components[second].begin(), components[second].end());
    const auto extent_meters = surface_extent_meters(members, body_frame(*surface));
    const auto limit_meters =
        SURFACE_PROXIMITY_RADIUS_METERS + (retained ? SURFACE_PROXIMITY_RELEASE_MARGIN_METERS : 0);
    std::optional<Decline> decline;
    if (distance_meters > limit_meters) decline = Decline::distance;
    else if (extent_meters > SURFACE_GROUP_EXTENT_METERS) decline = Decline::extent;
    else decline = surface_fit(members, *surface, true, retained);
    if (decline == Decline::extent && extent_meters <= SURFACE_GROUP_EXTENT_METERS &&
        owners[b] != surface && owners[b]->surface_admitted)
      decline = surface_fit(members, *owners[b], true, retained);
    step.surface_grouping.push_back(
        {ids[a],
         ids[b],
         now,
         SurfaceGrouping::Reason::proximity,
         distance_meters,
         extent_meters,
         decline}
    );
    if (decline) continue;
    proximity_links.emplace(ids[a], ids[b]);
    proximity_components[first] = true;
    parent[second] = first;
    components[first] = std::move(members);
    components[second].clear();
  }

  for (const auto &[first, second] : mandatory_links) {
    const auto a = std::ranges::find(ids, first) - ids.begin();
    const auto b = std::ranges::find(ids, second) - ids.begin();
    const auto *surface = owners[a] && owners[a]->surface_admitted ? owners[a] : owners[b];
    if (!surface || !surface->surface_admitted) continue;
    const auto frame = body_frame(*surface);
    step.surface_grouping.push_back(
        {first,
         second,
         now,
         SurfaceGrouping::Reason::mandatory,
         (surface_position(a, frame) - surface_position(b, frame)).length(),
         surface_extent_meters(components[root(a)], frame),
         {}}
    );
  }

  struct Cluster {
    std::vector<std::size_t> members;
    Active *destination{};
    const Active *surface_frame{};
    std::size_t retained_bodies{};
    bool retains_surface{};
  };
  std::map<std::size_t, Cluster> clusters;
  for (std::size_t i = 0; i < ids.size(); ++i)
    clusters[root(i)].members.push_back(i);

  // a split component can reuse its body's frame even when the original solver
  // stays with a different component
  for (auto &[key, cluster] : clusters) {
    for (const auto member : cluster.members) {
      const auto *local = owners[member];
      if (local && local->surface_admitted &&
          !surface_fit(cluster.members, *local, proximity_components[key], true)) {
        cluster.surface_frame = local;
        break;
      }
    }
  }

  // each solver offers its anchor's component. prefer suitable static terrain,
  // then the offer that keeps the most bodies and their contact cache
  for (const auto &local : active_) {
    const auto anchor = std::ranges::find(ids, local->anchor_id);
    std::size_t candidate = ids.size();
    if (anchor != ids.end() && owners[anchor - ids.begin()] == local.get()) {
      candidate = anchor - ids.begin();
    } else if (const auto first = std::ranges::find(owners, local.get()); first != owners.end()) {
      candidate = first - owners.begin();
    }
    if (candidate == ids.size()) continue;
    const auto key = root(candidate);
    auto &cluster = clusters.at(key);
    std::size_t bodies = 0;
    for (const auto member : cluster.members)
      if (owners[member] == local.get()) bodies += universe.craft(ids[member]).parts().size();
    const bool surface = local->surface_admitted && cluster.surface_frame &&
                         !surface_fit(cluster.members, *local, proximity_components[key], true);
    const bool suitable = surface || (!cluster.surface_frame &&
                                      (!local->surface_admitted || cluster.members.size() == 1));
    if (suitable && (surface > cluster.retains_surface || bodies > cluster.retained_bodies)) {
      cluster.retained_bodies = bodies;
      cluster.retains_surface = surface;
      cluster.destination = local.get();
    }
  }

  const auto prepared = [&](const Active *local) -> NeighborhoodStep & {
    return std::ranges::find(
               step.neighborhoods, local, &std::pair<Active *, NeighborhoodStep>::first
    )
        ->second;
  };
  for (auto &[key, cluster] : clusters) {
    if (cluster.members.size() == 1) {
      const auto index = cluster.members.front();
      const auto id = ids[index];
      auto *source = owners[index];
      if (!source) continue;
      if (!checkpoint && !source->surface_admitted && source->members.at(id).managed &&
          !controlled(universe, id) && !requires_physics(universe, id, true) &&
          !instant_participant(id, now)) {
        transfers.push_back({id, source, nullptr});
        prepared(source).inputs.erase(id);
        continue;
      }
    }
    const bool detailed = std::ranges::any_of(cluster.members, [&](std::size_t index) {
      const auto *owner = owners[index];
      const auto id = ids[index];
      if (rails_only_ && cluster.members.size() == 1 && owner && owner->surface_admitted &&
          owner->compound() && !requires_physics(universe, id, true))
        return false;
      return (owner && !owner->members.at(id).managed) || needs_detail(universe, id);
    });
    if (rails_only_ && detailed) {
      return BlockedTick{
          ids[cluster.members.front()],
          next_ut_sec,
          now,
          TickBlockReason::unresolved_endpoint,
          "Encounter requires detailed physics before advancing warp"
      };
    }
    const auto representation =
        detailed ? CollisionRepresentation::detailed : CollisionRepresentation::compound;
    if (!cluster.destination || cluster.destination->world.representation() != representation) {
      if (physics::PhysicsNeighborhood::at_world_capacity()) {
        return BlockedTick{
            ids[cluster.members.front()],
            next_ut_sec,
            now,
            TickBlockReason::world_capacity,
            "Box2D world capacity exhausted"
        };
      }
      const auto controlled_member = std::ranges::find_if(cluster.members, [&](std::size_t index) {
        return controlled(universe, ids[index]);
      });
      current =
          ids[controlled_member == cluster.members.end() ? cluster.members.front()
                                                         : *controlled_member];
      const auto *source = find(current);
      const auto *retained_frame =
          cluster.destination ? cluster.destination : cluster.surface_frame;
      if (!retained_frame && source && !source->surface_admitted &&
          std::holds_alternative<SurfaceFrame>(source->frame))
        retained_frame = source;
      auto local =
          retained_frame
              ? std::make_unique<Active>(*retained_frame, universe.origins_, representation)
              : std::make_unique<Active>(
                    current,
                    source ? source->substeps : settings_.substeps,
                    universe.origins_,
                    sample(current),
                    source ? source->recenter : settings_.recenter,
                    representation
                );
      if (!cluster.destination) local->anchor_id = current;
      cluster.destination = local.get();
      active_.push_back(std::move(local));
      auto &entry = step.neighborhoods.emplace_back(cluster.destination, NeighborhoodStep{}).second;
      if (advances) {
        if (auto blocked = cluster.destination->prepare(universe, entry, next_ut_sec, retry, {}))
          return blocked;
      }
    }
    for (const auto index : cluster.members) {
      auto *source = owners[index];
      auto *destination = cluster.destination;
      if (source == destination) continue;
      current = ids[index];
      auto &move = transfers.emplace_back(Transfer{current, source, destination});
      if (source) {
        copy_assembly(universe, current, source->world, destination->world);
        prepared(source).inputs.erase(current);
      } else {
        const auto &entry = universe.craft_.at(current);
        move.geometry = entry.colliders.empty() ? entry.craft->part_colliders() : entry.colliders;
        destination->world.add_craft(*entry.craft, sample(current), move.geometry, settings_.weld);
        std::map<CraftId, Member> staged;
        staged.emplace(current, Member{settings_.weld, LocalPhysicsPolicy::event_driven, {}, true});
        move.incoming = staged.extract(current);
      }
      if (advances) {
        auto &target = prepared(destination);
        target.inputs[current].accelerations_m_per_s2 = destination->world.effective_accelerations(
            current, target.frame_step->motion(), universe
        );
      }
    }
  }
  return {};
}

void PhysicsManager::certify_coast(
    Universe &universe, const Active &local, NeighborhoodStep &step, double end_ut
) {
  if (local.world.has_terrain() || !local.world.contact_timing().pairs.empty() ||
      std::ranges::any_of(step.inputs, [&](const auto &item) {
        if (universe.landed_state(item.first)) return true;
        const auto sample = universe.sample_live_craft(item.first);
        if (!sample) return false;
        const auto &body = universe.body(sample->output_origin_id);
        if (!body.atmosphere()) return false;
        const auto shell = body.config().radius_meters + body.atmosphere()->extent_meters;
        const auto travel = sample->state.velocity.length() * (end_ut - universe.ut_sec());
        return sample->state.position.length() <= shell + travel;
      }))
    return;
  for (auto a = step.inputs.begin(); a != step.inputs.end(); ++a) {
    if (local.world.has_touching_contacts(a->first)) return;
    const auto first_radius = interaction_radius(universe, a->first);
    if (!first_radius) return;
    for (auto b = std::next(a); b != step.inputs.end(); ++b) {
      const auto second_radius = interaction_radius(universe, b->first);
      if (!second_radius) return;
      const double radius = *first_radius + *second_radius;
      const auto forecast = universe.predict_craft_interaction(a->first, b->first, radius, end_ut);
      if (!forecast.complete || forecast.distance_meters <= radius || forecast.encounter) return;
    }
  }
  std::map<CraftId, orbit::OrbitState> endpoints;
  for (const auto &[id, input] : step.inputs) {
    auto &registered = *universe.craft_.at(id).craft;
    const auto &patches = registered.predict_patches(universe.ut_sec(), end_ut).segments;
    const auto state = patches.sample_at(end_ut, universe.origins_);
    if (!state) return;
    endpoints.emplace(id, orbit::OrbitState{end_ut, state->state, state->native_origin_id});
  }
  step.certified_coast = std::move(endpoints);
}

void PhysicsManager::commit_transfers(
    Universe &universe, Step &step, std::span<Transfer> transfers
) {
  if (transfers.empty()) return;
  std::map<std::pair<Active *, Active *>, physics::ContactTiming> contact_timing;
  for (const auto &move : transfers) {
    if (!move.source || !move.destination) continue;
    const auto &source_timing = move.source->world.contact_timing();
    if (source_timing.pairs.empty() && source_timing.terrain_contacts.empty() &&
        source_timing.terrain_episodes.empty() && source_timing.craft_contact_quiet_sec.empty())
      continue;
    auto [entry, inserted] =
        contact_timing.try_emplace(std::pair{move.source, move.destination}, source_timing);
    if (inserted && (!std::holds_alternative<SurfaceFrame>(move.source->frame) ||
                     !std::holds_alternative<SurfaceFrame>(move.destination->frame) ||
                     move.source->world.snapshot().origin.origin_id !=
                         move.destination->world.snapshot().origin.origin_id)) {
      entry->second.terrain_contacts.clear();
      entry->second.terrain_episodes.clear();
    }
  }
  for (auto &[id, source, destination, geometry, incoming] : transfers) {
    if (!source) {
      destination->members.insert(std::move(incoming));
      universe.craft_.at(id).colliders = std::move(geometry);
      continue;
    }
    auto &entry = universe.craft_.at(id);
    if (!destination) handoff_to_rails(universe, id);
    else if (entry.solver_owns_motion()) assign_solver_authority(entry, *destination);
    source->world.remove_craft(id);
    auto member = source->members.extract(id);
    if (destination) {
      member.mapped().shadow_quiet_interrupted = true;
      destination->members.insert(std::move(member));
    }
  }
  for (auto &[route, timing] : contact_timing)
    route.second->world.inherit_contact_timing(std::move(timing));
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

void PhysicsManager::collect_inputs(Universe &universe, Step &step) {
  for (auto &[local, prepared] : step.neighborhoods)
    local->collect_inputs(universe, prepared);
}

std::vector<PhysicsManager::Pair> PhysicsManager::prepared_clear_pass_links(
    const Universe &universe
) const {
  std::vector<Pair> links;
  for (const auto &[pair, plan] : instant_plans_) {
    if (plan.kind != InstantPlan::Kind::clear_pass || universe.craft_is_frozen(pair.first) ||
        universe.craft_is_frozen(pair.second))
      continue;
    const auto *first = find(pair.first);
    const auto *second = find(pair.second);
    if (first == second) continue;
    // The cast used ballistic motion. A load integrated in a local solver
    // can change the pass before the next scan, so let ordinary physics
    // cover the pair for this interval.
    if ((first && has_actuation(universe.craft(pair.first).newtonian().pending_part_loads())) ||
        (second && has_actuation(universe.craft(pair.second).newtonian().pending_part_loads())))
      links.push_back(pair);
  }
  return links;
}


void PhysicsManager::settle_supported_craft(Universe &universe) {
  std::vector<std::pair<CraftId, LandedState>> resting;
  for (const auto &local : active_) {
    if (!local->surface_admitted) continue;
    const auto body = local->world.terrain_body();
    if (!body) continue;
    const auto &frame = local->world.snapshot();
    const auto timing = local->world.contact_timing();
    for (const auto &[id, member] : local->members) {
      const auto &entry = universe.craft_.at(id);
      if (!entry.solver_owns_motion() || local->world.has_touching_contacts(id, false) ||
          instant_participant(id, universe.ut_sec()))
        continue;
      const auto support = timing.terrain_episodes.find({id, *body});
      if (support == timing.terrain_episodes.end() ||
          support->second.quiet_sec < physics::LANDED_QUIET_SEC)
        continue;
      const auto required = mandatory_reasons(universe, id, true);
      if (required &
          (reason_bit(MandatoryReason::actuation) | reason_bit(MandatoryReason::autosteer) |
           reason_bit(MandatoryReason::pending_part_load) | reason_bit(MandatoryReason::contact)))
        continue;
      const auto motion = local->world.assembly_motion(id).center_of_mass;
      const auto &craft = *entry.craft;
      const auto parts = local->world.part_states(id);
      bool moving = false;
      for (std::size_t i = 0; i < parts.size(); ++i) {
        const auto &collider =
            entry.colliders.empty() ? craft.parts()[i].colliders : entry.colliders[i];
        double radius_meters = 0;
        for (const auto &polygon : collider.polygons)
          for (const auto vertex : polygon)
            radius_meters = std::max(radius_meters, vertex.length());
        const auto &part = parts[i];
        if (part.velocity_m_per_s.length() +
                radius_meters * std::abs(part.angular_velocity_rad_per_s) >
            physics::LANDED_PART_SPEED_METERS_PER_SEC) {
          moving = true;
          break;
        }
      }
      if (moving) continue;
      LandedState landed{
          *body,
          motion.position + frame.origin_offset_meters.rotate(-frame.orientation_rad),
          shortest_angle_delta(frame.orientation_rad, craft.newtonian().angle_rad())
      };
      const auto transform = CoordTransform::between(
          universe.origins_, frame, universe.landed_frame(landed, universe.ut_sec())
      );
      landed.part_poses.reserve(parts.size());
      for (const auto &part : parts)
        landed.part_poses.push_back(transform.transform_pose(part.pose));
      auto &history = landed_support_[id];
      for (const auto &contact : timing.terrain_contacts)
        if (contact.craft == id) history.terrain_contacts.insert(contact);
      history.terrain_episodes.emplace(
          support->first,
          physics::TerrainContactEpisode{
              support->second.last_contact_ut_sec, 0, support->second.impact_observed
          }
      );
      resting.emplace_back(id, std::move(landed));
    }
  }
  universe.landed_facts_.reserve(universe.landed_facts_.size() + resting.size());
  for (const auto &[id, landed] : resting) {
    auto &entry = universe.craft_.at(id);
    entry.landed = landed;
    const auto session_id = universe.session_for_craft(id);
    if (const auto *session = universe.control(session_id))
      entry.landed_control = std::pair{session_id, session->attachment_revision()};
    else entry.landed_control.reset();
    entry.motion_authority = Universe::MotionAuthority::landed;
    entry.last_valid = universe.landed_frame(landed, universe.ut_sec()).origin;
    std::erase_if(universe.encounters_, [&](const auto &pair) {
      return pair.first.first == id || pair.first.second == id;
    });
    release_craft(universe, id);
    universe.landed_facts_.emplace_back(LandedSettlement{id, landed, universe.ut_sec()});
  }
  if (!resting.empty()) universe.publish_tick(universe.ut_sec());
}

std::unique_ptr<PhysicsManager::Active> PhysicsManager::make_landed_neighbor(
    Universe &universe, CraftId id, bool register_geometry
) {
  const auto &landed = *universe.landed_state(id);
  const auto frame = universe.landed_frame(landed, universe.ut_sec());
  const auto representation = !rails_only_ && needs_detail(universe, id)
                                  ? CollisionRepresentation::detailed
                                  : CollisionRepresentation::compound;
  auto local = make_managed_shadow(
      universe, id, frame.origin, frame.origin.origin_id, representation, register_geometry
  );
  if (!landed.part_poses.empty()) {
    physics::AssemblySnapshot assembly{id, frame, {}, settings_.weld};
    assembly.parts.reserve(landed.part_poses.size());
    for (const auto &pose : landed.part_poses)
      assembly.parts.push_back({pose, {}});
    const auto transform =
        CoordTransform::between(universe.origins_, frame, local->world.snapshot());
    local->world.import_assembly(
        universe.craft(id), assembly, transform, universe.craft_.at(id).colliders
    );
  }
  local->surface_admitted = true;
  const auto &body = universe.bodies_.at(static_cast<std::uint32_t>(landed.body) - 1);
  auto &terrain = terrain_profiles_.try_emplace(body.id(), body.name(), body.config().radius_meters)
                      .first->second;
  const double extent_meters = interaction_radius(universe, id).value_or(0);
  const auto footprint = TerrainProfile::swept_coverage(
      landed.position_meters, landed.position_meters, extent_meters + TERRAIN_INSTALL_MARGIN_METERS
  );
  local->world.prepare_terrain(
      body.id(), terrain, std::span(&footprint, 1), std::span(&footprint, 1)
  );
  return local;
}

void PhysicsManager::complete_landed_wake(
    Universe &universe, CraftId id, Active &local, LandedWakeReason reason
) {
  auto &entry = universe.craft_.at(id);
  const auto frame = universe.landed_frame(*entry.landed, universe.ut_sec());
  entry.craft->install_orbit_seed(frame.origin);
  entry.published_seed = frame.origin;
  entry.published_seed_revision = entry.craft->seed_revision();
  entry.last_valid = frame.origin;
  universe.landed_facts_.emplace_back(LandedWake{id, *entry.landed, universe.ut_sec(), reason});
  entry.landed.reset();
  entry.landed_control.reset();
  if (auto history = landed_support_.extract(id); history && reason == LandedWakeReason::staging)
    local.world.inherit_contact_timing(std::move(history.mapped()));
  assign_solver_authority(entry, local);
  std::erase_if(universe.encounters_, [&](const auto &pair) {
    return pair.first.first == id || pair.first.second == id;
  });
  invalidate_encounter_envelopes();
}

bool PhysicsManager::wake_landed(Universe &universe, CraftId id, LandedWakeReason reason) {
  const auto *landed = universe.landed_state(id);
  if (!landed) return true;
  if (physics::PhysicsNeighborhood::at_world_capacity()) {
    universe.landed_facts_.emplace_back(
        LandedWakeDiagnostic{
            id, landed->body, universe.ut_sec(), reason, TickBlockReason::world_capacity
        }
    );
    return false;
  }
  universe.landed_facts_.reserve(universe.landed_facts_.size() + 1);
  auto local = make_landed_neighbor(universe, id);
  auto &resident = *local;
  active_.push_back(std::move(local));
  complete_landed_wake(universe, id, resident, reason);
  return true;
}

bool PhysicsManager::resolve_ground_event(
    Universe &universe, const TimedEventCandidate &event, std::vector<TickFact> &facts
) {
  assert(event.instant_ground && event.ut_sec == universe.ut_sec());
  if (physics::PhysicsNeighborhood::at_world_capacity()) return false;

  const auto id = event.craft_id;
  const auto index = static_cast<std::uint32_t>(*event.body) - 1;
  const auto &body = universe.bodies_.at(index);
  const auto origin = universe.body_origin_ids_.at(index);
  const auto ut_sec = universe.ut_sec();
  const auto body_angle_rad = body.rotation().angle_rad(ut_sec);
  const auto spin_rad_per_s = body.rotation().rate_rad_per_s();
  const CoordFrameSnapshot surface{{ut_sec, {}, origin}, body_angle_rad, spin_rad_per_s};
  const auto sample = universe.sample_live_craft(id, origin);
  if (!sample) return false;
  const auto center = surface.to_local(universe.origins_, {ut_sec, sample->state, origin});
  const auto distance_meters = center.position.length();
  if (!(distance_meters > 0)) return false;

  auto &entry = universe.craft_.at(id);
  auto &craft = *entry.craft;
  auto *source = find(id);
  const auto weld = source ? source->members.at(id).weld : settings_.weld;
  auto colliders = entry.colliders.empty() ? craft.part_colliders() : entry.colliders;
  physics::AssemblySnapshot stopped{id, surface, universe.sample_craft_parts(id, surface), weld};
  auto &terrain = terrain_profiles_.at(body.id());
  TerrainForecast::Motion placement;
  placement.rotation = {std::numeric_limits<double>::infinity()};
  for (std::size_t i = 0; i < stopped.parts.size(); ++i) {
    const auto &pose = stopped.parts[i].pose;
    const auto offset_meters = pose.position_meters - center.position;
    for (const auto &polygon : colliders[i].polygons)
      for (const auto vertex : polygon)
        placement.extent_m =
            std::max(placement.extent_m, (offset_meters + vertex.rotate(pose.angle_rad)).length());
    placement.parts.push_back(
        {craft.parts()[i].part_id(), offset_meters, pose.angle_rad, colliders[i].polygons}
    );
  }
  const auto outward = center.position / distance_meters;
  const double extent_meters = placement.extent_m;
  const double upper_meters = terrain.radius_m() + terrain.maximum_relief_m() + extent_meters +
                              TERRAIN_INSTALL_MARGIN_METERS;
  const double lower_meters =
      std::max(0.0, terrain.radius_m() - terrain.maximum_relief_m() - extent_meters);
  // project the committed pose onto the physical surface along the local radial.
  // use the clearance side of the bracket so the ordinary solver starts outside.
  const auto resting = forecast_terrain(
      terrain,
      std::move(placement),
      0,
      1,
      [&](double fraction) -> std::optional<CoordState> {
        return CoordState{
            {std::lerp(upper_meters, lower_meters, fraction) * outward, 0},
            (lower_meters - upper_meters) * outward,
            0
        };
      },
      [](double, double) { return std::optional{0.0}; }
  );
  if (!resting.contact && !resting.possible_contact) return false;
  const auto &forecast_contact = *event.terrain_contact;
  auto contact = forecast_contact.fallback
                     ? (resting.contact ? *resting.contact : *resting.possible_contact)
                     : forecast_contact;
  const auto sample_incoming = [&](TerrainContactPoint &point) {
    const auto part = std::ranges::find(craft.parts(), point.part, &craft::Part::part_id);
    if (part == craft.parts().end()) return;
    const auto &state = stopped.parts[part - craft.parts().begin()];
    point.incoming_body_fixed_m_per_s =
        state.velocity_m_per_s +
        state.angular_velocity_rad_per_s *
            (point.point_body_fixed_m - state.pose.position_meters).perpendicular();
  };
  sample_incoming(contact);
  for (auto &point : contact.simultaneous)
    sample_incoming(point);
  // select the strongest point in the committed motion for the primary fact
  const auto normal_speed = [](const TerrainContactPoint &point) {
    return point.incoming_body_fixed_m_per_s.dot(point.outward_normal_body_fixed);
  };
  const auto primary = std::ranges::min_element(contact.simultaneous, {}, normal_speed);
  if (primary != contact.simultaneous.end() && normal_speed(*primary) < normal_speed(contact))
    std::swap(static_cast<TerrainContactPoint &>(contact), *primary);
  NeighborhoodStep contacts;
  contacts.contacts.emplace_back().terrain.push_back(
      {.terrain = {body.id(), contact.segment},
       .part = {id, contact.part},
       .ut_sec = ut_sec,
       .frame = surface,
       .point_meters = contact.point_body_fixed_m,
       .outward_normal = contact.outward_normal_body_fixed,
       .incoming_m_per_s = contact.incoming_body_fixed_m_per_s,
       .normal_impulse_newton_sec =
           craft.mass_properties().total_mass_kg *
           std::max(0.0, -center.velocity.dot(contact.outward_normal_body_fixed)),
       .continued = false,
       .approximate_frame = forecast_contact.approximate,
       .closing_speed_meters_per_sec = std::max(0.0, -normal_speed(contact)),
       .first_impact = true,
       .response = CollisionResponse::instant,
       .simultaneous = std::move(contact.simultaneous)}
  );
  const auto resting_center_meters =
      std::lerp(upper_meters, lower_meters, resting.certified_through_ut_sec) * outward;
  for (auto &part : stopped.parts) {
    part.pose.position_meters += resting_center_meters - center.position;
    part.velocity_m_per_s = {};
    part.angular_velocity_rad_per_s = 0;
  }

  const auto seed = surface.from_local(universe.origins_, {resting_center_meters, {}}, origin);
  const auto representation = source        ? source->world.representation()
                              : rails_only_ ? CollisionRepresentation::compound
                                            : CollisionRepresentation::detailed;
  Active::Frame frame{SurfaceFrame(body.rotation(), seed)};
  auto destination =
      source
          ? std::make_unique<Active>(*source, universe.origins_, representation, std::move(frame))
          : std::make_unique<Active>(
                id,
                settings_.substeps,
                universe.origins_,
                seed,
                settings_.recenter,
                representation,
                std::move(frame)
            );
  const auto into_world =
      CoordTransform::between(universe.origins_, surface, destination->world.snapshot());
  destination->world.import_assembly(craft, stopped, into_world, colliders);
  destination->anchor_id = id;
  destination->members.emplace(
      id, source ? source->members.at(id) : Member{weld, LocalPhysicsPolicy::event_driven, {}, true}
  );

  const auto footprint = TerrainProfile::swept_coverage(
      resting_center_meters, resting_center_meters, extent_meters + TERRAIN_INSTALL_MARGIN_METERS
  );
  destination->world.prepare_terrain(
      body.id(), terrain, std::span(&footprint, 1), std::span(&footprint, 1)
  );
  auto timing = source ? source->world.contact_timing() : physics::ContactTiming{};
  std::erase_if(timing.terrain_episodes, [&](const auto &item) {
    return item.first.second != body.id();
  });
  std::erase_if(timing.terrain_contacts, [&](const auto &item) {
    return item.segment.body != body.id();
  });
  timing.terrain_episodes.insert_or_assign(
      {id, body.id()}, physics::TerrainContactEpisode{ut_sec, 0, true}
  );
  destination->world.inherit_contact_timing(std::move(timing));
  destination->surface_admitted = true;
  auto &member = destination->members.at(id);
  member.quiet_since_ut.reset();
  member.shadow_quiet_interrupted = true;
  const auto momentum_kg_m2_per_s =
      destination->world.assembly_motion(id).angular_momentum_kg_m2_per_s;
  const bool replace = source && source->members.size() == 1;
  if (!replace) active_.reserve(active_.size() + 1);
  facts.reserve(facts.size() + 1 + static_cast<bool>(forecast_contact.fallback));

  assign_solver_authority(entry, *destination);
  if (replace) {
    *std::ranges::find(active_, source, &std::unique_ptr<Active>::get) = std::move(destination);
  } else {
    if (source) {
      source->world.remove_craft(id);
      source->members.erase(id);
      if (source->anchor_id == id) choose_anchor(universe, *source);
    }
    active_.push_back(std::move(destination));
  }
  entry.colliders = std::move(colliders);
  released_shadows_.erase(id);
  craft.newtonian().set_solved_attitude(
      craft.newtonian().angle_rad(), spin_rad_per_s, momentum_kg_m2_per_s
  );
  craft.install_orbit_seed(seed);
  entry.published_seed = seed;
  entry.published_seed_revision = craft.seed_revision();
  entry.last_valid = seed;
  invalidate_encounter_envelopes();
  publish_collisions(universe, contacts, facts);
  if (forecast_contact.fallback)
    facts.emplace_back(
        TerrainCollisionDiagnostic{id, body.id(), ut_sec, *forecast_contact.fallback}
    );
  return true;
}

std::optional<TimedEventCandidate> PhysicsManager::instant_ground_event(
    const Universe &universe, CraftId craft_id, const TerrainForecast &forecast
) const {
  if (!settings_.enabled || !interaction_radius(universe, craft_id)) return {};
  const auto &contact = forecast.contact ? forecast.contact : forecast.possible_contact;
  if (!contact) return {};
  const double ut_sec = forecast.contact ? forecast.ut_sec : forecast.certified_through_ut_sec;
  if (forecast.contact && ut_sec == universe.ut_sec() &&
      contact->incoming_body_fixed_m_per_s.dot(contact->outward_normal_body_fixed) >= 0)
    return {};
  return TimedEventCandidate{
      ut_sec,
      TimedEventReason::localized_collision,
      craft_id,
      {},
      forecast.motion.body,
      contact,
      {},
      true
  };
}

std::vector<std::pair<CraftId, TerrainForecast>> PhysicsManager::forecast_ground(
    Universe &universe, const Step &step, double end_ut
) {
  const double now = universe.ut_sec();
  const auto &origins = universe.origins_;
  std::vector<std::pair<CraftId, TerrainForecast>> pending;
  const auto arc_acceleration =
      [](const orbit::OrbitState &seed, double mu, double lo, double hi) -> std::optional<double> {
    const auto shape = orbit::geometry(mu, seed);
    const double orbit_bound_m_per_s2 = shape.periapsis > 0
                                            ? 1.000001 * (mu / shape.periapsis) / shape.periapsis
                                            : std::numeric_limits<double>::infinity();
    try {
      const auto start =
          lo == seed.epoch ? seed.state : orbit::UniversalPropagator(mu, seed).state_at(lo);
      const double half_radius_meters = start.position.length() / 2;
      const double local_bound_m_per_s2 = (mu / half_radius_meters) / half_radius_meters;
      const double dt_sec = hi - lo;
      // a displacement smaller than half the initial radius excludes reaching that radius
      // anywhere in this span, so gravity need not be bounded at a distant periapsis
      const double travel_meters =
          dt_sec * (start.velocity.length() + 0.5 * local_bound_m_per_s2 * dt_sec);
      if (travel_meters < half_radius_meters)
        return std::min(local_bound_m_per_s2, orbit_bound_m_per_s2);
    } catch (const std::domain_error &) {
    } catch (const std::runtime_error &) {
    } catch (const std::invalid_argument &) {}
    if (std::isfinite(orbit_bound_m_per_s2)) return orbit_bound_m_per_s2;
    return {};
  };
  for (const auto id : universe.craft_order()) {
    auto &entry = universe.craft_.at(id);
    if (entry.frozen || entry.landed) continue;
    auto &craft = *entry.craft;
    const auto *local = find(id);
    const NeighborhoodStep *prepared = nullptr;
    if (local) {
      const auto found = std::ranges::find_if(step.neighborhoods, [&](const auto &item) {
        return item.first == local;
      });
      if (found != step.neighborhoods.end()) prepared = &found->second;
    }
    const auto loads = craft.newtonian().pending_part_loads();
    // an unloaded, isolated comoving shadow cannot change the published rails motion
    const bool integrates = prepared && prepared->certified_coast.empty() &&
                            (entry.solver_owns_motion() || local->members.size() > 1 ||
                             local->world.has_terrain() || has_actuation(loads));
    const bool sample_world = local && (integrates || end_ut == now);
    TerrainForecast::Motion assumptions;
    assumptions.trajectory = craft.orbit_state();
    assumptions.attitude_ut_sec = now;
    assumptions.attitude_rad = craft.newtonian().angle_rad();
    const auto mass = craft.mass_properties();
    assumptions.spin_rad_per_s =
        mass.moment_of_inertia_kg_m2 > 0
            ? craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
            : 0;
    assumptions.prepared_loads.assign(loads.begin(), loads.end());
    auto seed = craft.orbit_state();
    const bool surface = sample_world && std::holds_alternative<SurfaceFrame>(local->frame);
    Vec2d local_center, local_velocity, local_acceleration;
    double shape_turn_extent = 0;
    if (sample_world) {
      const auto &start = local->world.snapshot();
      const auto assembly = local->world.assembly_motion(id);
      seed = start.origin;
      local_center = assembly.center_of_mass.position;
      local_velocity = assembly.center_of_mass.velocity;
      if (integrates) {
        const auto &input = prepared->inputs.at(id);
        Vec2d force;
        for (std::size_t i = 0; i < input.accelerations_m_per_s2.size(); ++i)
          force += input.part_masses_kg[i] * input.accelerations_m_per_s2[i];
        for (const auto &load : input.loads)
          force += load.force_in_part_newtons.rotate(
              local->world.part_state(id, load.part_index).pose.angle_rad
          );
        if (mass.total_mass_kg > 0) local_acceleration = force / mass.total_mass_kg;
      }
      if (mass.moment_of_inertia_kg_m2 > 0)
        assumptions.spin_rad_per_s =
            assembly.angular_momentum_kg_m2_per_s / mass.moment_of_inertia_kg_m2;
    }
    for (std::size_t i = 0; i < craft.parts().size(); ++i) {
      const auto &part = craft.parts()[i];
      auto position = part.position_meters - mass.center_of_mass_meters;
      auto angle = part.angle_rad;
      if (sample_world) {
        const auto pose = local->world.part_state(id, i).pose;
        const auto &frame = local->world.snapshot();
        position = (pose.position_meters - local_center)
                       .rotate(frame.orientation_rad - assumptions.attitude_rad);
        angle = pose.angle_rad + frame.orientation_rad - assumptions.attitude_rad;
      }
      const auto &polygons =
          entry.colliders.empty() ? part.colliders.polygons : entry.colliders[i].polygons;
      for (const auto &poly : polygons) {
        for (const auto vertex : poly) {
          assumptions.extent_m =
              std::max(assumptions.extent_m, (position + vertex.rotate(angle)).length());
          if (integrates)
            shape_turn_extent = std::max(
                shape_turn_extent,
                local->compound() ? (position + vertex.rotate(angle)).length() : vertex.length()
            );
        }
      }
      assumptions.parts.push_back({part.part_id(), position, angle, polygons});
    }

    std::optional<AtmosphericState> atmospheric_start;
    double aerodynamic_acceleration_m_per_s2 = 0;
    if (!sample_world && mass.total_mass_kg > 0) {
      const auto &primary = universe.body(seed.origin_id);
      if (primary.atmosphere()) {
        const auto current = craft.state_at(now);
        if (in_atmosphere(primary, current)) {
          atmospheric_start = AtmosphericState{
              {now, current, seed.origin_id},
              assumptions.attitude_rad,
              assumptions.spin_rad_per_s,
          };
          const auto &air = *primary.atmosphere();
          const double density_kg_per_m3 =
              air.density_kg_per_m3(-TerrainProfile::maximum_elevation_m);
          const auto relative_velocity_m_per_s =
              current.velocity - primary.air_velocity_m_per_s(current.position);
          const double relative_spin_rad_per_s =
              assumptions.spin_rad_per_s - primary.rotation().rate_rad_per_s();
          const auto inertia_per_mass_m2 = mass.moment_of_inertia_kg_m2 / mass.total_mass_kg;
          const auto radius_of_gyration_meters = std::sqrt(inertia_per_mass_m2);
          const double speed_bound_m_per_s =
              std::hypot(
                  relative_velocity_m_per_s.length(),
                  radius_of_gyration_meters * relative_spin_rad_per_s
              ) +
              4 * primary.config().surface_gravity_m_per_s2 * (end_ut - now);
          const double spin_bound_rad_per_s = radius_of_gyration_meters > 0
                                                  ? speed_bound_m_per_s / radius_of_gyration_meters
                                                  : std::abs(relative_spin_rad_per_s);
          double force_bound_newtons = 0;
          double torque_bound_newton_meters = 0;
          for (const auto &part : craft.parts()) {
            const double lever_meters =
                craft::aerodynamic_offset_meters(part, mass.center_of_mass_meters).length();
            const double point_speed_m_per_s =
                radius_of_gyration_meters > 0
                    ? speed_bound_m_per_s *
                          std::hypot(1.0, lever_meters / radius_of_gyration_meters)
                    : speed_bound_m_per_s + lever_meters * spin_bound_rad_per_s;
            const double force_newtons = 0.5 * density_kg_per_m3 *
                                         craft::maximum_aerodynamic_area_m2(part.aero) *
                                         point_speed_m_per_s * point_speed_m_per_s;
            force_bound_newtons += force_newtons;
            torque_bound_newton_meters +=
                lever_meters * force_newtons +
                density_kg_per_m3 * part.aero.angular_damping_m5_per_s * spin_bound_rad_per_s;
          }
          aerodynamic_acceleration_m_per_s2 = force_bound_newtons / mass.total_mass_kg;
          if (mass.moment_of_inertia_kg_m2 > 0)
            assumptions.max_angular_acceleration_rad_per_s2 =
                torque_bound_newton_meters / mass.moment_of_inertia_kg_m2;
        }
      }
    }

    // Bound the anchor before switching primaries. While all body-relative
    // distances stay above half their initial values, each possible gravity
    // source has a known acceleration bound.
    if (!surface && end_ut > now) {
      try {
        const auto frame = sample_world ? local->world.snapshot() : CoordFrameSnapshot{};
        const auto native = sample_world ? frame.origin.origin_id : craft.origin_id();
        const auto start = sample_world ? frame.origin.state : craft.state_at(now);
        const double duration = end_ut - now;
        std::vector<std::tuple<double, double, double>> separation;
        separation.reserve(universe.bodies_.size());
        double acceleration = 0;
        for (const auto &body : universe.bodies_) {
          const auto target =
              universe.body_origin_ids_.at(static_cast<std::uint32_t>(body.id()) - 1);
          double body_acceleration = 0;
          for (auto origin = target; origins.origin(origin).parent;) {
            const auto &arc = origins.origin(origin);
            const auto parent = *arc.parent;
            const auto bound = arc_acceleration(
                *arc.orbit_about_parent, origins.origin(parent).gravitational_parameter, now, end_ut
            );
            if (!bound) {
              body_acceleration = std::numeric_limits<double>::infinity();
              break;
            }
            body_acceleration += *bound;
            origin = parent;
          }
          const auto relative = origins.offset(native, target, now);
          const double radius = (start.position + relative.position).length();
          const double speed = (start.velocity + relative.velocity).length();
          acceleration = std::max(
              acceleration,
              body_acceleration + (4 * body.gravitational_parameter() / radius) / radius
          );
          separation.emplace_back(radius, speed, body_acceleration);
        }
        const double solver_extent =
            sample_world
                ? frame.origin_offset_meters.length() + local_center.length() +
                      2 * shape_turn_extent +
                      1.00001 * physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S * duration
                : 0;
        std::size_t index = 0;
        const bool clear = std::ranges::all_of(universe.bodies_, [&](const auto &body) {
          const auto [radius, speed, body_acceleration] = separation[index++];
          const double travel =
              duration *
              (speed + 0.5 *
                           (acceleration + body_acceleration + aerodynamic_acceleration_m_per_s2) *
                           duration);
          return travel < radius / 2 &&
                 radius - travel - solver_extent - assumptions.extent_m >
                     body.config().radius_meters + TerrainProfile::maximum_elevation_m;
        });
        if (clear) {
          if (!sample_world && loads.empty()) {
            for (const auto &body : universe.bodies_) {
              auto accepted = assumptions;
              accepted.body = body.id();
              accepted.rotation = body.rotation();
              terrain_plans_.insert_or_assign(
                  std::pair{id, body.id()},
                  TerrainForecast{
                      std::move(accepted),
                      TerrainForecast::State::clear,
                      end_ut,
                      end_ut,
                      TerrainForecast::Clearance::global_radial_separation,
                      {}
                  }
              );
            }
          }
          continue;
        }
      } catch (const std::domain_error &) {
      } catch (const std::runtime_error &) {
      } catch (const std::invalid_argument &) {}
    }

    orbit::OrbitPatchSegments patches;
    try {
      if (surface || end_ut == now) patches = {{{seed, now, end_ut}}, end_ut, true};
      else
        patches = integrates ? orbit::build_step_patches(origins, seed, now, end_ut)
                             : orbit::build_step_patches(origins, craft.orbit_state(), now, end_ut);
    } catch (const std::domain_error &) {
    } catch (const std::runtime_error &) {
    } catch (const std::invalid_argument &) {}

    // terrain casts and multiple bodies can request the same integrated endpoint
    std::map<double, std::optional<AtmosphericState>> atmospheric_samples;
    for (const auto &body : universe.bodies_) {
      const auto target = universe.body_origin_ids_.at(static_cast<std::uint32_t>(body.id()) - 1);
      auto motion = assumptions;
      motion.body = body.id();
      motion.rotation = body.rotation();
      const auto key = std::pair{id, body.id()};
      if ((prepared && prepared->terrain_coverage &&
           prepared->terrain_coverage->first == body.id() &&
           prepared->terrain_coverage->second >= end_ut) ||
          (end_ut == now && local && local->world.terrain_body() == body.id())) {
        terrain_plans_.insert_or_assign(
            key,
            TerrainForecast{
                std::move(motion),
                TerrainForecast::State::clear,
                end_ut,
                end_ut,
                TerrainForecast::Clearance::resident_coverage,
                {}
            }
        );
        continue;
      }
      const auto previous = terrain_plans_.find(key);
      if (!integrates && !atmospheric_start && loads.empty() && previous != terrain_plans_.end()) {
        const auto &forecast = previous->second;
        const auto &prior = forecast.motion;
        if (forecast.certified_through_ut_sec >= end_ut && prior.trajectory == motion.trajectory &&
            prior.prepared_loads.empty() && prior.extent_m == motion.extent_m &&
            prior.spin_rad_per_s == motion.spin_rad_per_s &&
            std::abs(shortest_angle_delta(
                motion.attitude_rad,
                prior.attitude_rad + prior.spin_rad_per_s * (now - prior.attitude_ut_sec)
            )) < 1e-9 &&
            std::ranges::equal(prior.parts, motion.parts, [](const auto &a, const auto &b) {
              return a.part == b.part && a.position_meters == b.position_meters &&
                     a.angle_rad == b.angle_rad && a.polygons == b.polygons;
            }))
          continue;
      }
      terrain_plans_.erase(key);
      auto clearance = TerrainForecast::Clearance::global_radial_separation;
      const auto make_unresolved = [&](double certified) {
        return TerrainForecast{
            motion,
            certified > now ? TerrainForecast::State::certified_prefix
                            : TerrainForecast::State::current_attention,
            certified,
            certified,
            {},
            {}
        };
      };
      const auto radius_m = body.config().radius_meters;
      double certified = now;
      try {
        // A numerical fallback supplies endpoints only. Use its enclosing
        // displacement proof before asking for interior samples.
        if (!sample_world && origins.origins().size() == 1) {
          const auto start = craft.state_at(now);
          const double r = start.position.length();
          const double dt = end_ut - now;
          const double mu = origins.origin(craft.origin_id()).gravitational_parameter;
          if (dt * (start.velocity.length() + (2 * mu / r / r) * dt) < r / 2 &&
              r / 2 > radius_m + TerrainProfile::maximum_elevation_m + motion.extent_m)
            continue;
        }
        if (patches.patches.empty()) {
          const auto ordinary = integrates ? prepared->frame_step->snapshot_at(now)
                                           : std::optional<CoordFrameSnapshot>{};
          const auto start_native = ordinary ? ordinary->origin.state : craft.state_at(now);
          const auto native = ordinary ? ordinary->origin.origin_id : craft.origin_id();
          const double r = start_native.position.length();
          const double dt = end_ut - now;
          const double mu = origins.origin(native).gravitational_parameter;
          const double speed = start_native.velocity.length();
          if (target == native && !integrates && dt * (speed + (2 * mu / r / r) * dt) < r / 2 &&
              r / 2 > radius_m + TerrainProfile::maximum_elevation_m + motion.extent_m)
            continue;
          pending.emplace_back(id, make_unresolved(now));
          continue;
        }

        for (const auto &patch : patches.patches) {
          const double begin = std::max(now, patch.begin_ut);
          const double end = std::min(end_ut, patch.end_ut);
          if (end < begin || (end <= certified && end_ut != now)) continue;
          if (begin > certified) break;
          const auto &arc = patch.orbit;
          const auto mu = origins.origin(arc.origin_id).gravitational_parameter;
          std::optional<orbit::UniversalPropagator> propagator;
          if (!surface) propagator.emplace(mu, arc);
          std::set<orbit::OriginId> relative_arcs;
          for (auto origin : {arc.origin_id, target}) {
            while (const auto parent = origins.origin(origin).parent) {
              if (!relative_arcs.erase(origin)) relative_arcs.insert(origin);
              origin = *parent;
            }
          }
          const auto frame_at_start = sample_world ? local->world.snapshot() : CoordFrameSnapshot{};
          const auto spin = frame_at_start.angular_velocity_rad_per_s;
          const auto offset = frame_at_start.origin_offset_meters +
                              local_center.rotate(frame_at_start.orientation_rad);
          const auto sample = [&](double ut) -> std::optional<CoordState> {
            try {
              if (atmospheric_start) {
                const auto &primary = universe.body(atmospheric_start->orbit.origin_id);
                auto [cached, inserted] = atmospheric_samples.try_emplace(ut);
                if (inserted)
                  cached->second =
                      advance_atmospheric_interval(primary, craft, *atmospheric_start, ut);
                if (!cached->second) return {};
                const auto &state = *cached->second;
                const auto offset = origins.offset(state.orbit.origin_id, target, ut);
                return CoordState{
                    {state.orbit.state.position + offset.position, state.angle_rad},
                    state.orbit.state.velocity + offset.velocity,
                    state.angular_velocity_rad_per_s,
                };
              }
              auto state = propagator ? propagator->state_at(ut) : arc.state;
              const auto offset_to_body = origins.offset(arc.origin_id, target, ut);
              state.position += offset_to_body.position;
              state.velocity += offset_to_body.velocity;
              const auto dt = ut - now;
              const auto delta = (dt * local_velocity + (0.5 * dt * dt) * local_acceleration)
                                     .rotate(frame_at_start.orientation_rad);
              const auto frame_offset = (offset + delta).rotate(spin * dt);
              const auto solver_velocity = (local_velocity + dt * local_acceleration)
                                               .rotate(frame_at_start.orientation_rad + spin * dt);
              return CoordState{
                  {state.position + frame_offset,
                   motion.attitude_rad + motion.spin_rad_per_s * (ut - now)},
                  state.velocity + solver_velocity + spin * frame_offset.perpendicular(),
                  motion.spin_rad_per_s
              };
            } catch (const std::domain_error &) {
              return {};
            } catch (const std::runtime_error &) {
              return {};
            }
          };
          const auto bound = [&](double lo, double hi) -> std::optional<double> {
            try {
              auto gravity = surface ? std::optional{0.0} : arc_acceleration(arc, mu, lo, hi);
              if (!gravity) return {};
              const auto dt = hi - now;
              const auto speed = local_velocity.length() + dt * local_acceleration.length();
              *gravity += aerodynamic_acceleration_m_per_s2 + local_acceleration.length() +
                          2 * std::abs(spin) * speed + spin * spin * (offset.length() + dt * speed);
              for (const auto origin : relative_arcs) {
                const auto &body_arc = origins.origin(origin);
                const auto extra = arc_acceleration(
                    *body_arc.orbit_about_parent,
                    origins.origin(*body_arc.parent).gravitational_parameter,
                    lo,
                    hi
                );
                if (!extra) return {};
                *gravity += *extra;
              }
              return gravity;
            } catch (const std::domain_error &) {
              return {};
            } catch (const std::runtime_error &) {
              return {};
            }
          };

          // cover the displacement cap of the local solver and rotation about each part center.
          // let the allowance shrink inside the cast as it searches for the first uncertain span.
          if (integrates) {
            motion.position_uncertainty_m = 2 * shape_turn_extent;
            motion.position_uncertainty_growth_m_per_s =
                1.00001 * physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S +
                local_velocity.length() + 0.5 * (end - now) * local_acceleration.length();
          }
          const auto start = sample(begin);
          const auto accel = bound(begin, end);
          if (start && accel) {
            const double span = end - begin;
            const double travel = span * (start->velocity_m_per_s.length() + 0.5 * *accel * span);
            const double allowance = motion.position_uncertainty_m +
                                     (end - now) * motion.position_uncertainty_growth_m_per_s;
            if (start->pose.position_meters.length() - travel - allowance >
                radius_m + TerrainProfile::maximum_elevation_m + motion.extent_m) {
              certified = end;
              continue;
            }
          }
          auto &profile =
              terrain_profiles_.try_emplace(body.id(), body.name(), radius_m).first->second;
          auto forecast = forecast_terrain(profile, motion, begin, end, sample, bound);
          if (forecast.state == TerrainForecast::State::clear) {
            certified = end;
            clearance = std::max(clearance, *forecast.clearance);
          } else {
            // commit a longer clear prefix before taking an approximate solver contact.
            // near the limit, keep the witness so uncertainty cannot force tiny repeated prefixes.
            const double travel_allowance = motion.position_uncertainty_growth_m_per_s *
                                            (forecast.certified_through_ut_sec - now);
            if (integrates && travel_allowance > shape_turn_extent && !forecast.contact)
              forecast.possible_contact.reset();
            pending.emplace_back(id, std::move(forecast));
          }
          if (certified < end) break;
        }
      } catch (const std::domain_error &) {
      } catch (const std::runtime_error &) {
      } catch (const std::invalid_argument &) {}
      if (certified < end_ut && (pending.empty() || pending.back().first != id ||
                                 pending.back().second.motion.body != body.id()))
        pending.emplace_back(id, make_unresolved(certified));
      if (certified == end_ut && end_ut > now && !integrates && loads.empty())
        terrain_plans_.insert_or_assign(
            key,
            TerrainForecast{
                std::move(motion), TerrainForecast::State::clear, end_ut, end_ut, clearance, {}
            }
        );
    }
  }
  return pending;
}


std::optional<BlockedTick> PhysicsManager::prepare_ground(
    Universe &universe, Step &step, double end_ut_sec, std::vector<TimedEventCandidate> &candidates
) {
  const auto ut_sec = universe.ut_sec();
  for (auto &[resident, prepared] : step.neighborhoods) {
    if (!std::holds_alternative<SurfaceFrame>(resident->frame)) continue;
    const auto &frame = resident->world.snapshot();
    const auto origin = std::ranges::find(universe.body_origin_ids_, frame.origin.origin_id);
    if (origin == universe.body_origin_ids_.end()) continue;
    const auto &body = universe.bodies_.at(origin - universe.body_origin_ids_.begin());
    auto &profile =
        terrain_profiles_.try_emplace(body.id(), body.name(), body.config().radius_meters)
            .first->second;
    const double limit_ut_sec = std::min(end_ut_sec, ut_sec + TERRAIN_COVERAGE_DURATION_SEC);
    const double origin_angle_rad = frame.orientation_rad;
    const auto center_meters = frame.origin_offset_meters.rotate(-origin_angle_rad);
    std::vector<TerrainInterval> install;
    std::vector<TerrainInterval> retain;
    for (const auto &[id, input] : prepared.inputs) {
      const auto &entry = universe.craft_.at(id);
      const auto local_center_meters = resident->world.assembly_motion(id).center_of_mass.position;
      const auto position_meters = center_meters + local_center_meters;
      double extent_meters = 0;
      for (std::size_t i = 0; i < entry.craft->parts().size(); ++i) {
        const auto relative =
            resident->world.part_state(id, i).pose.position_meters - local_center_meters;
        const auto &geometry =
            entry.colliders.empty() ? entry.craft->parts()[i].colliders : entry.colliders[i];
        for (const auto &polygon : geometry.polygons) {
          for (const auto vertex : polygon) {
            // the center of each solver body may move at the velocity cap.
            // include the full part extent under any rotation.
            extent_meters = std::max(extent_meters, relative.length() + 2 * vertex.length());
          }
        }
      }
      if (resident->compound()) extent_meters *= 2;
      const auto motion_meters =
          (limit_ut_sec - ut_sec) * physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S;
      const double footprint_meters = extent_meters + motion_meters + TERRAIN_INSTALL_MARGIN_METERS;
      const auto global_radius_meters = profile.radius_m() + profile.maximum_relief_m();
      const double retained_footprint_meters = footprint_meters + TERRAIN_RETENTION_MARGIN_METERS;
      if (position_meters.length() - retained_footprint_meters <= global_radius_meters)
        retain.push_back(
            TerrainProfile::swept_coverage(
                position_meters, position_meters, retained_footprint_meters
            )
        );
      if (position_meters.length() - footprint_meters <= global_radius_meters)
        install.push_back(
            TerrainProfile::swept_coverage(position_meters, position_meters, footprint_meters)
        );
    }
    try {
      resident->world.prepare_terrain(body.id(), profile, install, retain);
    } catch (const std::domain_error &error) {
      return BlockedTick{
          resident->anchor_id, end_ut_sec, ut_sec, TickBlockReason::terrain_unresolved, error.what()
      };
    }
    if (resident->world.has_terrain()) {
      prepared.terrain_coverage = {body.id(), limit_ut_sec};
      prepared.certified_coast.clear();
    }
    if (limit_ut_sec < end_ut_sec)
      candidates.push_back(
          {limit_ut_sec,
           TimedEventReason::coverage_limit,
           resident->anchor_id,
           {},
           body.id(),
           {},
           {}}
      );
  }
  return {};
}

std::vector<SurfaceAdmission> PhysicsManager::surface_admission(
    Universe &universe,
    const Step &step,
    double end_ut_sec,
    std::span<const std::pair<CraftId, TerrainForecast>> ground,
    const std::set<CraftId> &refused
) {
  std::vector<SurfaceAdmission> decisions;
  if (!settings_.enabled) return decisions;
  const auto ut_sec = universe.ut_sec();
  const auto &origins = universe.origins_;
  for (const auto craft_id : universe.craft_order()) {
    if (universe.landed_state(craft_id) || universe.craft_is_frozen(craft_id) ||
        refused.contains(craft_id) || (rails_only_ && controlled(universe, craft_id)))
      continue;
    const auto *resident = find(craft_id);
    if (resident && resident->anchor_id != craft_id) continue;
    const auto &craft = universe.craft(craft_id);
    const auto radius_meters = interaction_radius(universe, craft_id);
    if (!radius_meters) continue;
    const auto is_surface = resident && std::holds_alternative<SurfaceFrame>(resident->frame);
    if (is_surface && !resident->surface_admitted) continue;
    const auto prepared = std::ranges::find_if(step.neighborhoods, [&](const auto &item) {
      return item.first == resident;
    });
    const auto *inputs = prepared == step.neighborhoods.end() ? nullptr : &prepared->second;
    const bool has_load = has_actuation(craft.newtonian().pending_part_loads());
    const auto group_is_coupled = resident && resident->members.size() > 1;
    const bool touching =
        resident && std::ranges::any_of(resident->members, [&](const auto &member) {
          return resident->world.has_touching_contacts(member.first);
        });

    for (std::size_t index = 0; index < universe.bodies_.size(); ++index) {
      const auto &body = universe.bodies_[index];
      const auto origin_id = universe.body_origin_ids_[index];
      if (is_surface && resident->world.snapshot().origin.origin_id != origin_id) continue;
      const auto contact = std::ranges::find_if(ground, [&](const auto &entry) {
        return entry.first == craft_id && entry.second.motion.body == body.id() &&
               entry.second.contact && !entry.second.contact->approximate &&
               entry.second.ut_sec <= ut_sec + SURFACE_PREPARATION_LEAD_SEC;
      });
      const auto approach_ut_sec =
          contact == ground.end() ? std::optional<double>{} : std::optional{contact->second.ut_sec};
      if (!resident && !has_load && !approach_ut_sec) continue;

      try {
        const auto local_motion = resident
                                      ? resident->world.assembly_motion(craft_id).center_of_mass
                                      : orbit::StateVectors{};
        Vec2d local_acceleration_m_per_s2;
        if (inputs && inputs->inputs.contains(craft_id)) {
          const auto &assembly = inputs->inputs.at(craft_id);
          Vec2d force_newtons;
          for (std::size_t i = 0; i < assembly.accelerations_m_per_s2.size(); ++i)
            force_newtons += assembly.part_masses_kg[i] * assembly.accelerations_m_per_s2[i];
          for (const auto &load : assembly.loads)
            force_newtons += load.force_in_part_newtons.rotate(
                resident->world.part_state(craft_id, load.part_index).pose.angle_rad
            );
          local_acceleration_m_per_s2 = force_newtons / craft.mass_properties().total_mass_kg;
        }
        const auto sample = [&](double at_ut_sec) -> std::optional<orbit::StateVectors> {
          if (resident) {
            const auto frame = at_ut_sec == ut_sec ? std::optional{resident->world.snapshot()}
                               : inputs && inputs->frame_step
                                   ? inputs->frame_step->snapshot_at(at_ut_sec)
                                   : std::nullopt;
            if (!frame) return {};
            const auto dt_sec = at_ut_sec - ut_sec;
            const orbit::StateVectors state{
                local_motion.position + dt_sec * local_motion.velocity +
                    (0.5 * dt_sec * dt_sec) * local_acceleration_m_per_s2,
                local_motion.velocity + dt_sec * local_acceleration_m_per_s2
            };
            return frame->from_local(origins, state, origin_id).state;
          }
          auto state = craft.state_at(at_ut_sec);
          const auto offset = origins.offset(craft.origin_id(), origin_id, at_ut_sec);
          state.position += offset.position;
          state.velocity += offset.velocity;
          return state;
        };
        const auto initial = sample(ut_sec);
        if (!initial) continue;
        const auto current_distance_meters = initial->position.length();
        const auto candidate_distance_meters = body.config().radius_meters +
                                               TerrainProfile::maximum_elevation_m +
                                               *radius_meters + SURFACE_RELEASE_CLEARANCE_METERS;
        const auto horizon_ut_sec = std::min(end_ut_sec, ut_sec + SURFACE_PREPARATION_LEAD_SEC);
        if (!is_surface &&
            current_distance_meters >
                candidate_distance_meters +
                    (initial->velocity.length() + SURFACE_APPROACH_SPEED_ALLOWANCE_M_PER_S) *
                        (horizon_ut_sec - ut_sec))
          continue;
        const double spin_rad_per_s = body.rotation().rate_rad_per_s();
        const auto &geometry = universe.craft_.at(craft_id).colliders;
        const auto &profile =
            terrain_profiles_.try_emplace(body.id(), body.name(), body.config().radius_meters)
                .first;
        double part_motion_m_per_s = 0;
        double group_extent_meters = *radius_meters;
        const auto center_velocity_m_per_s =
            initial->velocity - spin_rad_per_s * initial->position.perpendicular();
        if (resident) {
          const auto local_frame = resident->world.snapshot();
          const CoordFrameSnapshot surface_frame{
              {ut_sec, {{}, {}}, origin_id}, body.rotation().angle_rad(ut_sec), spin_rad_per_s
          };
          const auto to_surface = CoordTransform::between(origins, local_frame, surface_frame);
          for (const auto &[member_id, member] : resident->members) {
            const auto &vehicle = universe.craft(member_id);
            const auto &colliders = universe.craft_.at(member_id).colliders;
            for (std::size_t part_index = 0; part_index < vehicle.parts().size(); ++part_index) {
              const auto state =
                  to_surface.transform_state(resident->world.part_state(member_id, part_index));
              const auto &polygons = colliders.empty()
                                         ? vehicle.parts()[part_index].colliders.polygons
                                         : colliders[part_index].polygons;
              double part_radius_meters = 0;
              for (const auto &polygon : polygons)
                for (const auto vertex : polygon)
                  part_radius_meters = std::max(part_radius_meters, vertex.length());
              const auto offset_meters = state.pose.position_meters -
                                         initial->position.rotate(-surface_frame.orientation_rad);
              group_extent_meters =
                  std::max(group_extent_meters, offset_meters.length() + part_radius_meters);
              const auto relative_m_per_s =
                  state.velocity_m_per_s -
                  center_velocity_m_per_s.rotate(-surface_frame.orientation_rad);
              part_motion_m_per_s = std::max(
                  part_motion_m_per_s,
                  relative_m_per_s.length() +
                      std::abs(state.angular_velocity_rad_per_s) * part_radius_meters
              );
            }
          }
        } else {
          part_motion_m_per_s =
              std::abs(craft.newtonian().angular_velocity_rad_per_s() - spin_rad_per_s) *
              *radius_meters;
        }

        const auto assess = [&](double at_ut_sec) -> std::optional<SurfaceAdmission> {
          const auto state = sample(at_ut_sec);
          if (!state) return {};
          const auto distance_meters = state->position.length();
          if (!(distance_meters > 0)) return {};
          const auto surface_velocity_m_per_s =
              state->velocity - spin_rad_per_s * state->position.perpendicular();
          const auto outward = state->position / distance_meters;
          const double longitude_rad = std::atan2(state->position.y, state->position.x) -
                                       body.rotation().angle_rad(at_ut_sec);
          const auto relief_meters =
              profile->second
                  .bounds(
                      TerrainProfile::swept_coverage(
                          state->position.rotate(-body.rotation().angle_rad(at_ut_sec)),
                          state->position.rotate(-body.rotation().angle_rad(at_ut_sec)),
                          *radius_meters
                      )
                  )
                  .maximum_m;
          const double clearance_meters =
              distance_meters - body.config().radius_meters - relief_meters - *radius_meters;
          const auto tangent_m_per_s = surface_velocity_m_per_s.dot(outward.perpendicular());
          const double radial_m_per_s = surface_velocity_m_per_s.dot(outward);
          const auto terrain_ahead_meters = profile->second.elevation(
              longitude_rad + tangent_m_per_s * SURFACE_PREPARATION_LEAD_SEC / distance_meters
          );
          const auto terrain_here_meters = profile->second.elevation(longitude_rad);
          const auto closing_m_per_s = std::max(
              0.0,
              -radial_m_per_s +
                  (terrain_ahead_meters - terrain_here_meters) / SURFACE_PREPARATION_LEAD_SEC
          );
          return SurfaceAdmission{
              craft_id,
              body.id(),
              at_ut_sec,
              SurfaceAdmission::Decision::enter,
              clearance_meters,
              surface_velocity_m_per_s.length(),
              closing_m_per_s,
              surface_velocity_m_per_s.length() + part_motion_m_per_s,
              group_extent_meters,
              approach_ut_sec
          };
        };
        const auto representable = [&](const SurfaceAdmission &admission) {
          return admission.part_speed_m_per_s +
                         local_acceleration_m_per_s2.length() * SURFACE_PREPARATION_LEAD_SEC <
                     physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S &&
                 admission.extent_meters <= SURFACE_GROUP_EXTENT_METERS;
        };
        const auto eligible = [&](const SurfaceAdmission &admission) {
          const double reach_meters =
              SURFACE_ENTRY_CLEARANCE_METERS +
              SURFACE_PREPARATION_LEAD_SEC *
                  (admission.closing_speed_m_per_s +
                   0.5 * SURFACE_PREPARATION_LEAD_SEC * local_acceleration_m_per_s2.length());
          const bool stays_near =
              admission.clearance_meters +
                  SURFACE_PREPARATION_LEAD_SEC *
                      std::sqrt(
                          std::max(
                              0.0,
                              admission.surface_speed_m_per_s * admission.surface_speed_m_per_s -
                                  std::pow(admission.closing_speed_m_per_s, 2)
                          )
                      ) <
              SURFACE_RELEASE_CLEARANCE_METERS;
          return admission.clearance_meters <= reach_meters &&
                 admission.surface_speed_m_per_s <= SURFACE_ENTRY_SPEED_M_PER_S &&
                 admission.part_speed_m_per_s <= SURFACE_ENTRY_PART_SPEED_M_PER_S &&
                 (stays_near || approach_ut_sec);
        };
        auto current = assess(ut_sec);
        if (!current) continue;
        if (is_surface) {
          const auto future = assess(horizon_ut_sec);
          const bool far_or_fast = current->clearance_meters > SURFACE_RELEASE_CLEARANCE_METERS ||
                                   current->surface_speed_m_per_s > SURFACE_RELEASE_SPEED_M_PER_S ||
                                   current->part_speed_m_per_s > SURFACE_RELEASE_PART_SPEED_M_PER_S;
          current->decision =
              !representable(*current) || (far_or_fast && !touching && !group_is_coupled &&
                                           (!future || !eligible(*future)))
                  ? SurfaceAdmission::Decision::release
                  : SurfaceAdmission::Decision::retain;
          decisions.push_back(*current);
          break;
        }
        if (eligible(*current)) {
          if (!representable(*current)) current->decision = SurfaceAdmission::Decision::refuse;
          decisions.push_back(*current);
          continue;
        }

        const auto predicted_eligible = [&](const SurfaceAdmission &admission) {
          return eligible(admission) && representable(admission) &&
                 admission.surface_speed_m_per_s <=
                     SURFACE_ENTRY_SPEED_M_PER_S - SURFACE_ADMISSION_SPEED_MARGIN_M_PER_S &&
                 admission.part_speed_m_per_s <=
                     SURFACE_ENTRY_PART_SPEED_M_PER_S - SURFACE_ADMISSION_SPEED_MARGIN_M_PER_S;
        };
        // search the prepared interval as well as its beginning. a braking
        // craft can become suitable before it leaves the clearance envelope.
        double previous_ut_sec = ut_sec;
        for (int i = 1; i <= SURFACE_ADMISSION_SAMPLES && horizon_ut_sec > ut_sec; ++i) {
          const auto at_ut_sec =
              std::lerp(ut_sec, horizon_ut_sec, static_cast<double>(i) / SURFACE_ADMISSION_SAMPLES);
          auto next = assess(at_ut_sec);
          if (next && predicted_eligible(*next)) {
            for (int refine = 0; refine < SURFACE_ADMISSION_REFINEMENTS; ++refine) {
              const auto middle_ut_sec = std::midpoint(previous_ut_sec, next->ut_sec);
              auto middle = assess(middle_ut_sec);
              if (middle && predicted_eligible(*middle)) next = middle;
              else previous_ut_sec = middle_ut_sec;
            }
            decisions.push_back(*next);
            break;
          }
          previous_ut_sec = at_ut_sec;
        }
      } catch (const std::domain_error &) {
      } catch (const std::runtime_error &) {
      } catch (const std::invalid_argument &) {}
    }
  }
  return decisions;
}

SurfaceAdmission PhysicsManager::apply_surface_admission(
    Universe &universe, SurfaceAdmission admission
) {
  auto *resident = find(admission.craft_id);
  if (admission.decision == SurfaceAdmission::Decision::enter && resident &&
      resident->surface_admitted) {
    const auto index = static_cast<std::uint32_t>(admission.body) - 1;
    admission.decision =
        resident->world.snapshot().origin.origin_id == universe.body_origin_ids_.at(index)
            ? SurfaceAdmission::Decision::retain
            : SurfaceAdmission::Decision::refuse;
    return admission;
  }
  if (admission.decision == SurfaceAdmission::Decision::release && !resident) return admission;
  const auto index = static_cast<std::uint32_t>(admission.body) - 1;
  const auto name = admission.decision == SurfaceAdmission::Decision::enter
                        ? std::optional<std::string_view>{universe.bodies_.at(index).name()}
                        : std::nullopt;
  if (admission.decision == SurfaceAdmission::Decision::enter && resident) {
    const auto diagnostics = surface_admission(universe, Step{}, universe.ut_sec(), {}, {});
    const auto actual = std::ranges::find_if(diagnostics, [&](const SurfaceAdmission &decision) {
      return decision.craft_id == admission.craft_id && decision.body == admission.body;
    });
    if (actual == diagnostics.end() || actual->decision != SurfaceAdmission::Decision::enter) {
      admission.decision = SurfaceAdmission::Decision::refuse;
    } else {
      admission.clearance_meters = actual->clearance_meters;
      admission.surface_speed_m_per_s = actual->surface_speed_m_per_s;
      admission.closing_speed_m_per_s = actual->closing_speed_m_per_s;
      admission.part_speed_m_per_s = actual->part_speed_m_per_s;
      admission.extent_meters = actual->extent_meters;
    }
  }
  if (admission.decision == SurfaceAdmission::Decision::enter ||
      admission.decision == SurfaceAdmission::Decision::release) {
    bool transferred = false;
    try {
      transferred = transfer_frame(universe, admission.craft_id, name);
    } catch (const std::domain_error &) {
    } catch (const std::runtime_error &) {
    } catch (const std::invalid_argument &) {}
    if (transferred) find(admission.craft_id)->surface_admitted = name.has_value();
    else admission.decision = SurfaceAdmission::Decision::refuse;
  }
  admission.ut_sec = universe.ut_sec();
  return admission;
}

std::optional<BlockedTick> PhysicsManager::solve(
    Universe &universe,
    Step &step,
    double end_ut,
    double limit,
    const std::function<std::optional<BlockedTick>(double)> &prepare_prefix
) {
  const auto can_shorten = [](const auto &entry) {
    return entry.first->compound()
               ? entry.second.certified_coast.empty()
               : entry.first->members.size() > 1 || entry.first->world.has_terrain();
  };
  step.reached_ut = limit;
  if (limit == end_ut && std::ranges::none_of(step.neighborhoods, can_shorten)) {
    for (auto &[local, prepared] : step.neighborhoods)
      (void)local->solve(universe, prepared);
    return {};
  }

  struct Probe {
    physics::PhysicsNeighborhood::Rollback saved;
    NeighborhoodStep slice;
    std::set<CraftId> changed;
  };
  std::map<Active *, Probe> probes;
  const auto restore = [&] {
    for (const auto &[local, probe] : probes)
      local->world.restore(probe.saved);
  };
  const auto run = [&](Active &local, NeighborhoodStep &original, bool checkpoint) {
    auto position = probes.find(&local);
    if (position == probes.end())
      position = probes.emplace(&local, Probe{local.world.save_for_rollback(), {}, {}}).first;
    auto &probe = position->second;
    auto &slice = probe.slice;
    slice.frame_step = step.reached_ut == end_ut
                           ? std::move(original.frame_step)
                           : local.prepare_frame(universe.origins_, step.reached_ut, true);
    if (!slice.frame_step)
      throw std::domain_error("Cannot sample the local frame at the checkpoint");
    slice.inputs = original.inputs;
    slice.certified_coast = original.certified_coast;
    slice.outcomes = original.outcomes;
    slice.ground_certified = original.ground_certified;
    slice.terrain_coverage = original.terrain_coverage;
    if (step.reached_ut < end_ut) {
      for (auto &[id, input] : slice.inputs) {
        if (local.compound()) continue;
        input.accelerations_m_per_s2 =
            local.world.effective_accelerations(id, slice.frame_step->motion(), universe);
      }
      for (auto &[id, endpoint] : slice.certified_coast) {
        const auto &patches = universe.craft_.at(id)
                                  .craft->predict_patches(universe.ut_sec(), step.reached_ut)
                                  .segments;
        const auto sample = patches.sample_at(step.reached_ut, universe.origins_);
        if (!sample) throw std::domain_error("Certified coast cannot sample the solver checkpoint");
        endpoint = {step.reached_ut, sample->state, sample->native_origin_id};
      }
    }
    probe.changed = local.solve(universe, probe.slice, checkpoint);
    step.reached_ut = local.world.snapshot().origin.epoch;
  };
  try {
    for (auto &entry : step.neighborhoods) {
      if (can_shorten(entry)) run(*entry.first, entry.second, true);
    }
    // A shorter horizon can produce a finer cast. Replay each overshooting
    // world from its original snapshot until all reach the same UT.
    for (;;) {
      const auto limit = step.reached_ut;
      for (auto &[local, original] : step.neighborhoods) {
        const auto probe = probes.find(local);
        if (probe == probes.end() || local->world.snapshot().origin.epoch == step.reached_ut)
          continue;
        local->world.restore(probe->second.saved);
        run(*local, original, true);
      }
      if (step.reached_ut == limit) break;
    }
    if (step.reached_ut < end_ut) {
      if (auto blocked = prepare_prefix(step.reached_ut)) {
        restore();
        return blocked;
      }
    }
    for (auto &entry : step.neighborhoods) {
      if (!can_shorten(entry)) run(*entry.first, entry.second, false);
    }
  } catch (...) {
    restore();
    throw;
  }
  for (auto &[local, prepared] : step.neighborhoods) {
    auto &probe = probes.at(local);
    prepared = std::move(probe.slice);
    step.changed.merge(probe.changed);
  }
  return {};
}

std::optional<BlockedTick> PhysicsManager::reconsider_checkpoint(
    Universe &universe,
    const std::set<CraftId> &changed,
    double end_ut,
    std::vector<TickFact> &facts
) {
  std::vector<Pair> links;
  if (auto blocked = rebound_links(universe, changed, end_ut, links, facts)) return blocked;
  if (links.empty()) return {};
  Step membership;
  auto blocked = prepare(universe, membership, universe.ut_sec(), true, {}, {}, links, true);
  if (!blocked)
    facts.insert(
        facts.end(), membership.surface_grouping.begin(), membership.surface_grouping.end()
    );
  return blocked;
}

void PhysicsManager::synchronize_committed_masses(
    Universe &universe, Step &step, const std::set<CraftId> &settled
) {
  std::vector<double> masses;
  for (const auto id : settled) {
    auto *local = find(id);
    if (!local) continue;
    auto &entry = universe.craft_.at(id);
    auto &registered = *entry.craft;
    masses.clear();
    for (const auto &part : registered.parts())
      masses.push_back(registered.resources().part_mass_kg(part));
    if (!local->world.synchronize_part_masses(id, masses)) continue;

    const auto &frame = local->world.snapshot();
    const auto assembly = local->world.assembly_motion(id);
    const auto motion = SolvedLocalMotion{
        frame.from_local(universe.origins_, assembly.center_of_mass, frame.origin.origin_id),
        assembly.angular_momentum_kg_m2_per_s,
    };
    const auto pending = std::ranges::find_if(step.neighborhoods, [&](const auto &item) {
      return item.first == local;
    });
    if (pending != step.neighborhoods.end()) {
      auto &outcome = pending->second.outcomes.at(id);
      if (outcome.motion) outcome.motion = motion;
    } else if (universe.craft_.at(id).solver_owns_motion()) {
      // A blocked solve already finished the frame at its common checkpoint.
      auto &attitude = registered.newtonian();
      attitude.set_solved_attitude(
          attitude.angle_rad(),
          attitude.angular_velocity_rad_per_s(),
          motion.angular_momentum_kg_m2_per_s
      );
      registered.install_orbit_seed(motion.center_of_mass);
    }
  }
}

void PhysicsManager::finish(
    Universe &universe, Step &step, double next_ut_sec, std::vector<TickFact> &facts
) {
  for (auto &[local, prepared] : step.neighborhoods) {
    const auto *comoving = std::get_if<ComovingFrame::PreparedStep>(&prepared.frame_step->step);
    if (comoving && comoving->used_numerical_fallback())
      facts.emplace_back(NumericalFallback{local->anchor_id, next_ut_sec, true});
    local->finish(universe, prepared, next_ut_sec);
  }
  for (auto &[local, prepared] : step.neighborhoods) {
    publish_collisions(universe, prepared, facts);
    const auto stats = local->world.contact_refinement_stats();
    if (stats.inconclusive_casts || stats.invalid_motion_queries || stats.budget_enlargements ||
        stats.unresolved_advances || stats.unidentified_terrain_contacts)
      facts.emplace_back(
          ContactRefinementDiagnostic{
              local->anchor_id, next_ut_sec, stats, local->world.terrain_body()
          }
      );
  }
  // Known limitation (audit c2aa72c, finding 8). A long remainder can
  // expire the instant episode before a later ordinary handoff. Episode
  // identity and expiry changes are deferred.
  std::erase_if(collision_episodes_, [&](const auto &entry) {
    return next_ut_sec - entry.second.last_contact_ut_sec > CONTACT_EPISODE_RELEASE_SEC;
  });
}

void PhysicsManager::publish_collisions(
    Universe &universe, NeighborhoodStep &step, std::vector<TickFact> &facts
) {
  for (auto &sample : step.contacts) {
    for (auto &contact : sample.terrain) {
      if (!contact.first_impact) continue;
      const auto id = contact.part.craft;
      auto &entry = universe.craft_.at(id);
      contact.airborne_sec = entry.last_airtime_reset_ut_sec
                                 ? std::max(0.0, contact.ut_sec - *entry.last_airtime_reset_ut_sec)
                                 : std::numeric_limits<double>::infinity();
      entry.last_airtime_reset_ut_sec = contact.ut_sec;
      const auto *session = universe.control(universe.session_for_craft(id));
      contact.controlled_at_impact = session && session->attached();
      auto &pending = entry.pending_touchdown;
      if (!pending || pending->terrain.body != contact.terrain.body ||
          contact.airborne_sec > physics::TOUCHDOWN_SEQUENCE_GAP_SEC) {
        pending = contact;
      } else if (contact.incoming_m_per_s.length() >= physics::CRASH_SPEED_METERS_PER_SEC) {
        pending->incoming_m_per_s = contact.incoming_m_per_s;
      }
      facts.emplace_back(std::move(contact));
    }
    for (const auto &contact : sample.terrain) {
      if (!contact.sustained_support) continue;
      auto &pending = universe.craft_.at(contact.part.craft).pending_touchdown;
      if (!pending || pending->terrain.body != contact.terrain.body) continue;
      if (pending->incoming_m_per_s.length() < physics::CRASH_SPEED_METERS_PER_SEC) {
        auto touchdown = contact;
        touchdown.ut_sec = sample.end_ut_sec;
        touchdown.first_impact = false;
        touchdown.airborne_sec = pending->airborne_sec;
        touchdown.controlled_at_impact = pending->controlled_at_impact;
        facts.emplace_back(std::move(touchdown));
      }
      pending.reset();
    }
    for (const auto id : sample.supported_craft) {
      auto &entry = universe.craft_.at(id);
      entry.last_airtime_reset_ut_sec = sample.end_ut_sec;
      entry.pending_touchdown.reset();
    }
    for (auto &impulse : sample.impulses) {
      const Pair pair{impulse.first.craft, impulse.second.craft};
      auto episode = collision_episodes_.find(pair);
      if (episode == collision_episodes_.end() ||
          impulse.ut_sec - episode->second.last_contact_ut_sec > CONTACT_EPISODE_RELEASE_SEC) {
        impulse.contact_phase = ContactPhase::first_impact;
        episode =
            collision_episodes_
                .insert_or_assign(
                    pair,
                    CollisionEpisode{
                        static_cast<CollisionEpisodeId>(next_collision_episode_++), impulse.ut_sec
                    }
                )
                .first;
      }
      impulse.episode = episode->second.id;
      episode->second.last_contact_ut_sec = sample.end_ut_sec;
      facts.emplace_back(std::move(impulse));
    }
    for (const auto &pair : sample.nearby) {
      const auto episode = collision_episodes_.find(pair);
      if (episode == collision_episodes_.end()) continue;
      if (sample.start_ut_sec - episode->second.last_contact_ut_sec > CONTACT_EPISODE_RELEASE_SEC)
        collision_episodes_.erase(episode);
      else episode->second.last_contact_ut_sec = sample.end_ut_sec;
    }
  }
}

bool PhysicsManager::instant_suppressed(const Pair &pair) const {
  // Known limitation (audit c2aa72c, findings 8 and 11). Suppression can
  // outlive eligibility for instant resolution. Changing suppression and its
  // handoff to ordinary contact is deferred.
  const auto plan = instant_plans_.find(pair);
  return plan != instant_plans_.end() && plan->second.kind != InstantPlan::Kind::ordinary_handoff;
}

bool PhysicsManager::instant_participant(CraftId id, double now_ut_sec) const {
  return std::ranges::any_of(instant_plans_, [&](const auto &entry) {
    return entry.second.kind != InstantPlan::Kind::resolved &&
           entry.second.kind != InstantPlan::Kind::ordinary_handoff &&
           entry.second.contact_ut_sec >= now_ut_sec &&
           (entry.first.first == id || entry.first.second == id);
  });
}

orbit::StateVectors PhysicsManager::instant_trajectory_state(
    Universe &universe,
    CraftId id,
    double at,
    orbit::OriginId origin_id,
    double *angle_rad,
    double *spin_rad_per_s
) {
  auto &entry = universe.craft_.at(id);
  if (entry.landed) {
    const auto frame = universe.landed_frame(*entry.landed, at);
    return frame.from_local(universe.origins_, {}, origin_id).state;
  }
  auto &craft = *entry.craft;
  const auto &patches = craft.predict_patches(universe.ut_sec(), at).segments;
  const auto prediction = universe.predict_atmosphere(id, patches, at);
  auto sample = patches.sample_at(at, universe.origins_);
  if (!prediction->passage.empty()) {
    const auto &last = prediction->passage.back();
    sample = last.epoch == at ? std::optional{orbit::ForecastSample{last.origin_id, last.state}}
                              : prediction->outgoing.sample_at(at, universe.origins_);
    if (angle_rad)
      *angle_rad = prediction->end_angle_rad + prediction->end_spin_rad_per_s * (at - last.epoch);
    if (spin_rad_per_s) *spin_rad_per_s = prediction->end_spin_rad_per_s;
  } else if (prediction->status != AtmosphericPredictionStatus::no_passage) {
    sample = prediction->incoming.sample_at(at, universe.origins_);
  }
  if (!sample) throw std::domain_error("Rapid-pass forecast does not reach the sample epoch");
  auto state = sample->state;
  if (sample->native_origin_id != origin_id) {
    const auto shift = universe.origins_.offset(sample->native_origin_id, origin_id, at);
    state.position += shift.position;
    state.velocity += shift.velocity;
  }
  return state;
}

physics::InstantCraftState PhysicsManager::instant_state(
    Universe &universe, CraftId id, double approach_ut_sec, orbit::OriginId origin_id
) {
  auto &entry = universe.craft_.at(id);
  auto &craft = *entry.craft;
  const auto mass = craft.mass_properties();
  const auto landed_frame =
      entry.landed ? std::optional{universe.landed_frame(*entry.landed, approach_ut_sec)}
                   : std::nullopt;
  double spin =
      landed_frame ? landed_frame->angular_velocity_rad_per_s
      : mass.moment_of_inertia_kg_m2 > 0
          ? craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
          : 0;
  double angle = landed_frame
                     ? landed_frame->orientation_rad
                     : craft.newtonian().angle_rad() + spin * (approach_ut_sec - universe.ut_sec());
  const auto state =
      instant_trajectory_state(universe, id, approach_ut_sec, origin_id, &angle, &spin);
  physics::InstantCraftState result;
  result.center_meters = state.position;
  result.velocity_m_per_s = state.velocity;
  result.spin_rad_per_s = spin;
  result.mass_kg = mass.total_mass_kg;
  result.inertia_kg_m2 = mass.moment_of_inertia_kg_m2;
  result.interaction_radius_meters = interaction_radius(universe, id).value_or(0);

  const auto parts = craft.parts();
  result.parts.reserve(parts.size());
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const auto &colliders = entry.colliders.empty() ? parts[i].colliders : entry.colliders[i];
    const auto pose =
        entry.landed && !entry.landed->part_poses.empty()
            ? entry.landed->part_poses[i]
            : CoordPose{parts[i].position_meters - mass.center_of_mass_meters, parts[i].angle_rad};
    result.parts.push_back(
        {parts[i].part_id(),
         pose.position_meters.rotate(angle),
         angle + pose.angle_rad,
         colliders.polygons}
    );
  }
  return result;
}

bool PhysicsManager::InstantPlanInput::changed_from(
    const InstantPlanInput &previous, double elapsed
) const {
  const auto inertia = previous.mass.moment_of_inertia_kg_m2;
  const auto spin = inertia > 0 ? previous.angular_momentum / inertia : 0;
  return seed_revision != previous.seed_revision ||
         std::abs(angular_momentum - previous.angular_momentum) > 1e-9 ||
         std::abs(mass.total_mass_kg - previous.mass.total_mass_kg) > 1e-9 ||
         mass.center_of_mass_meters != previous.mass.center_of_mass_meters ||
         mass.moment_of_inertia_kg_m2 != inertia ||
         std::abs(shortest_angle_delta(angle_rad, previous.angle_rad + spin * elapsed)) > 1e-9 ||
         geometry != previous.geometry || actuation != previous.actuation;
}

void PhysicsManager::scan_instant_encounters(
    Universe &universe, double horizon_ut_sec, std::vector<TickFact> *facts
) {
  if (!settings_.enabled) return;
  const double now = universe.ut_sec();
  const auto report_skip = [&](CraftId craft, std::optional<CraftId> peer = {}) {
    if (!facts) return;
    const bool reported = std::ranges::any_of(*facts, [&](const TickFact &fact) {
      const auto *diagnostic = std::get_if<InstantScanDiagnostic>(&fact);
      return diagnostic && diagnostic->ut_sec == now && diagnostic->craft == craft &&
             diagnostic->peer == peer;
    });
    if (!reported) facts->emplace_back(InstantScanDiagnostic{craft, peer, now});
  };
  std::erase_if(instant_plans_, [&](const auto &entry) {
    return universe.craft_is_frozen(entry.first.first) ||
           universe.craft_is_frozen(entry.first.second);
  });
  struct Candidate {
    CraftId id;
    std::size_t index;
    double radius;
    orbit::StateVectors state;
    InstantPlanInput input;
  };
  std::vector<Candidate> candidates;
  double max_radius = 0;
  const auto order = universe.craft_order();
  for (std::size_t i = 0; i < order.size(); ++i) {
    const auto id = order[i];
    if (universe.craft_is_frozen(id)) continue;
    std::optional<double> radius;
    std::optional<LiveOrbitSample> sample;
    try {
      radius = interaction_radius(universe, id);
      if (!radius) continue;
      sample = universe.sample_live_craft(id, universe.root_origin_id_);
    } catch (const std::domain_error &) {
    } catch (const std::runtime_error &) {
    } catch (const std::invalid_argument &) {}
    if (!sample) {
      report_skip(id);
      continue;
    }
    const auto &craft = universe.craft(id);
    const auto &control = craft.control();
    const auto &motion = craft.newtonian();
    std::size_t actuation = 0;
    combine_hash(actuation, rails_only_);
    combine_hash(actuation, controlled(universe, id));
    combine_hash(actuation, control.throttle());
    combine_hash(actuation, control.steering());
    combine_hash(actuation, control.manual_steering());
    for (const auto &part : craft.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        combine_hash(actuation, plugin->id());
        combine_hash(actuation, plugin->enabled());
        if (const auto *command =
                dynamic_cast<const craft::plugin::CommandPlugin *>(plugin.get())) {
          combine_hash(actuation, command->auto_steer_enabled());
          combine_hash(actuation, command->auto_steer_mode());
          combine_hash(actuation, command->auto_steer_target_rad());
        }
      }
    }
    for (const auto &load : motion.pending_part_loads()) {
      combine_hash(actuation, load.part_index);
      combine_hash(actuation, load.point_in_part_meters.x);
      combine_hash(actuation, load.point_in_part_meters.y);
      combine_hash(actuation, load.force_in_part_newtons.x);
      combine_hash(actuation, load.force_in_part_newtons.y);
      combine_hash(actuation, load.torque_newton_meters);
    }
    candidates.push_back(
        {id,
         i,
         *radius,
         sample->state,
         {craft.seed_revision(),
          motion.angle_rad(),
          motion.angular_momentum_kg_m2_per_s(),
          craft.mass_properties(),
          radius_cache_.at(id).geometry,
          actuation}}
    );
    max_radius = std::max(max_radius, *radius);
  }
  if (candidates.size() < 2) return;
  const double envelope_end = std::max(horizon_ut_sec, now + ADMISSION_LEAD_SEC) +
                              2 * max_radius / physics::INSTANT_FULL_SPEED_M_PER_S;
  const auto &envelope = prepare_envelope_row(universe, envelope_end);

  for (std::size_t a = 0; a < candidates.size(); ++a) {
    for (std::size_t b = a + 1; b < candidates.size(); ++b) {
      const auto &first = candidates[a];
      const auto &second = candidates[b];
      if (universe.landed_state(first.id) && universe.landed_state(second.id)) continue;
      const Pair pair{first.id, second.id};
      const double combined = first.radius + second.radius;
      const double distance = (second.state.position - first.state.position).length();
      auto plan = instant_plans_.find(pair);
      bool diagnostic_published = false;
      if (plan != instant_plans_.end()) {
        auto &existing = plan->second;
        const bool passed =
            now > existing.approach_ut_sec && distance > combined + BASELINE_MARGIN_METERS;
        // A plan is only valid for the trajectories and dynamics it was
        // cast from. A third-craft impulse, a burn, or a spin change
        // invalidates clear and unsafe plans as well as impact plans;
        // otherwise a stale clear plan can certify a pass that now hits.
        const double elapsed = now - existing.cast_ut_sec;
        const bool stale = first.input.changed_from(existing.inputs[0], elapsed) ||
                           second.input.changed_from(existing.inputs[1], elapsed);
        if (passed && existing.kind != InstantPlan::Kind::impact) {
          instant_plans_.erase(plan);
          plan = instant_plans_.end();
        } else if (
            existing.kind == InstantPlan::Kind::resolved &&
            distance <= combined + BASELINE_MARGIN_METERS &&
            (second.state.velocity - first.state.velocity).dot(existing.contact.normal) < 0
        ) {
          // Sustained contact that does not separate hands off to ordinary
          // compound/detailed handling with the episode preserved.
          existing.kind = InstantPlan::Kind::ordinary_handoff;
          continue;
        } else if (
            stale && existing.kind != InstantPlan::Kind::resolved &&
            existing.kind != InstantPlan::Kind::ordinary_handoff
        ) {
          // A diagnostic already published for this pass stays published
          // while the pass window is still open, even if replanning shifts
          // the forecast approach epoch.
          diagnostic_published =
              existing.diagnostic_published &&
              now <= existing.approach_ut_sec +
                         combined / std::max(existing.relative_speed_m_per_s, 1.0);
          instant_plans_.erase(plan);
          plan = instant_plans_.end();
        } else if (existing.kind != InstantPlan::Kind::impact || existing.diagnostic_published) {
          // Known limitation (audit c2aa72c, finding 11). A retained plan
          // bypasses the envelope, speed, forecast and touching checks below.
          // Revalidating suppression here is deferred.
          continue;
        } else if (existing.contact_ut_sec > now) {
          continue;
        }
      }
      if (clearly_separated(
              envelope[first.index], envelope[second.index], combined + BASELINE_MARGIN_METERS
          )) {
        if (plan != instant_plans_.end()) instant_plans_.erase(plan);
        continue;
      }
      double relative_speed = (second.state.velocity - first.state.velocity).length();
      constexpr double threshold = physics::INSTANT_FULL_SPEED_M_PER_S;
      const auto *resident = find(first.id);
      const bool touching = resident && resident == find(second.id) &&
                            resident->world.has_touching_contacts(first.id, second.id);
      const auto cast_at = [&](double at, bool start_at_sample) {
        try {
          const auto origin = universe.craft_.at(first.id).published_seed.origin_id;
          return physics::cast_instant_contact(
              instant_state(universe, first.id, at, origin),
              instant_state(universe, second.id, at, origin),
              start_at_sample
          );
        } catch (const std::domain_error &) {
        } catch (const std::runtime_error &) {
        } catch (const std::invalid_argument &) {}
        return physics::InstantCast{physics::InstantCastState::inconclusive, {}};
      };
      const auto current_contact = [&]() -> std::optional<physics::InstantCast> {
        auto cast = cast_at(now, true);
        if (cast.state == physics::InstantCastState::ordinary_contact ||
            (cast.state == physics::InstantCastState::hit && cast.contact.at_window_start))
          return cast;
        return {};
      };

      double approach = now;
      double cast_epoch = now;
      auto cast = touching && relative_speed >= threshold ? current_contact() : std::nullopt;
      if (!cast) {
        const double forecast_end =
            std::max(horizon_ut_sec, now + ADMISSION_LEAD_SEC + combined / threshold);
        std::optional<CraftInteraction> forecast;
        try {
          auto prediction =
              universe.predict_craft_interaction(first.id, second.id, combined, forecast_end);
          // the incoming speed can cross the threshold before the
          // interaction radius is entered, even with unchanged orbit seeds.
          const auto entry = first_entry(universe, first.id, second.id, combined, prediction);
          if (entry && *entry > now) {
            const auto origin = universe.craft_.at(first.id).published_seed.origin_id;
            relative_speed =
                (instant_trajectory_state(universe, second.id, *entry, origin).velocity -
                 instant_trajectory_state(universe, first.id, *entry, origin).velocity)
                    .length();
          }
          forecast = std::move(prediction);
        } catch (const std::domain_error &) {
        } catch (const std::runtime_error &) {
        } catch (const std::invalid_argument &) {}
        if (!forecast) {
          report_skip(first.id, second.id);
          continue;
        }
        if (!forecast->encounter) {
          if (!forecast->complete) report_skip(first.id, second.id);
          // An incomplete forecast stays a correctness block for ordinary
          // admission; it never certifies this pair clear of a rapid pass.
          if (forecast->complete && plan != instant_plans_.end()) instant_plans_.erase(plan);
          continue;
        }
        approach = forecast->encounter->ut_sec;
        if (approach > forecast_end) continue;
        if (plan != instant_plans_.end() &&
            std::abs(approach - plan->second.approach_ut_sec) < 0.001)
          continue;
        if (relative_speed < threshold) {
          if (plan != instant_plans_.end()) instant_plans_.erase(plan);
          continue;
        }
        if (!touching && approach <= now) cast = current_contact();
        if (!cast) {
          cast = cast_at(approach, false);
          cast_epoch = approach;
        }
      }
      InstantPlan next;
      next.approach_ut_sec = approach;
      next.contact_ut_sec = approach;
      next.relative_speed_m_per_s = relative_speed;
      next.cast_ut_sec = now;
      next.inputs = {first.input, second.input};
      // Replanning the same approach after a state change must not publish
      // a second diagnostic for the same pass.
      // Known limitation (audit c2aa72c, finding 11). A later replan beyond
      // the suppression window can report the diagnostic again.
      next.diagnostic_published = diagnostic_published;
      switch (cast->state) {
      case physics::InstantCastState::hit: {
        const double contact_ut = cast_epoch + cast->contact.offset_sec;
        next.contact_ut_sec = std::max(now, contact_ut);
        if (contact_ut < now - 1e-9 && approach <= now && !cast->contact.at_window_start) {
          // First contact is already in the past at scan time, the
          // centers are no longer closing, and the pair was not
          // overlapping at the cast window start; the response epoch
          // cannot be localized from committed state. A pair still
          // closing while overlapping resolves at once instead.
          next.kind = InstantPlan::Kind::unsafe_pass;
          next.reason = InstantDiagnosticReason::inconclusive_localization;
          next.contact_ut_sec = now;
        } else {
          next.kind = InstantPlan::Kind::impact;
        }
        next.contact = std::move(cast->contact);
        break;
      }
      case physics::InstantCastState::inconclusive:
        next.kind = InstantPlan::Kind::unsafe_pass;
        next.reason = InstantDiagnosticReason::inconclusive_localization;
        break;
      case physics::InstantCastState::ordinary_contact:
        next.kind = InstantPlan::Kind::ordinary_handoff;
        break;
      case physics::InstantCastState::clear: next.kind = InstantPlan::Kind::clear_pass; break;
      }
      instant_plans_.insert_or_assign(pair, std::move(next));
    }
  }
}

std::vector<PhysicsManager::InstantEvent> PhysicsManager::next_instant_events(
    Universe &universe, double end_ut_sec, std::vector<TickFact> &facts
) {
  scan_instant_encounters(universe, end_ut_sec, &facts);
  std::vector<InstantEvent> earliest;
  for (const auto &[pair, plan] : instant_plans_) {
    if (!plan.pending_event() || plan.contact_ut_sec > end_ut_sec) continue;
    const double ut = std::max(universe.ut_sec(), plan.contact_ut_sec);
    if (!earliest.empty() && ut > earliest.front().ut_sec) continue;
    if (!earliest.empty() && ut < earliest.front().ut_sec) earliest.clear();
    earliest.push_back({pair, ut});
  }
  return earliest;
}

bool PhysicsManager::split_instant_pair(Universe &universe, const Pair &pair) {
  auto *local = find(pair.first);
  if (!local || local != find(pair.second)) return true;
  if (local->world.has_touching_contacts(pair.first, pair.second)) return true;
  CraftId mover = pair.second;
  if (controlled(universe, pair.second) && !controlled(universe, pair.first)) mover = pair.first;
  const auto &member = local->members.at(mover);
  if (!controlled(universe, mover) && member.managed &&
      member.policy == LocalPhysicsPolicy::event_driven) {
    handoff_to_rails(universe, mover);
    release_craft(universe, mover);
    return true;
  }
  if (physics::PhysicsNeighborhood::at_world_capacity()) return false;
  active_.reserve(active_.size() + 1);
  auto separated =
      std::make_unique<Active>(*local, universe.origins_, local->world.representation());
  separated->anchor_id = mover;
  copy_assembly(universe, mover, local->world, separated->world);
  auto node = local->members.extract(mover);
  local->world.remove_craft(mover);
  node.mapped().shadow_quiet_interrupted = true;
  separated->members.insert(std::move(node));
  active_.push_back(std::move(separated));
  if (local->anchor_id == mover) choose_anchor(universe, *local);
  return true;
}

bool PhysicsManager::resolve_instant_event(
    Universe &universe, const InstantEvent &event, std::vector<TickFact> &facts
) {
  const auto found = instant_plans_.find(event.pair);
  if (found == instant_plans_.end()) return false;
  auto &plan = found->second;
  const double now = universe.ut_sec();
  std::optional<bool> split_result;
  const auto split_authority = [&] {
    if (!split_result) {
      facts.reserve(facts.size() + 1);
      split_result = split_instant_pair(universe, event.pair);
    }
    return *split_result;
  };
  // Known limitation (audit c2aa72c, finding 10 and spec finding 7).
  // Stored unsafe plans, inconclusive recasts and rejected impulses,
  // including an unreachable separation floor, reach this path. The pair
  // remains suppressed and receives no impulse. split_instant_pair can
  // change shared authority or release an uncontrolled event-driven mover
  // to rails. Whether to retain those side effects is deferred.
  const auto publish_diagnostic = [&](InstantDiagnosticReason reason) {
    const bool capacity_blocked = !split_authority();
    facts.emplace_back(
        InstantCollisionDiagnostic{
            event.pair.first,
            event.pair.second,
            now,
            reason,
            plan.relative_speed_m_per_s,
            capacity_blocked
        }
    );
    plan.kind = InstantPlan::Kind::unsafe_pass;
    plan.reason = reason;
    plan.diagnostic_published = true;
    plan.contact_ut_sec = now;
  };
  if (plan.kind == InstantPlan::Kind::unsafe_pass) {
    if (!plan.diagnostic_published) publish_diagnostic(plan.reason);
    return false;
  }
  if (plan.kind != InstantPlan::Kind::impact) return false;
  // Revalidate at the resolve epoch after any changes during the prefix.
  // Known limitation (audit spec finding 2). This recast starts at the
  // committed epoch and does not recheck the rapid-pass threshold. A hit
  // later in the recast window can be applied at the current epoch.
  // Resolve-epoch eligibility and timing changes are deferred.
  if (universe.craft_is_frozen(event.pair.first) || universe.craft_is_frozen(event.pair.second)) {
    publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
    return false;
  }
  try {
    const auto origin = universe.craft_.at(event.pair.first).published_seed.origin_id;
    const auto cast = physics::cast_instant_contact(
        instant_state(universe, event.pair.first, now, origin),
        instant_state(universe, event.pair.second, now, origin),
        true
    );
    if (cast.state == physics::InstantCastState::ordinary_contact) {
      plan.kind = InstantPlan::Kind::ordinary_handoff;
      return false;
    }
    if (cast.state == physics::InstantCastState::clear) {
      plan.kind = InstantPlan::Kind::clear_pass;
      plan.approach_ut_sec = now;
      plan.contact_ut_sec = now;
      return false;
    }
    if (cast.state == physics::InstantCastState::inconclusive) {
      publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
      return false;
    }
    plan.contact = cast.contact;
  } catch (const std::domain_error &) {
    publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
    return false;
  } catch (const std::runtime_error &) {
    publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
    return false;
  } catch (const std::invalid_argument &) {
    publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
    return false;
  }

  const auto origin = universe.craft_.at(event.pair.first).published_seed.origin_id;
  const auto state_of = [&](CraftId id) {
    const auto &craft = universe.craft(id);
    const auto mass = craft.mass_properties();
    physics::InstantCraftState state;
    state.velocity_m_per_s = universe.sample_live_craft(id, origin)->state.velocity;
    state.spin_rad_per_s =
        mass.moment_of_inertia_kg_m2 > 0
            ? craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
            : 0;
    state.mass_kg = mass.total_mass_kg;
    state.inertia_kg_m2 = mass.moment_of_inertia_kg_m2;
    return state;
  };
  const auto first_state = state_of(event.pair.first);
  const auto second_state = state_of(event.pair.second);
  const auto impulse = physics::instant_impulse(first_state, second_state, plan.contact);
  if (impulse.status == physics::InstantImpulseStatus::unreachable_separation) {
    publish_diagnostic(InstantDiagnosticReason::unreachable_separation);
    return false;
  }
  if (impulse.status == physics::InstantImpulseStatus::invalid) {
    publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
    return false;
  }
  if (impulse.status == physics::InstantImpulseStatus::separating) {
    // The pass no longer closes at the localized contact; ordinary
    // eligibility resumes once the pair clears.
    plan.kind = InstantPlan::Kind::clear_pass;
    plan.approach_ut_sec = now;
    plan.contact_ut_sec = now;
    return false;
  }
  for (const auto id : {event.pair.first, event.pair.second}) {
    if (wake_landed(universe, id, LandedWakeReason::encounter)) continue;
    publish_diagnostic(InstantDiagnosticReason::world_capacity);
    return false;
  }
  // Only a committed, still-closing pass can change authority here. In
  // particular, a blocked prefix or a clear recast leaves its contacts in place.
  if (!split_authority()) {
    publish_diagnostic(InstantDiagnosticReason::world_capacity);
    return false;
  }
  struct Application {
    CraftId id;
    Vec2d delta_velocity;
    double delta_spin;
    double angular_impulse;
  };
  const std::array<Application, 2> applications{{
      {event.pair.first,
       impulse.first_delta_velocity_m_per_s,
       impulse.first_delta_spin_rad_per_s,
       impulse.first_angular_impulse_kg_m2_per_s},
      {event.pair.second,
       impulse.second_delta_velocity_m_per_s,
       impulse.second_delta_spin_rad_per_s,
       impulse.second_angular_impulse_kg_m2_per_s},
  }};
  // Prepare both outcomes before mutating either craft: sampling, seed
  // conversion, and attitude reads can all fail, and a failure partway
  // through applying one side would break momentum conservation silently.
  struct Prepared {
    Universe::CraftEntry *entry;
    Active *local;
    Member *member;
    std::optional<physics::PhysicsNeighborhood::RigidIncrement> increment;
    CollisionRepresentation representation;
    orbit::OrbitState seed;
    double angle_rad;
    double spin;
    double momentum;
  };
  std::array<std::optional<Prepared>, 2> prepared;
  for (std::size_t i = 0; i < applications.size(); ++i) {
    const auto &application = applications[i];
    auto &entry = universe.craft_.at(application.id);
    auto &craft = *entry.craft;
    const double momentum =
        craft.newtonian().angular_momentum_kg_m2_per_s() + application.angular_impulse;
    const double inertia = craft.mass_properties().moment_of_inertia_kg_m2;
    const double spin = inertia > 0 ? momentum / inertia : 0;
    if (!is_finite(application.delta_velocity) || !std::isfinite(application.delta_spin) ||
        !std::isfinite(momentum) || !std::isfinite(spin)) {
      publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
      return false;
    }
    if (auto *local = find(application.id)) {
      if (!local->members.contains(application.id) || craft.parts().empty()) {
        publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
        return false;
      }
      const auto motion = local->world.assembly_motion(application.id);
      auto seed = local->world.snapshot().from_local(
          universe.origins_, motion.center_of_mass, local->world.snapshot().origin.origin_id
      );
      seed.state.velocity += application.delta_velocity;
      const auto parts = craft.parts();
      const auto command_part = std::ranges::find_if(parts, [](const craft::Part &part) {
        return part.get_plugin<craft::plugin::CommandPlugin>() != nullptr;
      });
      const auto heading_index = command_part == parts.end() ? 0 : command_part - parts.begin();
      const auto heading = local->world.part_state(application.id, heading_index);
      if (!is_finite(seed.state.position) || !is_finite(seed.state.velocity) ||
          !std::isfinite(heading.pose.angle_rad)) {
        publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
        return false;
      }
      auto increment = local->world.prepare_rigid_increment(
          application.id,
          application.delta_velocity.rotate(-local->world.snapshot().orientation_rad),
          application.delta_spin
      );
      if (!increment) {
        publish_diagnostic(InstantDiagnosticReason::velocity_cap);
        return false;
      }
      prepared[i].emplace(
          Prepared{
              &entry,
              local,
              &local->members.at(application.id),
              std::move(increment),
              local->world.representation(),
              seed,
              heading.pose.angle_rad + local->world.snapshot().orientation_rad -
                  parts[heading_index].angle_rad,
              spin,
              momentum,
          }
      );
    } else {
      const auto sample = universe.sample_live_craft(application.id).value();
      auto state = sample.state;
      state.velocity += application.delta_velocity;
      if (!is_finite(state.position) || !is_finite(state.velocity) ||
          !std::isfinite(craft.newtonian().angle_rad())) {
        publish_diagnostic(InstantDiagnosticReason::inconclusive_localization);
        return false;
      }
      prepared[i].emplace(
          Prepared{
              &entry,
              nullptr,
              nullptr,
              {},
              CollisionRepresentation::rails,
              orbit::OrbitState{now, state, sample.output_origin_id},
              craft.newtonian().angle_rad(),
              spin,
              momentum,
          }
      );
    }
  }
  PartCollision fact;
  fact.ut_sec = now;
  fact.first = {event.pair.first, plan.contact.first_part};
  fact.second = {event.pair.second, plan.contact.second_part};
  fact.frame = CoordFrameSnapshot{prepared[0]->seed};
  fact.point_meters = plan.contact.point_from_first_meters;
  const Vec2d resultant = impulse.second_delta_velocity_m_per_s * second_state.mass_kg;
  fact.normal = resultant.length() > 0.5 * impulse.normal_impulse_newton_sec
                    ? resultant / impulse.normal_impulse_newton_sec
                    : plan.contact.normal;
  fact.incoming_normal_m_per_s = impulse.incoming_normal_m_per_s;
  fact.incoming_tangential_m_per_s = impulse.incoming_tangential_m_per_s;
  fact.normal_impulse_newton_sec = impulse.normal_impulse_newton_sec;
  fact.tangential_impulse_newton_sec = 0;
  fact.first_angular_impulse_kg_m2_per_s = impulse.first_angular_impulse_kg_m2_per_s;
  fact.second_angular_impulse_kg_m2_per_s = impulse.second_angular_impulse_kg_m2_per_s;
  fact.severity_joules = impulse.severity_joules;
  fact.first_representation = prepared[0]->representation;
  fact.second_representation = prepared[1]->representation;
  fact.response = CollisionResponse::instant;
  fact.approximate_frame = true;
  auto reported = reported_physics_.try_emplace(event.pair, false);
  auto episode = collision_episodes_.find(event.pair);
  if (episode == collision_episodes_.end() ||
      now - episode->second.last_contact_ut_sec > CONTACT_EPISODE_RELEASE_SEC) {
    fact.contact_phase = ContactPhase::first_impact;
    try {
      episode =
          collision_episodes_
              .insert_or_assign(
                  event.pair,
                  CollisionEpisode{static_cast<CollisionEpisodeId>(next_collision_episode_), now}
              )
              .first;
    } catch (...) {
      if (reported.second) reported_physics_.erase(reported.first);
      throw;
    }
    ++next_collision_episode_;
  } else {
    fact.contact_phase = ContactPhase::continued;
  }
  // The prepared body velocities, seeds, episode and fact commit without allocation.
  for (auto &item : prepared) {
    auto &outcome = *item;
    auto &entry = *outcome.entry;
    auto &craft = *entry.craft;
    if (outcome.increment) {
      outcome.local->world.apply_rigid_increment(std::move(*outcome.increment));
      assign_solver_authority(entry, *outcome.local);
      outcome.member->quiet_since_ut.reset();
      outcome.member->shadow_quiet_interrupted = true;
    }
    craft.newtonian().set_solved_attitude(outcome.angle_rad, outcome.spin, outcome.momentum);
    craft.install_orbit_seed(outcome.seed);
    entry.published_seed = craft.orbit_state();
    entry.published_seed_revision = craft.seed_revision();
  }
  invalidate_encounter_envelopes();
  fact.episode = episode->second.id;
  episode->second.last_contact_ut_sec = now;
  facts.emplace_back(std::move(fact));
  // Ordinary admission after the pass is a handoff, not a new encounter stop.
  reported.first->second = true;
  plan.kind = InstantPlan::Kind::resolved;
  plan.contact_ut_sec = now;
  return true;
}

PhysicsManager::Subdivision PhysicsManager::subdivision(const WarpStatus &warp) const {
  const int intervals =
      warp.rails_only ? 1 : std::min(static_cast<int>(warp.warp), settings_.step_cap);
  return {intervals, warp.warp * NOMINAL_STEP_SEC / intervals};
}

std::vector<WarpLimit> PhysicsManager::warp_limits(Universe &universe, bool preview_held) {
  std::vector<WarpLimit> limits;
  for (const auto id : universe.craft_ids()) {
    const auto reasons = mandatory_reasons(universe, id, preview_held);
    const auto *local = find(id);
    if (local && std::holds_alternative<SurfaceFrame>(local->frame) &&
        (local->world.has_sustained_support(id) || local->world.has_touching_contacts(id) ||
         local->world.had_contact_impulse(id)))
      limits.push_back(
          {id, {}, CONTROLLABLE_WARP_LIMIT, CONTROLLABLE_WARP_INDEX, WarpLimitReason::contact}
      );
    // Autosteer and orbital settling can be handed off to rails.
    constexpr std::array warp_reasons{
        std::pair{MandatoryReason::actuation, WarpLimitReason::actuation},
        std::pair{MandatoryReason::pending_part_load, WarpLimitReason::pending_part_load},
        std::pair{MandatoryReason::contact, WarpLimitReason::contact},
        std::pair{MandatoryReason::atmosphere, WarpLimitReason::atmosphere},
    };
    for (const auto [reason, limit] : warp_reasons) {
      if ((reasons & reason_bit(reason)) == 0 ||
          (reason == MandatoryReason::contact && local && local->compound()))
        continue;
      limits.push_back({id, {}, CONTROLLABLE_WARP_LIMIT, CONTROLLABLE_WARP_INDEX, limit});
    }
  }
  for (const auto &boundary : boundaries(universe, universe.ut_sec())) {
    if (boundary.kind == BoundaryKind::warning ||
        (boundary.kind == BoundaryKind::physics && !pair_needs_detail(universe, boundary.pair)))
      continue;
    limits.push_back(
        {boundary.pair.first,
         boundary.pair.second,
         CONTROLLABLE_WARP_LIMIT,
         CONTROLLABLE_WARP_INDEX,
         boundary.kind == BoundaryKind::incomplete ? WarpLimitReason::incomplete_forecast
                                                   : WarpLimitReason::interaction}
    );
  }
  return limits;
}

bool PhysicsManager::controlled(const Universe &universe, CraftId id) const noexcept {
  return universe.session_for_craft(id) != ControlSessionId::invalid;
}

bool PhysicsManager::needs_detail(Universe &universe, CraftId id) const {
  if (controlled(universe, id)) return true;
  auto reasons = mandatory_reasons(universe, id, true);
  if (reasons == 0) return false;
  const auto *local = find(id);
  if (local && local->compound()) {
    reasons &= static_cast<MandatoryReasons>(
        ~(reason_bit(MandatoryReason::contact) | reason_bit(MandatoryReason::settling))
    );
  }
  return reasons != 0;
}

bool PhysicsManager::pair_needs_detail(Universe &universe, const Pair &pair) const {
  for (const auto id : {pair.first, pair.second}) {
    if (needs_detail(universe, id)) return true;
    const auto *local = find(id);
    if (local && std::ranges::any_of(local->members, [&](const auto &entry) {
          return !entry.second.managed || needs_detail(universe, entry.first);
        }))
      return true;
  }
  return false;
}

std::unique_ptr<PhysicsManager::Active> PhysicsManager::make_managed_shadow(
    Universe &universe,
    CraftId id,
    const orbit::OrbitState &center,
    std::optional<orbit::OriginId> surface_origin,
    CollisionRepresentation representation,
    bool register_geometry
) {
  std::optional<Active::Frame> frame;
  if (surface_origin) {
    auto surface_center = center;
    const auto offset = universe.origins_.offset(center.origin_id, *surface_origin, center.epoch);
    surface_center.origin_id = *surface_origin;
    surface_center.state.position += offset.position;
    surface_center.state.velocity += offset.velocity;
    const auto &name = universe.origins_.origin(*surface_origin).name;
    frame.emplace(std::in_place_type<SurfaceFrame>, universe.body(name).rotation(), surface_center);
  }
  auto local = std::make_unique<Active>(
      id,
      settings_.substeps,
      universe.origins_,
      center,
      settings_.recenter,
      representation,
      std::move(frame)
  );
  auto &entry = universe.craft_.at(id);
  auto colliders = entry.colliders.empty() ? entry.craft->part_colliders() : entry.colliders;
  local->world.add_craft(*entry.craft, center, colliders, settings_.weld);
  local->members.emplace(
      id,
      Member{.weld = settings_.weld, .policy = LocalPhysicsPolicy::event_driven, .managed = true}
  );
  if (register_geometry) entry.colliders = std::move(colliders);
  return local;
}

void PhysicsManager::ensure_members(
    Universe &universe,
    CraftId &current,
    std::span<const CraftId> excluded,
    const std::map<CraftId, orbit::OrbitState> &waking,
    std::vector<CraftId> &deferred
) {
  if (!settings_.enabled || rails_only_) return;
  std::vector<std::pair<CraftId, bool>> requests;
  for (const auto id : universe.craft_ids()) {
    if (universe.landed_state(id) || find(id) || std::ranges::find(excluded, id) != excluded.end())
      continue;
    const auto session_id = universe.session_for_craft(id);
    const auto *session = universe.control(session_id);
    bool needed = requires_physics(universe, id, true);
    if (const auto released = released_shadows_.find(id);
        released != released_shadows_.end() && session) {
      needed |= session_id != released->second.session ||
                session->attachment_revision() != released->second.attachment_revision;
      if (!needed) continue;
    }
    if (needed || session) requests.emplace_back(id, needed);
  }
  std::ranges::stable_sort(requests, std::ranges::greater{}, &std::pair<CraftId, bool>::second);
  for (const auto &[id, needed] : requests) {
    auto &entry = universe.craft_.at(id);
    const bool has_session = controlled(universe, id);
    if (!needed && physics::PhysicsNeighborhood::at_world_capacity()) {
      deferred.push_back(id);
      continue;
    }
    current = id;
    if (entry.colliders.empty() && !has_geometry(*entry.craft)) {
      if (has_session) throw std::domain_error("Controlled craft has no physics colliders");
      continue;
    }
    orbit::OrbitState center;
    if (const auto resume = waking.find(id); resume != waking.end()) {
      center = resume->second;
    } else {
      const auto sample = universe.sample_live_craft(id);
      if (!sample) throw std::domain_error("Local physics craft has no committed orbital state");
      center = {sample->ut_sec, sample->state, sample->output_origin_id};
    }
    const auto released = released_shadows_.find(id);
    const auto surface =
        released == released_shadows_.end() ? std::nullopt : released->second.surface_origin;
    active_.push_back(make_managed_shadow(universe, id, center, surface));
  }
}

void PhysicsManager::remember_released_shadow(const Universe &universe, CraftId id) {
  const auto session_id = universe.session_for_craft(id);
  const auto *session = universe.control(session_id);
  if (!session) return;
  const auto *local = find(id);
  const auto surface = local && std::holds_alternative<SurfaceFrame>(local->frame)
                           ? std::optional{local->world.snapshot().origin.origin_id}
                           : std::nullopt;
  released_shadows_.insert_or_assign(
      id, ReleasedShadow{session_id, session->attachment_revision(), surface}
  );
}

void PhysicsManager::session_expired(Universe &universe, CraftId id) {
  released_shadows_.erase(id);
  const auto *local = find(id);
  // Linked craft are left to regrouping. A quiet singleton can leave immediately at
  // committed UT, including a service boundary that does not advance the solver.
  if (!local || local->members.size() != 1 || !local->members.at(id).managed ||
      !can_return_to_rails(universe, id) || requires_physics(universe, id, false))
    return;
  const auto due = boundaries(universe, universe.ut_sec());
  if (std::ranges::any_of(due, [id](const Boundary &boundary) {
        return boundary.kind != BoundaryKind::warning &&
               (boundary.pair.first == id || boundary.pair.second == id);
      }))
    return;
  handoff_to_rails(universe, id);
  release_craft(universe, id);
}

void PhysicsManager::update_shadow_residency(Universe &universe, double elapsed_real_sec) {
  std::vector<CraftId> ready;
  for (const auto &local : active_) {
    if (local->members.size() != 1) {
      for (auto &[id, member] : local->members)
        member.shadow_quiet_real_sec = 0;
      continue;
    }
    auto &[id, member] = *local->members.begin();
    if (!member.managed) continue;
    const auto session = universe.session_for_craft(id);
    const bool interrupted = std::exchange(member.shadow_quiet_interrupted, false);
    if (interrupted || session == ControlSessionId::invalid ||
        universe.craft_.at(id).solver_owns_motion() || universe.craft_is_frozen(id) ||
        requires_physics(universe, id, true) || has_predicted_shadow_interaction(universe, id)) {
      member.shadow_quiet_real_sec = 0;
      continue;
    }
    member.shadow_quiet_real_sec += elapsed_real_sec;
    if (member.shadow_quiet_real_sec >= SHADOW_RELEASE_GRACE_REAL_SEC) ready.push_back(id);
  }
  for (const auto id : ready) {
    remember_released_shadow(universe, id);
    release_craft(universe, id);
  }
}

PhysicsManager::MandatoryReasons PhysicsManager::mandatory_reasons(
    Universe &universe, CraftId id, bool preview_held
) const {
  if (universe.craft_is_frozen(id)) return {};
  MandatoryReasons reasons{};
  const auto &craft = universe.craft(id);
  const auto &body = universe.body(craft.orbit_state().origin_id);
  if (body.atmosphere() && controlled(universe, id) && !universe.landed_state(id)) {
    try {
      if (const auto sample = universe.sample_live_craft(id)) {
        if (in_atmosphere(body, sample->state)) reasons |= reason_bit(MandatoryReason::atmosphere);
      }
    } catch (const std::exception &) {
      // trajectory preflight reports invalid motion
    }
  }
  const auto capability = craft.actuation_capability();
  auto control = craft.control();
  control.reset_steering();
  if (preview_held) {
    const auto *session = universe.control(universe.session_for_craft(id));
    // A craft with no command plugin refuses held pilot input, so previewing it here would
    // mandate a neighborhood the actual step never actuates. Only commandable craft preview.
    if (session && session->attached() && craft.has_command_plugin()) {
      const auto &input = session->held();
      if (std::isfinite(input.throttle_delta) && std::isfinite(input.steering) &&
          (!input.throttle_set || std::isfinite(*input.throttle_set))) {
        if (input.throttle_set) control.set_throttle(*input.throttle_set);
        else control.integrate_throttle(input.throttle_delta);
        control.set_steering(input.steering);
      }
    }
  }

  if ((capability.can_actuate_throttle && control.throttle() > 0.0) ||
      (capability.can_actuate_steering && control.manual_steering() != 0.0))
    reasons |= reason_bit(MandatoryReason::actuation);

  if (capability.can_actuate_steering && control.manual_steering() == 0.0) {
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
              craft.steering_step(
                  {sample->ut_sec,
                   NOMINAL_STEP_SEC,
                   sample->output_origin_id,
                   sample->state,
                   false,
                   orbit::orbital_orientation(sample->state),
                   universe.autosteer_actuation_permitted(id)}
              )
          );
        }
      }
    }
  }
  if (capability.can_actuate_steering && control.steering() != 0.0 &&
      control.manual_steering() == 0.0)
    reasons |= reason_bit(MandatoryReason::autosteer);
  if (!craft.newtonian().pending_part_loads().empty())
    reasons |= reason_bit(MandatoryReason::pending_part_load);

  const auto *local = find(id);
  if (!local) return reasons;
  if (local->world.has_touching_contacts(id, false) || local->world.had_contact_impulse(id, false))
    reasons |= reason_bit(MandatoryReason::contact);
  const auto &member = local->members.at(id);
  if (universe.craft_.at(id).solver_owns_motion() &&
      (!member.quiet_since_ut || universe.ut_sec() - *member.quiet_since_ut < RAILS_QUIET_SEC))
    reasons |= reason_bit(MandatoryReason::settling);
  return reasons;
}

void PhysicsManager::select_regime(Universe &universe, bool rails_only) {
  if (rails_only && !rails_only_ && !active_.empty()) {
    for (const auto &local : active_) {
      if (local->compound() ||
          std::ranges::all_of(local->members, [](const auto &item) { return item.second.managed; }))
        continue;
      suspended_.push_back({local->anchor_id, local->substeps, local->recenter, local->members});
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
      for (const auto &[id, member] : setup.members) {
        if (member.managed) continue;
        auto &entry = universe.craft_.at(id);
        const auto sample = universe.sample_live_craft(id).value();
        local->add(
            entry,
            {sample.ut_sec, sample.state, sample.output_origin_id},
            entry.colliders,
            member.weld,
            member.policy
        );
        if (member.policy == LocalPhysicsPolicy::manual) assign_solver_authority(entry, *local);
      }
      active_.push_back(std::move(local));
    }
    suspended_.clear();
  }
  rails_only_ = rails_only;
}

} // namespace flop::world
