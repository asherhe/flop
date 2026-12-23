#pragma once

#ifndef FLOP_ENABLE_PHYSICS_ACCESS
#error "Universe physics access is restricted to tests and the physics benchmark"
#endif

#include <algorithm>
#include <utility>

#include "flop/world/physics_manager.hpp"

namespace flop::world::test {

struct UniversePhysicsAccess {
  static const TerrainForecast &terrain_plan(
      Universe &universe, CraftId id, BodyId body, double end_ut_sec
  ) {
    const PhysicsManager::Step step;
    (void)universe.physics_manager_->forecast_ground(universe, step, end_ut_sec);
    return universe.physics_manager_->terrain_plans_.at({id, body});
  }

  static void settle_supported(Universe &universe, CraftId id) {
    auto &local = *universe.physics_manager_->find(id);
    universe.physics_manager_->assign_solver_authority(universe.craft_.at(id), local);
    universe.physics_manager_->settle_supported_craft(universe);
  }

  static bool wake_landed(Universe &universe, CraftId id) {
    return universe.physics_manager_->wake_landed(universe, id, LandedWakeReason::authority_change);
  }

  static void set_landed(Universe &universe, CraftId id, LandedState state) {
    auto &entry = universe.craft_.at(id);
    entry.landed = state;
    const auto session_id = universe.session_for_craft(id);
    if (const auto *session = universe.control(session_id))
      entry.landed_control = std::pair{session_id, session->attachment_revision()};
    entry.motion_authority = Universe::MotionAuthority::landed;
    universe.publish_tick(universe.ut_sec());
  }

  static auto publish_contacts(Universe &universe, physics::NeighborhoodContactSample sample) {
    PhysicsManager::NeighborhoodStep step;
    step.contacts.push_back(std::move(sample));
    std::vector<TickFact> facts;
    universe.physics_manager_->publish_collisions(universe, step, facts);
    return facts;
  }

  static auto encounter_envelope(Universe &universe, CraftId id, double horizon) {
    const auto order = universe.craft_order();
    const auto index = std::ranges::find(order, id) - order.begin();
    return universe.physics_manager_->prepare_envelope_row(universe, horizon).at(index);
  }

  static std::size_t encounter_row_count(const Universe &universe) {
    return universe.physics_manager_->envelope_rows_.size();
  }

  static bool has_clear_instant_plan(const Universe &universe, CraftId first, CraftId second) {
    const auto &plans = universe.physics_manager_->instant_plans_;
    const auto plan = plans.find(std::minmax(first, second));
    return plan != plans.end() &&
           plan->second.kind == PhysicsManager::InstantPlan::Kind::clear_pass;
  }

  static auto encounter_boundaries(Universe &universe, double horizon) {
    return universe.physics_manager_->boundaries(universe, horizon);
  }

  static StepResult admit_encounter(Universe &universe, CraftId first, CraftId second) {
    const PhysicsManager::Boundary boundary{
        {first, second}, universe.ut_sec(), PhysicsManager::BoundaryKind::physics
    };
    StepResult result;
    (void)universe.physics_manager_->report_boundaries(universe, std::span(&boundary, 1), result);
    return result;
  }

  static StepResult regroup_after_contact(Universe &universe, CraftId first, CraftId second) {
    PhysicsManager::Step membership;
    const PhysicsManager::Pair link = std::minmax(first, second);
    StepResult result;
    result.blocked = universe.physics_manager_->prepare(
        universe, membership, universe.ut_sec(), true, {}, {}, std::span(&link, 1), true
    );
    if (!result.blocked)
      result.facts.insert(
          result.facts.end(), membership.surface_grouping.begin(), membership.surface_grouping.end()
      );
    return result;
  }

  static void enable(
      Universe &universe,
      CraftId id,
      CraftId anchor,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      const RecenterThresholds &recenter,
      int substeps,
      LocalPhysicsPolicy policy = LocalPhysicsPolicy::manual
  ) {
    universe.physics_manager_->start(
        universe, id, anchor, colliders, weld, recenter, substeps, policy
    );
  }

  static void add(
      Universe &universe,
      CraftId id,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      LocalPhysicsPolicy policy = LocalPhysicsPolicy::manual
  ) {
    universe.physics_manager_->add_craft(universe, id, colliders, weld, policy);
  }

  static void install_geometry(
      Universe &universe, CraftId id, std::vector<physics::PartColliders> colliders
  ) {
    universe.physics_manager_->install_geometry(universe, id, std::move(colliders));
  }

  [[nodiscard]] static bool can_return_to_rails(const Universe &universe, CraftId id) {
    return universe.physics_manager_->can_return_to_rails(universe, id);
  }

  static bool return_to_rails(Universe &universe, CraftId id) {
    return universe.physics_manager_->return_to_rails(universe, id);
  }

  static bool return_to_rails_for_warp(Universe &universe) {
    return universe.physics_manager_->return_to_rails_for_warp(universe);
  }

  static bool transfer_frame(Universe &universe, CraftId id, std::optional<std::string_view> body) {
    return universe.physics_manager_->transfer_frame(universe, id, body);
  }

  static auto &resident(Universe &universe, CraftId id) {
    return *universe.physics_manager_->find(id);
  }

  static ComovingFrame replace_frame(Universe &universe, CraftId id, ComovingFrame frame) {
    return std::exchange(
        std::get<ComovingFrame>(universe.physics_manager_->find(id)->frame), std::move(frame)
    );
  }

  static void keep_resident(Universe &universe, CraftId id) {
    resident(universe, id).members.at(id).managed = false;
  }

  // Isolate reconstruction from the quiet interval in short replay fixtures.
  static bool release_quiet_shadow(Universe &universe, CraftId id) {
    auto &manager = *universe.physics_manager_;
    const auto *local = manager.find(id);
    if (!local || local->members.size() != 1 || !local->members.at(id).managed ||
        universe.craft_.at(id).solver_owns_motion() ||
        !universe.control(universe.session_for_craft(id)) ||
        manager.requires_physics(universe, id, true))
      return false;
    manager.remember_released_shadow(universe, id);
    manager.release_craft(universe, id);
    return true;
  }

  static void reimport_assembly(Universe &universe, CraftId id) {
    auto &world = universe.physics_manager_->find(id)->world;
    PhysicsManager::transfer_assembly(universe, id, world, world);
  }

  [[nodiscard]] static bool authoritative(const Universe &universe, CraftId id) {
    const auto entry = universe.craft_.find(id);
    return entry != universe.craft_.end() && entry->second.solver_owns_motion();
  }

  [[nodiscard]] static const physics::PhysicsNeighborhood *neighborhood(
      const Universe &universe, CraftId id
  ) {
    return universe.physics_manager_->neighborhood(id);
  }

  [[nodiscard]] static const physics::PhysicsNeighborhood *neighborhood(const Universe &universe) {
    const auto *local = universe.physics_manager_->primary();
    return local ? &local->world : nullptr;
  }
};

} // namespace flop::world::test
