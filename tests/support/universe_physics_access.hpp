#pragma once

#ifndef FLOP_ENABLE_PHYSICS_ACCESS
#error "Universe physics access is restricted to tests and the physics benchmark"
#endif

#include <utility>

#include "flop/world/physics_manager.hpp"

namespace flop::world::test {

struct UniversePhysicsAccess {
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

  static void track(
      Universe &universe,
      CraftId id,
      std::vector<physics::PartColliders> colliders,
      const physics::WeldSettings &weld
  ) {
    universe.physics_manager_->track_craft(universe, id, std::move(colliders), weld);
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

  static ComovingFrame replace_frame(Universe &universe, CraftId id, ComovingFrame frame) {
    return std::exchange(universe.physics_manager_->find(id)->frame, std::move(frame));
  }

  static void reimport_assembly(Universe &universe, CraftId id) {
    auto &world = universe.physics_manager_->find(id)->world;
    PhysicsManager::transfer_assembly(universe, id, world, world);
  }

  [[nodiscard]] static bool authoritative(const Universe &universe, CraftId id) {
    return universe.physics_manager_->authoritative(id);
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
