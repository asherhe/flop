#include <algorithm>
#include <cmath>
#include <ranges>
#include <string_view>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/world/universe.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using namespace flop::world;
using flop::world::test::UniverseTickAccess;

struct Scene {
  Universe universe{
      {.bodies = {{"Root", 3e6, 9.8, 86400, {}}},
       .physics = {.enabled = true, .recenter = {100, 10}}}
  };

  CraftId add(
      std::string_view name,
      Vec2d offset,
      Vec2d velocity,
      double mass = 10,
      double half_width = 1,
      double spin = 0
  ) {
    const flop::physics::PartColliders box{
        .polygons = {{{-half_width, -1}, {half_width, -1}, {half_width, 1}, {-half_width, 1}}}
    };
    const flop::craft::PartTypeConfig type{
        "Pod", "Pod", mass, true, {{"left", {-1.1, 0}}, {"right", {1.1, 0}}}, {}, box
    };
    flop::craft::CraftConfig craft{
        std::string(name),
        flop::craft::CraftOrbitState{"Root", {Vec2d{3e6, 0} + offset, Vec2d{0, 5000} + velocity}, 0},
        {0, spin * mass * (half_width * half_width + 1) / 3},
        {{"Pod",
          "pod",
          "Pod",
          {},
          0,
          {},
          {{"CommandPlugin", true, flop::craft::plugin::CommandConfig{}}}}},
    };
    craft.plugins_resolved = true;
    craft.orbit->epoch_sec = universe.ut_sec();
    return universe.add_craft(std::move(craft), {type});
  }

  [[nodiscard]] Vec2d velocity(CraftId id) const {
    return universe.sample_live_craft(id)->state.velocity;
  }
  [[nodiscard]] Vec2d position(CraftId id) const {
    return universe.sample_live_craft(id)->state.position;
  }
};

struct Outcome {
  std::vector<PartCollision> collisions;
  std::vector<InstantCollisionDiagnostic> diagnostics;
};

Outcome collect(const std::vector<TickFact> &facts, Outcome outcome = {}) {
  for (const auto &fact : facts) {
    if (const auto *collision = std::get_if<PartCollision>(&fact))
      outcome.collisions.push_back(*collision);
    if (const auto *diagnostic = std::get_if<InstantCollisionDiagnostic>(&fact))
      outcome.diagnostics.push_back(*diagnostic);
  }
  return outcome;
}

Outcome run_steps(Scene &scene, int steps) {
  Outcome outcome;
  for (int i = 0; i < steps; ++i) {
    const auto result = scene.universe.step();
    REQUIRE_FALSE(result.blocked);
    outcome = collect(result.facts, std::move(outcome));
  }
  return outcome;
}

std::vector<PartCollision> instant_facts(const Outcome &outcome) {
  std::vector<PartCollision> result;
  for (const auto &collision : outcome.collisions)
    if (collision.response == CollisionResponse::instant) result.push_back(collision);
  return result;
}

} // namespace

TEST_CASE("A blocked remainder preserves the committed instant impact fact") {
  Scene scene;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {8, 0}, {-600, 0});
  scene.universe.submit(StepWarp{1});
  REQUIRE_FALSE(scene.universe.step(StepRequest::service).blocked);

  const auto result = UniverseTickAccess::step(
      scene.universe,
      +[](Universe &world, double dt, bool locked, bool held) -> TickResult {
        if (world.ut_sec() > 0)
          return {
              {},
              BlockedTick{
                  world.craft_ids().front(),
                  world.ut_sec() + dt,
                  {},
                  TickBlockReason::incomplete_coverage,
                  "test interval exhausted its search"
              }
          };
        return UniverseTickAccess::interval(world, dt, locked, held);
      }
  );
  REQUIRE(result.blocked);
  CHECK(result.advanced);
  const auto outcome = collect(result.facts);
  REQUIRE(instant_facts(outcome).size() == 1);
  CHECK(instant_facts(outcome).front().first.craft == target);
  CHECK(instant_facts(outcome).front().second.craft == striker);
}

TEST_CASE("A velocity change invalidates a clear instant plan") {
  Scene scene;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {30, 2.05}, {-600, 0});
  // One step plans the pass as clear: the polygons miss by 0.05 m.
  const auto planned = run_steps(scene, 1);
  CHECK(planned.collisions.empty());
  CHECK(planned.diagnostics.empty());

  // Redirect the striker into the target with a lateral burn. The stale
  // clear plan must not certify the new trajectory.
  for (auto &craft : scene.universe.crafts()) {
    if (static_cast<CraftId>(craft.runtime_id()) != striker) continue;
    craft.newtonian().apply_force_at_part(0, {0, 0}, {0, -10 * 62 / NOMINAL_STEP_SEC});
  }
  const auto outcome = run_steps(scene, 6);
  REQUIRE(instant_facts(outcome).size() == 1);
  CHECK(outcome.diagnostics.empty());
  const auto relative_velocity = scene.velocity(striker) - scene.velocity(target);
  CHECK(relative_velocity.x > 0);
}
