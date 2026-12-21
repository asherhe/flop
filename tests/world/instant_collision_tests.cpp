#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <ranges>
#include <string_view>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/config/decode/craft.hpp"
#include "flop/world/universe.hpp"
#include "flop/world/warp_manager.hpp"

#include "support/part_plugin_access.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using namespace flop::world;
using flop::world::test::UniversePhysicsAccess;
using flop::world::test::UniverseTickAccess;

class CountEvaluations final : public flop::craft::plugin::PartPlugin {
public:
  explicit CountEvaluations(Vec2d force = {}) : PartPlugin(true), force_(force) {}

  void tick(flop::craft::CraftContext &craft, const flop::craft::plugin::StepState &step) override {
    evaluated.push_back(step);
    if (force_ != Vec2d{}) craft.newtonian().apply_force_at_part(0, {}, force_);
  }

  void settle_prepared(flop::craft::CraftContext &, double duration) override {
    settled.push_back(duration);
  }

  std::vector<flop::craft::plugin::StepState> evaluated;
  std::vector<double> settled;

private:
  Vec2d force_;
};

struct Scene {
  explicit Scene(double surface_gravity = 9.8) :
      universe(
          {.bodies = {{"Root", 1.5e6, 4 * surface_gravity, 86400, {}}},
           .physics = {.enabled = true, .recenter = {100, 10}}}
      ) {}

  Universe universe;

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

// Known limitation (audit f95efb7, finding 4). These endpoint samples cannot
// detect a pass that tunnels between samples. Coverage of swept penetration is deferred.
double penetration(Scene &scene, CraftId first, CraftId second) {
  const auto anchor = scene.universe.sample_live_craft(first).value();
  const CoordFrameSnapshot frame{{anchor.ut_sec, anchor.state, anchor.output_origin_id}};
  std::vector<std::vector<Vec2d>> polygons;
  for (const auto id : {first, second}) {
    const auto parts = scene.universe.craft(id).parts();
    const auto states = scene.universe.sample_craft_parts(id, frame);
    for (std::size_t part = 0; part < parts.size(); ++part) {
      for (const auto &polygon : parts[part].colliders.polygons) {
        auto &points = polygons.emplace_back();
        for (const auto point : polygon)
          points.push_back(
              states[part].pose.position_meters + point.rotate(states[part].pose.angle_rad)
          );
      }
    }
  }
  double result = 0;
  for (std::size_t a = 0; a < polygons.size(); ++a) {
    for (std::size_t b = a + 1; b < polygons.size(); ++b) {
      double overlap = std::numeric_limits<double>::infinity();
      for (const auto *polygon : {&polygons[a], &polygons[b]}) {
        for (std::size_t i = 0; i < polygon->size(); ++i) {
          const auto edge = (*polygon)[(i + 1) % polygon->size()] - (*polygon)[i];
          const Vec2d axis = Vec2d{-edge.y, edge.x} / edge.length();
          const auto project = [&](Vec2d point) { return axis.dot(point); };
          const auto [amin, amax] =
              std::ranges::minmax(polygons[a] | std::views::transform(project));
          const auto [bmin, bmax] =
              std::ranges::minmax(polygons[b] | std::views::transform(project));
          overlap = std::min({overlap, amax - bmin, bmax - amin});
        }
      }
      result = std::max(result, overlap);
    }
  }
  return result;
}

std::vector<PartCollision> instant_facts(const Outcome &outcome) {
  std::vector<PartCollision> result;
  for (const auto &collision : outcome.collisions)
    if (collision.response == CollisionResponse::instant) result.push_back(collision);
  return result;
}

} // namespace

TEST_CASE("Prepared lateral thrust turns a ballistic clearance into contact in the same interval") {
  Scene scene;
  auto &world = scene.universe;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double mass = 10;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {speed * 0.013, 2.01}, {-speed, 0}, mass);
  REQUIRE(world.open_control(striker));
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  REQUIRE(UniversePhysicsAccess::has_clear_instant_plan(world, target, striker));

  auto &craft = *static_cast<CraftAccess &>(world).mutable_craft(striker);
  auto burner = std::make_unique<CountEvaluations>(Vec2d{0, -200 * mass});
  const auto &counts = *burner;
  flop::craft::test::PartPluginAccess::install(craft.part("pod"), std::move(burner));

  const auto result = world.step();
  REQUIRE_FALSE(result.blocked);
  CHECK(world.ut_sec() == Approx(NOMINAL_STEP_SEC));
  const auto outcome = collect(result.facts);
  REQUIRE_FALSE(outcome.collisions.empty());
  CHECK(outcome.collisions.front().first.craft == target);
  CHECK(outcome.collisions.front().second.craft == striker);
  CHECK(outcome.collisions.front().response == CollisionResponse::ordinary);
  CHECK(outcome.collisions.front().ut_sec > 0);
  CHECK(outcome.collisions.front().ut_sec < world.ut_sec());
  CHECK(counts.evaluated.size() == 1);
  REQUIRE(counts.settled.size() == 1);
  CHECK(counts.settled.front() == Approx(world.ut_sec()));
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

TEST_CASE("Angular momentum and mass changes invalidate a proven clear instant plan") {
  Scene scene;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double initial_mass = 10;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {30, 2.1}, {-speed, 0}, initial_mass, 4, 0.25);

  REQUIRE_FALSE(UniverseTickAccess::tick(scene.universe, NOMINAL_STEP_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::has_clear_instant_plan(scene.universe, target, striker));
  auto &craft = *static_cast<CraftAccess &>(scene.universe).mutable_craft(striker);
  const auto revision = craft.seed_revision();
  const auto mass = craft.mass_properties();
  const double angular_momentum = craft.newtonian().angular_momentum_kg_m2_per_s();
  const double angle = craft.newtonian().angle_rad();
  constexpr double spin_multiplier = 16;

  SECTION("the angular momentum changes at constant mass") {
    const double spin = spin_multiplier * angular_momentum / mass.moment_of_inertia_kg_m2;
    craft.newtonian().set_solved_attitude(angle, spin, spin * mass.moment_of_inertia_kg_m2);
    REQUIRE(craft.mass_properties().total_mass_kg == mass.total_mass_kg);
  }
  SECTION("the mass changes at constant angular momentum") {
    craft.part("pod").dry_mass_kg = initial_mass / spin_multiplier;
    REQUIRE(craft.mass_properties().total_mass_kg < mass.total_mass_kg);
    REQUIRE(craft.newtonian().angular_momentum_kg_m2_per_s() == angular_momentum);
  }
  REQUIRE(craft.seed_revision() == revision);
  REQUIRE(craft.newtonian().angle_rad() == angle);

  const auto outcome = run_steps(scene, 6);
  const auto impacts = instant_facts(outcome);
  REQUIRE(impacts.size() == 1);
  CHECK(impacts.front().first.craft == target);
  CHECK(impacts.front().second.craft == striker);
}

TEST_CASE("Rapid passes resolve once at controllable and rails warp without interrupting warp") {
  struct Variant {
    std::string_view name;
    Vec2d offset;
    Vec2d velocity;
    double half_width;
  };
  const std::vector<Variant> variants{
      {"head-on", {8, 0}, {-600, 0}, 1},
      {"oblique", {8, -2.4}, {-600, 200}, 1},
      {"off-center", {8, 1.4}, {-600, 0}, 1},
      {"thin", {8, 0}, {-1000, 0}, 0.075},
  };
  for (const auto &variant : variants) {
    for (const int warp_steps : {0, 4, 5}) {
      CAPTURE(variant.name, warp_steps);
      Scene scene;
      const auto target = scene.add("target", {}, {}, 10, variant.half_width);
      const auto striker =
          scene.add("striker", variant.offset, variant.velocity, 10, variant.half_width);
      std::optional<ControlSessionId> session;
      if (warp_steps < 5) session = scene.universe.open_control(target);
      scene.universe.submit(StepWarp{warp_steps});
      REQUIRE_FALSE(scene.universe.step(StepRequest::service).blocked);
      const double warp = warp_steps == 0 ? 1 : warp_steps == 4 ? 20 : 50;
      REQUIRE(scene.universe.warp().warp == Approx(warp));
      CHECK(scene.universe.warp().rails_only == (warp_steps == 5));
      const auto momentum_y_before =
          10 * (scene.velocity(target).y + scene.velocity(striker).y);
      Outcome outcome;
      double max_penetration = 0;
      for (int step = 0; step < (warp_steps == 5 ? 3 : 6); ++step) {
        const auto result = scene.universe.step();
        REQUIRE_FALSE(result.blocked);
        outcome = collect(result.facts, std::move(outcome));
        max_penetration = std::max(max_penetration, penetration(scene, target, striker));
      }
      INFO("max committed penetration " << max_penetration);
      // Instant contact keeps committed overlap at centimetre scale.
      CHECK(max_penetration < 0.1);
      CHECK(scene.universe.warp().warp == warp);
      if (session) {
        REQUIRE(scene.universe.control(*session));
        CHECK(scene.universe.control(*session)->craft() == target);
      }
      const auto instant = instant_facts(outcome);
      REQUIRE(instant.size() == 1);
      CHECK(instant.front().contact_phase == ContactPhase::first_impact);
      CHECK(instant.front().normal_impulse_newton_sec > 0);
      CHECK(instant.front().incoming_normal_m_per_s < 0);
      CHECK(outcome.diagnostics.empty());
      const auto relative_position = scene.position(striker) - scene.position(target);
      const auto relative_velocity = scene.velocity(striker) - scene.velocity(target);
      CHECK(relative_position.dot(instant.front().normal) > 0);
      CHECK(relative_velocity.dot(instant.front().normal) > 0);
      const auto momentum_y_after =
          10 * (scene.velocity(target).y + scene.velocity(striker).y);
      CHECK(momentum_y_after == Approx(momentum_y_before).margin(0.5));
      if (variant.name == "off-center") {
        CHECK(std::abs(scene.universe.craft(target).newtonian().angular_momentum_kg_m2_per_s()) > 1);
        CHECK(std::abs(scene.universe.craft(striker).newtonian().angular_momentum_kg_m2_per_s()) > 1);
      }
    }
  }
}

TEST_CASE("Ordinary response owns passes below the instant speed and instant owns at and above it") {
  constexpr double threshold = flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  for (const double speed : {0.2 * threshold, 0.5 * threshold, 0.998 * threshold, threshold, 2 * threshold}) {
    CAPTURE(speed);
    Scene scene;
    const auto target = scene.add("target", {}, {});
    // Start the exact-threshold pair inside the interaction radius with a
    // gap between its polygons, so entry speed is set without propagation.
    const double separation =
        speed == flop::physics::INSTANT_FULL_SPEED_M_PER_S ? 2.5 : 2 + speed * 0.02;
    const auto striker = scene.add("striker", {separation, 0}, {-speed, 0});
    const auto outcome = run_steps(scene, 12);
    REQUIRE_FALSE(outcome.collisions.empty());
    const auto &first = outcome.collisions.front();
    CHECK(first.contact_phase == ContactPhase::first_impact);
    if (speed < threshold) {
      CHECK(first.response == CollisionResponse::ordinary);
      CHECK(instant_facts(outcome).empty());
    } else {
      CHECK(first.response == CollisionResponse::instant);
      CHECK(instant_facts(outcome).size() == 1);
    }
    CHECK(outcome.diagnostics.empty());
    const auto relative_velocity = scene.velocity(striker) - scene.velocity(target);
    CHECK(relative_velocity.x > 0);
  }
}

TEST_CASE("Differential gravity selects the response at interaction entry") {
  Scene scene(300000);
  auto &world = scene.universe;
  constexpr double threshold = flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double near_threshold = threshold / 1000;
  constexpr double approach_time = 0.2;
  const auto target = scene.add("target", {}, {});
  Vec2d axis;
  double initial_speed;
  CollisionResponse expected;
  SECTION("a radial approach slows below the cutoff") {
    axis = {1, 0};
    initial_speed = threshold + near_threshold;
    expected = CollisionResponse::ordinary;
  }
  SECTION("a transverse approach accelerates above the cutoff") {
    axis = {0, 1};
    initial_speed = threshold - near_threshold;
    expected = CollisionResponse::instant;
  }
  const auto striker = scene.add("striker", (2 + initial_speed * approach_time) * axis, -initial_speed * axis);
  const double before_entry = approach_time - 0.01;
  const double incoming_speed =
      (world.craft(striker).state_at(before_entry).velocity -
       world.craft(target).state_at(before_entry).velocity).length();
  REQUIRE((incoming_speed >= threshold) == (expected == CollisionResponse::instant));

  const auto result = UniverseTickAccess::tick(world, approach_time + NOMINAL_STEP_SEC);
  REQUIRE_FALSE(result.blocked);
  const auto outcome = collect(result.facts);
  CHECK(outcome.diagnostics.empty());
  REQUIRE_FALSE(outcome.collisions.empty());
  CHECK(outcome.collisions.front().first.craft == target);
  CHECK(outcome.collisions.front().second.craft == striker);
  CHECK(outcome.collisions.front().response == expected);
}

// Known limitation (audit f95efb7, finding 6). Counting impact facts and
// checking separation do not verify the impulse delta velocity in each authority
// pairing. Those response-specific assertions are deferred.
TEST_CASE("Every authority pairing applies the instant impulse exactly once") {
  enum class Authority { rails, compound, detailed };
  const std::vector<std::pair<Authority, Authority>> pairings{
      {Authority::rails, Authority::rails},
      {Authority::rails, Authority::compound},
      {Authority::rails, Authority::detailed},
      {Authority::compound, Authority::compound},
      {Authority::compound, Authority::detailed},
      {Authority::detailed, Authority::detailed},
  };
  const auto representation = [](Authority authority) {
    switch (authority) {
    case Authority::rails: return CollisionRepresentation::rails;
    case Authority::compound: return CollisionRepresentation::compound;
    case Authority::detailed: return CollisionRepresentation::detailed;
    }
    return CollisionRepresentation::rails;
  };
  for (const auto [first_authority, second_authority] : pairings) {
    CAPTURE(static_cast<int>(first_authority), static_cast<int>(second_authority));
    Scene scene;
    const auto first = scene.add("first", {}, {});
    const auto second = scene.add("second", {30, 0}, {-600, 0});
    // A nearby companion keeps a passive craft in a compound neighborhood;
    // a control session keeps its craft detailed.
    if (first_authority == Authority::compound) scene.add("first companion", {-4, 0}, {});
    if (second_authority == Authority::compound)
      scene.add("second companion", {34, 0}, {-600, 0});
    std::optional<ControlSessionId> first_session;
    std::optional<ControlSessionId> second_session;
    if (first_authority == Authority::detailed)
      first_session = scene.universe.open_control(first);
    if (second_authority == Authority::detailed)
      second_session = scene.universe.open_control(second);
    REQUIRE_FALSE(UniverseTickAccess::tick(scene.universe, 1.0 / 60).blocked);
    if (first_authority == Authority::compound) {
      const auto *local = UniversePhysicsAccess::neighborhood(scene.universe, first);
      REQUIRE(local);
      CHECK(local->representation() == CollisionRepresentation::compound);
    }
    if (second_authority == Authority::compound) {
      const auto *local = UniversePhysicsAccess::neighborhood(scene.universe, second);
      REQUIRE(local);
      CHECK(local->representation() == CollisionRepresentation::compound);
    }
    const auto outcome = run_steps(scene, 8);
    std::vector<PartCollision> instant;
    for (const auto &collision : instant_facts(outcome)) {
      if (collision.first.craft == first && collision.second.craft == second)
        instant.push_back(collision);
    }
    REQUIRE(instant.size() == 1);
    CHECK(instant_facts(outcome).size() == 1);
    CHECK(instant.front().first.craft == first);
    CHECK(instant.front().second.craft == second);
    CHECK(instant.front().first_representation == representation(first_authority));
    CHECK(instant.front().second_representation == representation(second_authority));
    CHECK(outcome.diagnostics.empty());
    if (first_session) CHECK(scene.universe.control(*first_session));
    if (second_session) CHECK(scene.universe.control(*second_session));
    const auto relative_velocity = scene.velocity(second) - scene.velocity(first);
    CHECK(relative_velocity.x > 0);
  }
}

TEST_CASE("Checkpoint admission precedes a later instant authority split") {
  Scene scene;
  auto &world = scene.universe;
  const auto target = scene.add("ordinary target", {}, {});
  const auto striker = scene.add(
      "ordinary striker", {4.5, 1.4}, {-0.6 * flop::physics::INSTANT_FULL_SPEED_M_PER_S, 0}
  );
  const auto downstream = scene.add("downstream", {-69.7933, -28.8144}, {});
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double instant_time = 0.7;
  const auto first = scene.add("rapid target", {0, 1000}, {});
  const auto second = scene.add("rapid striker", {2 + speed * instant_time, 1000}, {-speed, 0});

  REQUIRE_FALSE(UniversePhysicsAccess::admit_encounter(world, first, second).blocked);
  const auto *rapid_neighborhood = UniversePhysicsAccess::neighborhood(world, first);
  REQUIRE(rapid_neighborhood);
  REQUIRE(rapid_neighborhood->contains(second));
  const auto geometry = world.craft(downstream).part_colliders();
  UniversePhysicsAccess::enable(world, downstream, downstream, geometry, {}, {100, 10}, 4);
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  const auto *ordinary_neighborhood = UniversePhysicsAccess::neighborhood(world, target);
  REQUIRE(ordinary_neighborhood);
  REQUIRE(ordinary_neighborhood->contains(striker));

  using flop::physics::PhysicsNeighborhood;
  std::vector<std::unique_ptr<PhysicsNeighborhood>> occupied;
  while (!PhysicsNeighborhood::at_world_capacity()) {
    occupied.push_back(
        std::make_unique<PhysicsNeighborhood>(
            world.orbital_origins(), rapid_neighborhood->snapshot()
        )
    );
  }

  constexpr double end = instant_time + NOMINAL_STEP_SEC;
  const auto blocked = UniverseTickAccess::tick(world, end);
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->reason == TickBlockReason::world_capacity);
  REQUIRE(world.ut_sec() > 0);
  CHECK(world.ut_sec() < instant_time - NOMINAL_STEP_SEC);
  CHECK(std::ranges::any_of(blocked.facts, [&](const TickFact &fact) {
    const auto *checkpoint = std::get_if<EncounterReforecast>(&fact);
    return checkpoint && checkpoint->ut_sec == world.ut_sec();
  }));
  CHECK(instant_facts(collect(blocked.facts)).empty());
  CHECK(UniversePhysicsAccess::neighborhood(world, first) == rapid_neighborhood);
  CHECK(UniversePhysicsAccess::neighborhood(world, second) == rapid_neighborhood);
}

TEST_CASE("A pending instant contact keeps a resident pair together after cooldown") {
  Scene scene;
  auto &world = scene.universe;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double contact_time = 0.35;
  const auto first = scene.add("target", {}, {});
  const auto second = scene.add("striker", {2 + speed * contact_time, 0}, {-speed, 0});
  REQUIRE_FALSE(UniversePhysicsAccess::admit_encounter(world, first, second).blocked);
  const auto *shared = UniversePhysicsAccess::neighborhood(world, first);
  REQUIRE(shared);
  REQUIRE(shared->contains(second));

  // Let the initial admission cooldown expire while contact is still ahead.
  constexpr double elapsed = 0.15;
  const auto coast = UniverseTickAccess::tick(world, elapsed);
  REQUIRE_FALSE(coast.blocked);
  REQUIRE(instant_facts(collect(coast.facts)).empty());

  using flop::physics::PhysicsNeighborhood;
  std::vector<std::unique_ptr<PhysicsNeighborhood>> occupied;
  SECTION("capacity remains available") {
    REQUIRE_FALSE(PhysicsNeighborhood::at_world_capacity());
  }
  SECTION("every other world is occupied") {
    while (!PhysicsNeighborhood::at_world_capacity()) {
      occupied.push_back(std::make_unique<PhysicsNeighborhood>(world.orbital_origins(), shared->snapshot()));
    }
  }

  const auto prefix = UniverseTickAccess::tick(world, NOMINAL_STEP_SEC);
  CAPTURE(world.ut_sec());
  REQUIRE_FALSE(prefix.blocked);
  CHECK(world.ut_sec() == Approx(elapsed + NOMINAL_STEP_SEC));
  CHECK(instant_facts(collect(prefix.facts)).empty());
  CHECK(UniversePhysicsAccess::neighborhood(world, first) == shared);
  CHECK(UniversePhysicsAccess::neighborhood(world, second) == shared);
}

TEST_CASE("A resident touching pair resolves a closing face while its centers recede") {
  Scene scene;
  auto &world = scene.universe;
  constexpr double half_width = 4;
  const auto first = scene.add("target", {}, {}, 10, half_width);
  const auto second = scene.add("striker", {2 * half_width - 0.002, 0.2}, {}, 10, half_width);
  const auto geometry = world.craft(first).part_colliders();
  UniversePhysicsAccess::enable(world, first, first, geometry, {}, {100, 10}, 4);
  UniversePhysicsAccess::add(world, second, geometry, {});
  REQUIRE_FALSE(UniverseTickAccess::tick(world, NOMINAL_STEP_SEC).blocked);
  auto &resident = const_cast<flop::physics::PhysicsNeighborhood &>(
      *UniversePhysicsAccess::neighborhood(world, first)
  );
  REQUIRE(resident.has_touching_contacts(first, second));

  // Set the solver and its published orbit to the same incoming velocity.
  const Vec2d velocity{
      -100 * flop::physics::INSTANT_TOUCHING_CLOSING_M_PER_S,
      1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S
  };
  auto increment = resident.prepare_rigid_increment(second, velocity, 0);
  REQUIRE(increment);
  resident.apply_rigid_increment(std::move(*increment));
  const auto sample = world.sample_live_craft(second).value();
  UniverseTickAccess::install_seed(
      world, second, {world.ut_sec(), {sample.state.position, sample.state.velocity + velocity}, sample.output_origin_id}
  );
  UniverseTickAccess::publish_at_current_ut(world);
  REQUIRE((scene.position(second) - scene.position(first)).dot(scene.velocity(second) - scene.velocity(first)) > 0);

  const double contact_ut = world.ut_sec();
  const auto tick = UniverseTickAccess::tick(world, NOMINAL_STEP_SEC);
  REQUIRE_FALSE(tick.blocked);
  const auto outcome = collect(tick.facts);
  CHECK(outcome.diagnostics.empty());
  const auto impacts = instant_facts(outcome);
  REQUIRE(impacts.size() == 1);
  CHECK(impacts.front().first.craft == first);
  CHECK(impacts.front().second.craft == second);
  CHECK(impacts.front().ut_sec == contact_ut);
}

TEST_CASE("A capacity-limited instant authority split reports the failure") {
  Scene scene;
  auto &world = scene.universe;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  const auto first = scene.add("rapid target", {}, {});
  const auto second = scene.add("rapid striker", {1.99, 0}, {-speed, 0});
  const auto geometry = world.craft(first).part_colliders();
  UniversePhysicsAccess::enable(world, first, first, geometry, {}, {100, 10}, 4);
  UniversePhysicsAccess::add(world, second, geometry, {});

  using flop::physics::PhysicsNeighborhood;
  std::vector<std::unique_ptr<PhysicsNeighborhood>> occupied;
  const auto &frame = UniversePhysicsAccess::neighborhood(world, first)->snapshot();
  while (!PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(std::make_unique<PhysicsNeighborhood>(world.orbital_origins(), frame));

  const auto result = UniverseTickAccess::tick(world, NOMINAL_STEP_SEC);
  REQUIRE_FALSE(result.blocked);
  const auto outcome = collect(result.facts);
  CHECK(instant_facts(outcome).empty());
  REQUIRE(outcome.diagnostics.size() == 1);
  const auto &diagnostic = outcome.diagnostics.front();
  CHECK(diagnostic.first == first);
  CHECK(diagnostic.second == second);
  CHECK(diagnostic.reason == InstantDiagnosticReason::world_capacity);
  CHECK(diagnostic.authority_split_blocked);
  CHECK(diagnostic.ut_sec == 0);
  CHECK(diagnostic.ut_sec < world.ut_sec());
}

TEST_CASE("Encounter scanning publishes a diagnostic for an unsampleable craft") {
  Scene scene;
  auto &world = scene.universe;
  const auto id = scene.add("invalid trajectory", {}, {});
  auto seed = world.craft(id).orbit_state();
  seed.state.position = {};
  UniverseTickAccess::install_seed(world, id, seed);
  UniverseTickAccess::publish_at_current_ut(world);

  const auto result = world.step(StepRequest::service);
  REQUIRE_FALSE(result.blocked);
  const auto is_scan_diagnostic = [](const TickFact &fact) {
    return std::holds_alternative<InstantScanDiagnostic>(fact);
  };
  REQUIRE(std::ranges::count_if(result.facts, is_scan_diagnostic) == 1);
  const auto &diagnostic = std::get<InstantScanDiagnostic>(*std::ranges::find_if(result.facts, is_scan_diagnostic));
  CHECK(diagnostic.craft == id);
  CHECK_FALSE(diagnostic.peer.has_value());
  CHECK(diagnostic.ut_sec == world.ut_sec());
}

TEST_CASE("Unsafe rapid passes record a diagnostic and leave trajectories intact") {
  SECTION("predicted velocity beyond the neighborhood cap") {
    Scene scene;
    const auto target = scene.add("target", {}, {});
    const auto striker = scene.add("striker", {30, 0}, {-3000, 0}, 1000);
    const auto session = scene.universe.open_control(target);
    REQUIRE(session);
    const auto outcome = run_steps(scene, 4);
    REQUIRE(outcome.diagnostics.size() == 1);
    CHECK(outcome.diagnostics.front().reason == InstantDiagnosticReason::velocity_cap);
    CHECK(outcome.collisions.empty());
    CHECK(scene.universe.control(*session));
    // The striker passes through; neither trajectory receives an impulse.
    CHECK(scene.position(striker).x < scene.position(target).x);
    CHECK(scene.velocity(target).x == Approx(0).margin(1));
  }
  SECTION("the angular sweep budget cannot localize the rapid pass") {
    Scene scene;
    const auto target = scene.add("target", {}, {});
    constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
    const auto striker = scene.add("spinning striker", {18, 2.1}, {-speed, 0}, 10, 1, 1e6);
    const auto outcome = run_steps(scene, 4);
    CHECK(outcome.collisions.empty());
    REQUIRE(outcome.diagnostics.size() == 1);
    CHECK(outcome.diagnostics.front().reason == InstantDiagnosticReason::inconclusive_localization);
    CHECK(outcome.diagnostics.front().first == target);
    CHECK(outcome.diagnostics.front().second == striker);
    CHECK(scene.position(striker).x < scene.position(target).x);
  }
  SECTION("an already-overlapping closing pass resolves at once") {
    Scene scene;
    const auto target = scene.add("target", {}, {});
    const auto striker = scene.add("striker", {1, 0}, {-600, 0});
    const auto outcome = run_steps(scene, 1);
    CHECK(outcome.diagnostics.empty());
    REQUIRE(instant_facts(outcome).size() == 1);
    const auto fact = instant_facts(outcome).front();
    CHECK(fact.ut_sec == Approx(0).margin(1e-9));
    CHECK(fact.contact_phase == ContactPhase::first_impact);
    CHECK(fact.normal.x == Approx(1).margin(0.01));
    CHECK(fact.incoming_normal_m_per_s == Approx(-600).margin(1));
    CHECK(fact.normal_impulse_newton_sec == Approx(3030).margin(30));
    const auto relative_velocity = scene.velocity(striker) - scene.velocity(target);
    CHECK(relative_velocity.x > 0);
  }
}

TEST_CASE("An unreachable instant separation floor leaves the trajectories intact") {
  Scene scene;
  const auto target = scene.add("target", {}, {});
  const auto speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  const auto striker = scene.add("striker", {10, 1.99}, {-speed, 0});
  const auto session = scene.universe.open_control(target);
  REQUIRE(session);
  const auto outcome = run_steps(scene, 10);
  CHECK(outcome.collisions.empty());
  REQUIRE(outcome.diagnostics.size() == 1);
  CHECK(outcome.diagnostics.front().reason == InstantDiagnosticReason::unreachable_separation);
  CHECK(scene.position(striker).x < scene.position(target).x);
  CHECK(scene.velocity(target).x == Approx(0).margin(2));
}

TEST_CASE("An instant impulse refreshes a controlled third craft's warning boundary") {
  Scene scene;
  auto &world = scene.universe;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  constexpr double impact_time = 0.01;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {-2 - speed * impact_time, 0}, {speed, 0});
  constexpr auto rails_index = CONTROLLABLE_WARP_INDEX + 1;
  const double duration = Universe::warp_ladder()[rails_index] * NOMINAL_STEP_SEC;
  CraftId controlled;
  bool creates_encounter = false;
  SECTION("a redirected target creates an ordinary encounter") {
    creates_encounter = true;
    controlled = scene.add("controlled", {100, -102}, {0, 300});
  }
  SECTION("the target leaves the old approach before its warning") {
    controlled = scene.add("controlled", {0, -123.6}, {0, 2});
  }

  REQUIRE(world.open_control(controlled));
  auto &craft = *static_cast<CraftAccess &>(world).mutable_craft(controlled);
  auto counter = std::make_unique<CountEvaluations>();
  const auto &counts = *counter;
  flop::craft::test::PartPluginAccess::install(craft.part("pod"), std::move(counter));

  world.submit(StepWarp{static_cast<int>(rails_index)});
  REQUIRE_FALSE(world.step(StepRequest::service).blocked);
  REQUIRE(world.warp().rails_only);
  const auto scheduled = UniversePhysicsAccess::encounter_boundaries(world, duration);
  const auto is_warning = [&](const auto &boundary) {
    return boundary.kind == decltype(boundary.kind)::warning &&
           boundary.pair == std::pair{target, controlled};
  };
  const auto original = std::ranges::find_if(scheduled, is_warning);
  if (creates_encounter) {
    REQUIRE(original == scheduled.end());
  } else {
    REQUIRE(original != scheduled.end());
    REQUIRE(original->ut_sec > impact_time);
  }

  const auto result = world.step();
  REQUIRE_FALSE(result.blocked);
  const auto impacts = instant_facts(collect(result.facts));
  REQUIRE(impacts.size() == 1);
  CHECK(impacts.front().first.craft == target);
  CHECK(impacts.front().second.craft == striker);
  const auto warning = std::ranges::find_if(result.facts, [&](const TickFact &fact) {
    const auto *item = std::get_if<CollisionWarning>(&fact);
    return item && item->first == target && item->second == controlled;
  });
  if (creates_encounter) {
    REQUIRE(warning != result.facts.end());
    CHECK(std::get<CollisionWarning>(*warning).enforced);
    CHECK(world.ut_sec() == impacts.front().ut_sec);
    CHECK_FALSE(world.warp().rails_only);
  } else {
    CHECK(warning == result.facts.end());
    CHECK(world.ut_sec() == Approx(duration));
    CHECK(world.warp().rails_only);
  }
  REQUIRE(counts.evaluated.size() == 1);
  CHECK(counts.evaluated.front().dt_sec == Approx(duration));
  REQUIRE(counts.settled.size() == 1);
  CHECK(counts.settled.front() == Approx(world.ut_sec()));
}

TEST_CASE("Two instant contacts in one interval preserve cadence and publish chronologically") {
  Scene scene;
  constexpr double speed = 1.2 * flop::physics::INSTANT_FULL_SPEED_M_PER_S;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {8, 0}, {-speed, 0});
  const auto second_target = scene.add("second target", {0, 2000}, {});
  const auto second_striker = scene.add("second striker", {17, 2000}, {-speed, 0});
  REQUIRE(scene.universe.open_control(target));
  std::vector<CountEvaluations *> counters;
  for (auto &craft : scene.universe.crafts()) {
    auto counter = std::make_unique<CountEvaluations>();
    counters.push_back(counter.get());
    flop::craft::test::PartPluginAccess::install(craft.part("pod"), std::move(counter));
  }
  scene.universe.submit(StepWarp{4});
  REQUIRE_FALSE(scene.universe.step(StepRequest::service).blocked);
  const double warp = scene.universe.warp().warp;
  REQUIRE(warp == Approx(CONTROLLABLE_WARP_LIMIT));
  const double start = scene.universe.ut_sec();
  const auto momentum = [&] {
    return scene.universe.craft(target).mass_properties().total_mass_kg * scene.velocity(target) +
           scene.universe.craft(striker).mass_properties().total_mass_kg * scene.velocity(striker);
  };
  const Vec2d momentum_before = momentum();

  const auto result = scene.universe.step();
  REQUIRE_FALSE(result.blocked);
  REQUIRE(result.advanced);
  const auto expected_ticks = std::min(static_cast<int>(warp), PhysicsSettings{}.step_cap);
  const double duration = warp * NOMINAL_STEP_SEC;
  const double interval = duration / expected_ticks;
  const auto impacts = instant_facts(collect(result.facts));
  REQUIRE(impacts.size() == 2);
  CHECK(impacts.front().first.craft == target);
  CHECK(impacts.front().second.craft == striker);
  CHECK(impacts.back().first.craft == second_target);
  CHECK(impacts.back().second.craft == second_striker);
  CHECK(impacts.front().ut_sec == Approx(start + (8 - 2) / speed).margin(1e-3));
  CHECK(impacts.front().ut_sec < impacts.back().ut_sec);
  CHECK(impacts.back().ut_sec < start + interval);
  CHECK(impacts.front().ut_sec > start);
  CHECK(impacts.front().ut_sec < start + interval);
  CHECK(scene.universe.ut_sec() - start == Approx(duration));
  CHECK((scene.velocity(striker) - scene.velocity(target)).x > 0);
  // Gravity acts over the warp step.
  const auto momentum_after = momentum();
  CHECK(momentum_after.x == Approx(momentum_before.x).margin(100));
  CHECK(momentum_after.y == Approx(momentum_before.y).margin(1));
  for (const auto *counter : counters) {
    REQUIRE(counter->evaluated.size() == expected_ticks);
    REQUIRE(counter->settled.size() == expected_ticks);
    CHECK(counter->evaluated.front().ut_sec == start);
    for (std::size_t i = 0; i < counter->evaluated.size(); ++i) {
      CHECK(counter->evaluated[i].dt_sec == Approx(interval));
      CHECK(counter->settled[i] == Approx(interval));
    }
  }
}

// Known limitation (audit f95efb7, finding 5). The hand-encoded state exercises
// re-derivation in a fresh Universe. A real save writer round trip or a rename
// that reflects this narrower coverage is deferred.
TEST_CASE("Instant plans are derived again after a save is loaded") {
  // Plans are never persisted. Encode the committed craft states as a save
  // document, decode them through the save craft decoder, and load them
  // into a fresh universe before the pass resolves.
  Scene scene;
  const auto target = scene.add("target", {}, {});
  const auto striker = scene.add("striker", {30, 0}, {-600, 0});
  const auto planned = run_steps(scene, 1);
  CHECK(planned.collisions.empty());

  const auto saved_craft = [&](std::string_view name, CraftId id) {
    const auto sample = scene.universe.sample_live_craft(id).value();
    const auto document = std::format(
        "name: {}\n"
        "orbit: {{parent: Root, pos: {{x: {:.17g}, y: {:.17g}}}, "
        "vel: {{x: {:.17g}, y: {:.17g}}}, t0: {:.17g}}}\n"
        "rotation: {{angle: 0, momentum: 0}}\n"
        "parts:\n"
        "  - type: Pod\n"
        "    id: pod-{}\n"
        "    name: Pod\n"
        "    transform: {{pos: {{x: 0, y: 0}}, rot: 0}}\n"
        "    attachments: []\n"
        "    plugins: []\n",
        name,
        sample.state.position.x,
        sample.state.position.y,
        sample.state.velocity.x,
        sample.state.velocity.y,
        scene.universe.ut_sec(),
        name
    );
    auto config = flop::config::ConfigDecoder<flop::craft::CraftConfig>::decode(
        flop::config::ConfigView(YAML::Load(document), "save.yaml")
    );
    config.plugins_resolved = true;
    config.persistent_instance = true;
    return config;
  };
  Scene loaded;
  const flop::physics::PartColliders box{
      .polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}
  };
  const flop::craft::PartTypeConfig type{
      "Pod", "Pod", 10, true, {{"left", {-1.1, 0}}, {"right", {1.1, 0}}}, {}, box
  };
  const auto loaded_target =
      loaded.universe.add_craft(saved_craft("target", target), {type});
  const auto loaded_striker =
      loaded.universe.add_craft(saved_craft("striker", striker), {type});
  const auto outcome = run_steps(loaded, 6);
  REQUIRE(instant_facts(outcome).size() == 1);
  CHECK(outcome.diagnostics.empty());
  const auto relative_velocity =
      loaded.velocity(loaded_striker) - loaded.velocity(loaded_target);
  CHECK(relative_velocity.x > 0);
}
