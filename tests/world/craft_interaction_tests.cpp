#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/craft_interaction.hpp"
#include "flop/world/universe.hpp"

#include "support/detailed_collision_fixture.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::craft::CraftConfig;
using flop::physics::PartColliders;
using flop::world::CraftId;
using flop::world::interaction_radius_meters;
using flop::world::Universe;

constexpr double DT_SEC = 1.0 / 60;
constexpr flop::physics::WeldSettings WELD{5, 4, 0.6f, 0.6f};
const std::vector<PartColliders> BOX{{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}};

CraftConfig pod(Vec2d position, Vec2d velocity) {
  return {
      "Pod",
      flop::craft::CraftOrbitState{"Root", {position, velocity}, 0},
      {},
      {{"Pod", "pod", "Pod", {}, 0, {}, {}}}
  };
}

CraftId add(Universe &universe, CraftConfig config) {
  return universe.add_craft(std::move(config), {{"Pod", "Pod", 10, true, {}, {}, BOX.front()}});
}

struct Pair {
  Universe universe{flop::world::UniverseConfig{.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}}};
  CraftId first = add(universe, pod({3e6, 0}, {0, 5000}));
  CraftId second;

  Pair(Vec2d offset, Vec2d velocity) :
      second(add(universe, pod(Vec2d{3e6, 0} + offset, Vec2d{0, 5000} + velocity))) {}

  auto query(double end_ut_sec, double radius = 3) {
    return universe.predict_craft_interaction(first, second, radius, end_ut_sec);
  }

  const flop::physics::PhysicsNeighborhood &enable_anchor() {
    UniversePhysicsAccess::enable(
        universe,
        first,
        first,
        BOX,
        WELD,
        {100, 10},
        4,
        flop::world::LocalPhysicsPolicy::event_driven
    );
    UniversePhysicsAccess::install_geometry(universe, second, BOX);
    return *UniversePhysicsAccess::neighborhood(universe);
  }
};

} // namespace

TEST_CASE("interaction radius encloses every rotated polygon about the orbital center") {
  Universe universe({.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}});
  auto config = pod({3e6, 0}, {0, 5000});
  config.parts.front().position_meters = {10, 1};
  config.parts.push_back({"Pod", "other", "Other", {14, 1}, std::numbers::pi / 2, {}, {}});
  const auto &craft = universe.craft(add(universe, std::move(config)));
  std::vector<PartColliders> shape{
      {.polygons = {{{0, 0}, {1, 0}, {0, 1}}}},
      {.polygons = {{{0, 0}, {1, 0}, {0, 1}}, {{0, 0}, {0, -3}, {1, -2}}}}
  };
  CHECK(interaction_radius_meters(craft, shape) == Approx(5));
  shape.back().polygons.back().front().x = std::numeric_limits<double>::infinity();
  CHECK_THROWS_AS(interaction_radius_meters(craft, shape), std::invalid_argument);
  shape.pop_back();
  CHECK_THROWS_AS(interaction_radius_meters(craft, shape), std::invalid_argument);
}

TEST_CASE("proximity uses the combined radius plus two meters regardless of closing speed") {
  constexpr double radius = 3;
  constexpr double boundary = radius + flop::world::BASELINE_MARGIN_METERS;
  Pair stationary({boundary, 0}, {});
  const auto near = stationary.query(0, radius);
  CHECK(near.within_baseline);
  CHECK_FALSE(near.time_to_impact_sec);
  CHECK(near.complete);
  const double immediately_outside = std::nextafter(3e6 + boundary, std::numeric_limits<double>::infinity()) - 3e6;
  Pair separating({immediately_outside, 0}, {1, 0});
  const auto away = separating.query(0, radius);
  CHECK_FALSE(away.within_baseline);
  CHECK_FALSE(away.time_to_impact_sec);
  Pair overlap({2, 0}, {20, 0});
  CHECK(overlap.query(0, radius).time_to_impact_sec == 0);
}

TEST_CASE("linear impact estimates distinguish first contact, grazing and a fast miss") {
  Pair head_on({100, 0}, {-20, 0});
  const auto closing = head_on.query(0);
  REQUIRE(closing.time_to_impact_sec);
  CHECK(*closing.time_to_impact_sec == Approx(4.85));
  CHECK_FALSE(closing.within_baseline);
  Pair tangent({100, 3}, {-20, 0});
  const auto grazing = tangent.query(0);
  REQUIRE(grazing.time_to_impact_sec);
  CHECK(*grazing.time_to_impact_sec == Approx(5).margin(1e-12).epsilon(0));
  Pair miss({100, 3.01}, {-2000, 0});
  CHECK_FALSE(miss.query(0).time_to_impact_sec);
}

TEST_CASE("forecast reuses pair minima across query order, radius and coasting ticks") {
  Pair pair({1, 100}, {0, -20});
  const auto narrow = pair.query(8, 0.5);
  REQUIRE(narrow.complete);
  CHECK_FALSE(narrow.encounter);
  auto &universe = pair.universe;
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1).blocked);
  const auto wider = universe.predict_craft_interaction(pair.second, pair.first, 3, 8, 0);
  REQUIRE(wider.complete);
  REQUIRE(wider.encounter);
  CHECK(wider.encounter->ut_sec == Approx(5).margin(0.001));
  CHECK(wider.encounter->distance_meters == Approx(1).margin(0.001));
  CHECK_FALSE(pair.query(3).encounter);
  const auto entering = pair.query(4.95);
  REQUIRE(entering.encounter);
  CHECK(entering.encounter->ut_sec == 4.95);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 5).blocked);
  CHECK_FALSE(pair.query(8).encounter);
  CHECK(UniversePhysicsAccess::neighborhood(universe) == nullptr);
}

TEST_CASE("a partial search can resume and an orbital kick discards the old minimum") {
  Pair pair({1, 100}, {0, -20});
  auto &universe = pair.universe;
  const auto partial = universe.predict_craft_interaction(pair.first, pair.second, 3, 8, 0);
  CHECK_FALSE(partial.complete);
  CHECK(partial.searched_through_ut_sec == 0);
  REQUIRE(pair.query(8).encounter);
  auto crafts = universe.crafts();
  SECTION("first orbit changes") {
    (*crafts.begin()).newtonian().apply_force_at_part(0, {}, {100, 0});
  }
  SECTION("second orbit changes") {
    auto it = crafts.begin();
    ++it;
    (*it).newtonian().apply_force_at_part(0, {}, {100, 0});
  }
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 1).blocked);
  const auto changed = pair.query(8);
  CHECK(changed.complete);
  CHECK_FALSE(changed.encounter);
}

TEST_CASE("interaction queries translate different origins and follow orbital transitions") {
  Universe universe(
      {.bodies = {
           {"Root", 1000, 100, 100, {}},
           {"Moon", 100, 5, 100, flop::world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}
       }}
  );
  const auto first = add(universe, pod({10075, -600}, {0, 140}));
  auto orbiter = pod({75, 0}, {0, 25});
  orbiter.orbit->parent_name = "Moon";
  const auto second = add(universe, std::move(orbiter));
  const auto result = universe.predict_craft_interaction(first, second, 3, 10);
  CHECK(result.distance_meters == Approx(600));
  REQUIRE(universe.craft(first).forecast().segments.patches.size() > 1);
  CHECK(result.complete);
  CHECK(result.searched_through_ut_sec == 10);
  CHECK(universe.ut_sec() == 0);
}

TEST_CASE("an approaching neighbor joins as a shadow and promotes only on contact") {
  Pair pair({6, 0}, {-16, 0});
  auto &universe = pair.universe;
  const auto other = add(universe, pod({3e6 + 30, 0}, {0, 5000}));
  const auto &world = pair.enable_anchor();
  UniversePhysicsAccess::install_geometry(universe, other, BOX);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, 0).blocked);
  CHECK_FALSE(world.contains(pair.second));
  const auto seed = universe.craft(pair.second).orbit_state();
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(world.contains(pair.second));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, pair.second));
  CHECK(universe.craft(pair.second).orbit_state() == seed);
  for (int i = 0; i < 20 && !world.had_contact_impulse(pair.first); ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  }
  CHECK(world.had_contact_impulse(pair.first));
  CHECK(world.had_contact_impulse(pair.second));
  CHECK(UniversePhysicsAccess::authoritative(universe, pair.first));
  CHECK(UniversePhysicsAccess::authoritative(universe, pair.second));
  CHECK_FALSE(world.contains(other));
}

TEST_CASE("coasting neighbors reuse forecast coverage without entering the solver early") {
  Pair pair({10, 0}, {-20, 0});
  const auto &world = pair.enable_anchor();
  auto &universe = pair.universe;
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  const auto &forecast = universe.craft(pair.second).forecast();
  const auto revision = forecast.forecast_revision;
  REQUIRE(forecast.segments.searched_through >= 0.5);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(forecast.forecast_revision == revision);
  CHECK_FALSE(world.contains(pair.second));
  for (int i = 0; i < 5; ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, pair.second));
}

TEST_CASE("neighbors retain spin while crossing the release margin and rejoining") {
  Pair pair({4.8, 0}, {10, 0});
  auto &universe = pair.universe;
  auto crafts = universe.crafts();
  auto &neighbor = *std::next(crafts.begin());
  const double inertia = neighbor.mass_properties().moment_of_inertia_kg_m2;
  REQUIRE(inertia > 0);
  neighbor.newtonian().set_solved_attitude(0, 2 / inertia, 2);
  const double spin = neighbor.newtonian().angular_velocity_rad_per_s();
  REQUIRE(spin > 0);
  const auto &world = pair.enable_anchor();
  CHECK(neighbor.newtonian().angular_velocity_rad_per_s() == spin);
  const auto seed = neighbor.orbit_state();
  for (int tick = 0; tick < 6; ++tick) {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    REQUIRE(world.contains(pair.second));
  }
  // Separation clears the margin before the cooldown reaches its deadline.
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(world.contains(pair.second));
  for (int i = 0; i < 24 && world.contains(pair.second); ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  CHECK(world.contains(pair.first));
  CHECK(neighbor.orbit_state() == seed);
  CHECK(neighbor.newtonian().angular_velocity_rad_per_s() == spin);
  CHECK(neighbor.newtonian().angle_rad() == Approx(universe.ut_sec() * spin));
  // A short rails impulse aimed toward the original orbit makes a new approach.
  neighbor.newtonian().apply_force_at_part(
      0, {}, Vec2d{-24000, 0}.rotate(-spin * (universe.ut_sec() + DT_SEC))
  );
  for (int i = 0; i < 6 && !world.contains(pair.second); ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, pair.second));
  CHECK(neighbor.newtonian().angular_velocity_rad_per_s() == spin);
}

TEST_CASE("a departing neighbor remains in physics until its loads and quiet period end") {
  Pair pair({4, 0}, {20, 0});
  auto &universe = pair.universe;
  const auto &world = pair.enable_anchor();
  auto crafts = universe.crafts();
  auto &neighbor = *std::next(crafts.begin());
  neighbor.newtonian().apply_force_at_part(0, {}, {60, 0});
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::authoritative(universe, pair.second));
  for (int i = 0; i < 10; ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK(world.contains(pair.second));
  CHECK(UniversePhysicsAccess::authoritative(universe, pair.second));
  for (int i = 0; i < 28; ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, pair.second));
  CHECK_FALSE(UniversePhysicsAccess::authoritative(universe, pair.second));
}

TEST_CASE("a fast miss stays on rails and explicit geometry is validated") {
  Pair pair({100, 4}, {-500, 0});
  auto &universe = pair.universe;
  const auto &world = pair.enable_anchor();
  CHECK_THROWS_AS(
      UniversePhysicsAccess::install_geometry(universe, pair.first, BOX), std::invalid_argument
  );
  CHECK_THROWS_AS(
      UniversePhysicsAccess::install_geometry(universe, pair.second, BOX), std::invalid_argument
  );
  const auto third = add(universe, pod({3e6, 40}, {0, 5000}));
  CHECK_THROWS_AS(
      UniversePhysicsAccess::install_geometry(universe, third, {}), std::invalid_argument
  );
  UniversePhysicsAccess::add(
      universe, third, BOX, WELD, flop::world::LocalPhysicsPolicy::event_driven
  );
  CHECK_THROWS_AS(UniversePhysicsAccess::add(universe, third, BOX, WELD), std::invalid_argument);
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(world.contains(pair.second));
  CHECK(world.contains(third));
}

TEST_CASE("interaction queries reject invalid pairs and bounds") {
  Pair pair({100, 0}, {});
  CHECK_THROWS_AS(pair.query(-1), std::invalid_argument);
  CHECK_THROWS_AS(pair.query(0, 0), std::invalid_argument);
  CHECK_THROWS_AS(
      pair.universe.predict_craft_interaction(pair.first, pair.first, 2, 1), std::invalid_argument
  );
  CHECK_THROWS_AS(
      pair.universe.predict_craft_interaction(pair.first, CraftId::invalid, 2, 1), std::out_of_range
  );
}

// Membership-rule boundaries. Linking happens when the interaction circles intersect within
// the 2 m baseline, or predicted impact is within the 0.25 s admission lead. Release needs the
// 1 m hysteresis margin and the 0.25 s quiet window.

TEST_CASE("a craft outside the baseline links only when impact is within the admission lead") {
  // Combined radius 3; baseline reaches 5 m. The pair sits beyond the baseline at 6 m and
  // closes head-on, so linking is driven solely by the 0.25 s impact lead. time_to_impact for
  // a head-on approach is (distance - radius) / speed = (6 - 3) / speed = 3 / speed.
  constexpr double radius = 3;
  SECTION("impact just inside the lead links") {
    Pair pair({6, 0}, {-12.5, 0}); // 3 / 12.5 = 0.24 s < 0.25
    const auto approach = pair.query(0, radius);
    REQUIRE(approach.time_to_impact_sec);
    CHECK(*approach.time_to_impact_sec < flop::world::ADMISSION_LEAD_SEC);
    CHECK_FALSE(approach.within_baseline);
  }
  SECTION("impact just outside the lead does not link") {
    Pair pair({6, 0}, {-11.5, 0}); // 3 / 11.5 = 0.26 s > 0.25
    const auto approach = pair.query(0, radius);
    REQUIRE(approach.time_to_impact_sec);
    CHECK(*approach.time_to_impact_sec > flop::world::ADMISSION_LEAD_SEC);
    CHECK_FALSE(approach.within_baseline);
  }
}

TEST_CASE("A forecast encounter retains an isolated controlled shadow") {
  using namespace flop::world;
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  auto controlled = pod({3e6, 0}, {0, 5000});
  controlled.parts.front().plugins.push_back(
      {"CommandPlugin", true, flop::craft::plugin::CommandConfig{}}
  );
  controlled.plugins_resolved = true;
  const auto target = add(universe, std::move(controlled));
  const auto peer = add(universe, pod({3e6 + 30, 0}, {-1, 5000}));
  REQUIRE(universe.open_control(target));
  const auto initial = universe.predict_craft_interaction(target, peer, 3, 60);
  REQUIRE(initial.encounter);
  CHECK(initial.encounter->ut_sec > 3);
  for (int i = 0; i < 210; ++i) {
    const auto step = universe.step();
    REQUIRE_FALSE(step.blocked);
    REQUIRE(step.advanced);
    const auto *local = UniversePhysicsAccess::neighborhood(universe, target);
    REQUIRE(local);
    CHECK_FALSE(local->contains(peer));
  }
}

TEST_CASE("Touching craft retain their controlled neighborhood through a quiet interval") {
  using namespace flop::world;
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  auto controlled = pod({3e6, 0}, {0, 5000});
  controlled.parts.front().plugins.push_back(
      {"CommandPlugin", true, flop::craft::plugin::CommandConfig{}}
  );
  controlled.plugins_resolved = true;
  const auto target = add(universe, std::move(controlled));
  const auto peer = add(universe, pod({3e6, 1.999}, {0, 5000}));
  REQUIRE(universe.open_control(target));
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(universe.step().advanced);
  const auto *initial = UniversePhysicsAccess::neighborhood(universe, target);
  REQUIRE(initial);
  REQUIRE(initial->has_touching_contacts(target, peer));
  for (int i = 0; i < 210; ++i) {
    const auto step = universe.step();
    REQUIRE_FALSE(step.blocked);
    REQUIRE(step.advanced);
    const auto *local = UniversePhysicsAccess::neighborhood(universe, target);
    REQUIRE(local);
    CHECK(local->has_touching_contacts(target, peer));
  }
}

TEST_CASE("An approaching craft is admitted against the current dormant controlled state") {
  using namespace flop::world;
  const auto setup = [](bool cold) {
    auto universe = std::make_unique<Universe>(UniverseConfig{
        .bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}
    });
    auto controlled = pod({3e6, 0}, {0, 5000});
    controlled.parts.front().plugins.push_back(
        {"CommandPlugin", true, flop::craft::plugin::CommandConfig{}}
    );
    controlled.plugins_resolved = true;
    const auto target = add(*universe, std::move(controlled));
    REQUIRE(universe->open_control(target));
    REQUIRE(universe->step().advanced);
    REQUIRE(UniversePhysicsAccess::neighborhood(*universe, target));
    const auto session = universe->session_for_craft(target);
    if (!cold) UniversePhysicsAccess::keep_resident(*universe, target);
    // Let the dormant craft coast beyond its last solver snapshot before the approach.
    for (int i = 0; i < 310; ++i)
      REQUIRE(universe->step().advanced);
    CHECK(static_cast<bool>(UniversePhysicsAccess::neighborhood(*universe, target)) == !cold);
    CHECK(universe->session_for_craft(target) == session);
    const auto state = universe->craft(target).state_at(universe->ut_sec());
    auto incoming = pod(state.position + Vec2d{6, 0}, state.velocity + Vec2d{-12.5, 0});
    incoming.orbit->epoch_sec = universe->ut_sec();
    const auto striker = add(*universe, std::move(incoming));
    return std::tuple{std::move(universe), target, striker, session};
  };
  auto [warm, wa, wb, warm_session] = setup(false);
  auto [cold, ca, cb, cold_session] = setup(true);
  bool warm_joined = false, cold_joined = false;
  std::optional<double> warm_impact, cold_impact;
  for (int i = 0; i < 40; ++i) {
    const auto wr = warm->step();
    const auto cr = cold->step();
    REQUIRE_FALSE(wr.blocked);
    REQUIRE_FALSE(cr.blocked);
    REQUIRE(wr.advanced);
    REQUIRE(cr.advanced);
    const auto *wl = UniversePhysicsAccess::neighborhood(*warm, wa);
    const auto *cl = UniversePhysicsAccess::neighborhood(*cold, ca);
    warm_joined |= wl && wl->contains(wb);
    cold_joined |= cl && cl->contains(cb);
    for (const auto &fact : wr.facts)
      if (const auto *impact = std::get_if<PartCollision>(&fact); impact && !warm_impact)
        warm_impact = impact->ut_sec;
    for (const auto &fact : cr.facts)
      if (const auto *impact = std::get_if<PartCollision>(&fact); impact && !cold_impact)
        cold_impact = impact->ut_sec;
  }
  CHECK(warm_joined);
  CHECK(cold_joined);
  REQUIRE(warm_impact);
  REQUIRE(cold_impact);
  CHECK(*cold_impact == Approx(*warm_impact).margin(0.001));
  CHECK(cold->session_for_craft(ca) == cold_session);
  CHECK(warm->session_for_craft(wa) == warm_session);
  const auto ws = warm->craft(wa).state_at(warm->ut_sec());
  const auto cs = cold->craft(ca).state_at(cold->ut_sec());
  CHECK((ws.position - cs.position).length() < 0.01);
  CHECK((ws.velocity - cs.velocity).length() < 0.01);
}

TEST_CASE("An admitted encounter does not stop again while the craft share a solver") {
  using namespace flop::world;
  Pair pair({5.0, 0}, {-6.0, 0});
  auto &universe = pair.universe;
  const auto &local = pair.enable_anchor();

  // A verified entry has already admitted this pair. The current sample is just
  // outside the distance margin, but the linked solver remains in its release margin.
  const auto admission = UniversePhysicsAccess::admit_encounter(universe, pair.first, pair.second);
  REQUIRE_FALSE(admission.blocked);
  REQUIRE(admission.facts.size() == 1);
  REQUIRE(std::holds_alternative<PhysicsStop>(admission.facts.front()));
  REQUIRE(local.contains(pair.second));

  // The short query misses the entry that the longer query sees.
  CHECK(UniversePhysicsAccess::encounter_boundaries(universe, universe.ut_sec()).empty());
  REQUIRE_FALSE(
      UniversePhysicsAccess::encounter_boundaries(universe, universe.ut_sec() + 0.1).empty()
  );
  for (int i = 0; i < 5; ++i) {
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    REQUIRE(result.advanced);
    CHECK(result.facts.empty());
    REQUIRE(local.contains(pair.second));
  }
}

TEST_CASE("A newcomer linked to two active groups joins them in one transaction") {
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  const auto first = add(universe, pod({3e6, 0}, {0, 5000}));
  const auto second = add(universe, pod({3e6 + 4, 0}, {0, 5000}));
  const auto third = add(universe, pod({3e6 + 12, 0}, {0, 5000}));
  const auto fourth = add(universe, pod({3e6 + 16, 0}, {0, 5000}));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  const auto *left = UniversePhysicsAccess::neighborhood(universe, first);
  const auto *right = UniversePhysicsAccess::neighborhood(universe, third);
  REQUIRE(left);
  REQUIRE(right);
  REQUIRE(left != right);
  CHECK(left->contains(second));
  CHECK(right->contains(fourth));

  const auto bridge = add(universe, pod({3e6 + 8, 0}, {0, 5000}));
  const auto *identity = &universe.craft(third);
  SECTION("validated transfers commit together") {
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    CHECK(UniversePhysicsAccess::neighborhood(universe, first) == left);
    for (const auto id : {second, third, fourth, bridge}) {
      CHECK(UniversePhysicsAccess::neighborhood(universe, id) == left);
    }
    CHECK(&universe.craft(third) == identity);
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
    CHECK(UniversePhysicsAccess::neighborhood(universe, bridge) == left);
  }
  SECTION("an invalid bridge assembly rolls back transferred bodies") {
    const std::vector<PartColliders> degenerate{{.polygons = {{{-1, 0}, {0, 0}, {1, 0}}}}};
    UniversePhysicsAccess::install_geometry(universe, bridge, degenerate);
    const auto before = universe.ut_sec();
    const auto parts = right->part_states(third);
    REQUIRE_THROWS_AS(UniverseTickAccess::tick(universe, DT_SEC), std::invalid_argument);
    CHECK(universe.ut_sec() == before);
    CHECK(UniversePhysicsAccess::neighborhood(universe, first) == left);
    CHECK(UniversePhysicsAccess::neighborhood(universe, third) == right);
    CHECK_FALSE(left->contains(third));
    CHECK_FALSE(left->contains(fourth));
    CHECK_FALSE(left->contains(bridge));
    CHECK(right->contains(fourth));
    CHECK(right->part_state(third, 0).pose.position_meters == parts.front().pose.position_meters);
    CHECK(right->part_state(third, 0).velocity_m_per_s == parts.front().velocity_m_per_s);
  }
}

TEST_CASE("Two internally linked pairs drifting apart keep separate solvers") {
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  const auto first = add(universe, pod({3e6, 0}, {0, 5000}));
  const auto second = add(universe, pod({3e6 + 4, 0}, {0, 5000}));
  const auto third = add(universe, pod({3e6 + 8, 0}, {20, 5000}));
  const auto fourth = add(universe, pod({3e6 + 12, 0}, {20, 5000}));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  const auto *initial = UniversePhysicsAccess::neighborhood(universe, first);
  REQUIRE(initial);
  CHECK(initial->contains(fourth));
  for (int i = 0; i < 60 && initial->contains(third); ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, first) == initial);
  CHECK(initial->contains(second));
  CHECK_FALSE(initial->contains(third));
  const auto *right = UniversePhysicsAccess::neighborhood(universe, third);
  REQUIRE(right);
  CHECK(right->contains(fourth));
}

TEST_CASE("An uncontrolled separated pair releases its last neighborhood") {
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  const auto first = add(universe, pod({3e6, 0}, {0, 5000}));
  const auto second = add(universe, pod({3e6 + 4, 0}, {20, 5000}));
  REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, first));
  REQUIRE(UniversePhysicsAccess::neighborhood(universe, first)->contains(second));
  for (int i = 0; i < 60 && UniversePhysicsAccess::neighborhood(universe, first); ++i)
    REQUIRE_FALSE(UniverseTickAccess::tick(universe, DT_SEC).blocked);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, first));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(universe, second));
}

TEST_CASE("A slow pair joins across different primaries during sequential SOI crossings") {
  using flop::world::BodyOrbitConfig;
  Universe universe({
      .bodies =
          {
              {"Root", 1000, 100, 100, {}},
              {"Moon", 100, 5, 100, BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}},
          },
      .physics = {.enabled = true},
  });
  const auto moon = universe.origin_id("Moon");
  const auto root = universe.origin_id("Root");
  const auto &origins = universe.orbital_origins();
  const auto moon_state = origins.offset(moon, root, 0);
  const auto edge = origins.origin(moon).sphere_of_influence_radius;
  const auto first =
      add(universe,
          pod(moon_state.position + Vec2d{edge + 0.8, 0}, moon_state.velocity + Vec2d{-6, 0}));
  const auto second =
      add(universe,
          pod(moon_state.position + Vec2d{edge + 6, 0}, moon_state.velocity + Vec2d{-6.8, 0}));
  const flop::physics::PhysicsNeighborhood *shared = nullptr;
  bool first_entered = false;
  bool second_entered = false;
  for (int tick = 0; tick < 100 && !second_entered; ++tick) {
    const auto result = universe.step();
    INFO((result.blocked ? result.blocked->detail : ""));
    CAPTURE(universe.ut_sec(), tick);
    REQUIRE_FALSE(result.blocked);
    const auto first_origin = universe.craft(first).origin_id();
    const auto second_origin = universe.craft(second).origin_id();
    if (first_origin == moon && second_origin == root) {
      first_entered = true;
      const auto *local = UniversePhysicsAccess::neighborhood(universe, first);
      if (local && local->contains(second)) shared = local;
    }
    if (second_origin == moon) {
      REQUIRE(first_entered);
      REQUIRE(shared);
      CHECK(UniversePhysicsAccess::neighborhood(universe, second) == shared);
      second_entered = true;
    }
  }
  CHECK(first_entered);
  CHECK(second_entered);
}

TEST_CASE("Detailed encounters deliver committed part impulses across controllable warp") {
  using namespace flop::world;
  using test::CollisionFixture;
  using Kind = CollisionFixture::Kind;
  for (const int warp : {1, 20}) {
    for (const auto kind : CollisionFixture::kinds) {
      if (kind == Kind::stress || kind == Kind::fast_stress) continue;
      CAPTURE(warp, CollisionFixture::names[static_cast<std::size_t>(kind)]);
      CollisionFixture scene(kind, warp);
      auto &universe = scene.universe;
      REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
      std::map<std::pair<CraftId, CraftId>, CollisionEpisodeId> episodes;
      std::size_t impacts = 0;
      for (int i = 0; i < (warp == 1 ? 20 : 1); ++i) {
        const double before = universe.ut_sec();
        const auto result = universe.step();
        REQUIRE_FALSE(result.blocked);
        REQUIRE(result.advanced);
        CHECK(universe.warp().warp == warp);
        CHECK(universe.ut_sec() == Approx(before + warp * NOMINAL_STEP_SEC));
        double previous = before;
        for (const auto &fact : result.facts) {
          const double time = std::visit([](const auto &entry) { return entry.ut_sec; }, fact);
          CHECK(time >= previous);
          CHECK(time <= universe.ut_sec());
          previous = time;
          const auto *impact = std::get_if<PartCollision>(&fact);
          if (!impact) continue;
          CHECK(impact->frame.origin.epoch == impact->ut_sec);
          CHECK(impact->normal.length() == Approx(1).margin(1e-5));
          CHECK(impact->normal_impulse_newton_sec > 0);
          if (impact->response == CollisionResponse::instant) {
            // The thin fixture closes above the provisional instant speed.
            CHECK(impact->tangential_impulse_newton_sec == Approx(0));
            CHECK(impact->first_angular_impulse_kg_m2_per_s);
            CHECK(impact->second_angular_impulse_kg_m2_per_s);
          } else {
            CHECK_FALSE(impact->tangential_impulse_newton_sec);
            CHECK_FALSE(impact->first_angular_impulse_kg_m2_per_s);
            CHECK_FALSE(impact->second_angular_impulse_kg_m2_per_s);
          }
          CHECK(universe.craft(impact->first.craft).find_part(impact->first.part) != nullptr);
          CHECK(universe.craft(impact->second.craft).find_part(impact->second.part) != nullptr);
          const auto [entry, inserted] =
              episodes.try_emplace({impact->first.craft, impact->second.craft}, impact->episode);
          if (inserted) {
            const auto expected_response =
                kind == Kind::thin ? CollisionResponse::instant : CollisionResponse::ordinary;
            CHECK(impact->response == expected_response);
            CHECK(impact->contact_phase == ContactPhase::first_impact);
            ++impacts;
          } else if (impact->episode == entry->second) {
            CHECK(impact->contact_phase == ContactPhase::continued);
          } else {
            // A rebound can create another encounter. It needs a new ID and a first impulse.
            CHECK(impact->contact_phase == ContactPhase::first_impact);
            ++impacts;
            entry->second = impact->episode;
          }
        }
      }
      auto expected =
          kind == Kind::clear ? decltype(scene.expected_contacts()){} : scene.expected_contacts();
      CHECK(impacts == expected.size());
      CHECK(episodes.size() == expected.size());
      for (const auto &pair : expected)
        CHECK(episodes.contains(pair));

      CollisionFixture replay(kind, warp);
      REQUIRE_FALSE(replay.universe.step(StepRequest::service).blocked);
      CollisionFixture::Measurements measured;
      for (int outer = 0; outer < (warp == 1 ? 20 : 8); ++outer) {
        const auto tick = UniverseTickAccess::tick(replay.universe, replay.outer_duration);
        REQUIRE_FALSE(tick.blocked);
        replay.measure_committed(tick.facts, measured);
        if (kind == Kind::braking && outer == 0)
          CHECK(measured.contacts == replay.expected_contacts());
      }
      INFO(
          "peak committed penetration = " << measured.max_depth
                                          << ", peak kinetic energy = " << measured.max_energy
      );
      CHECK(
          measured.contacts ==
          (kind == Kind::clear ? decltype(measured.contacts){} : replay.expected_contacts())
      );
      CHECK(measured.max_depth < 0.06);
      CHECK(measured.max_energy <= replay.initial_energy * 1.01);
    }
  }
}

TEST_CASE(
    "Simultaneous 100:1 impacts stress the ordinary penetration target", "[.collision-stress]"
) {
  using namespace flop::world;
  using Kind = test::CollisionFixture::Kind;
  for (const int warp : {1, 20}) {
    for (auto kind : {Kind::stress, Kind::fast_stress}) {
      CAPTURE(warp, test::CollisionFixture::names[static_cast<std::size_t>(kind)]);
      test::CollisionFixture scene(kind, warp);
      auto &universe = scene.universe;
      REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
      test::CollisionFixture::Measurements measured;
      for (int outer = 0; outer < (warp == 1 ? 20 : 8); ++outer) {
        const auto tick = UniverseTickAccess::tick(universe, scene.outer_duration);
        REQUIRE_FALSE(tick.blocked);
        scene.measure_committed(tick.facts, measured);
      }
      REQUIRE(measured.contacts == scene.expected_contacts());
      CHECK(measured.max_depth < 0.06);
    }
  }
}

TEST_CASE("Contact budget pressure advances the whole neighborhood and reports reduced accuracy") {
  using namespace flop::world;
  test::CollisionFixture scene(test::CollisionFixture::Kind::clear, 1);
  auto &universe = scene.universe;
  scene.add("rail", {1000, 0}, {}, 10, 100);
  scene.add("slider", {1000, 1.997}, {900, 0}, 10, 100);
  scene.add("witness", {1000, 10}, {12, 0}, 10, 1);
  const auto rail = scene.ids[2];
  const auto slider = scene.ids[3];
  const auto witness = scene.ids[4];
  UniversePhysicsAccess::enable(
      universe, rail, rail, universe.craft(rail).part_colliders(), WELD, {100, 10}, 4
  );
  for (const auto id : {slider, witness})
    UniversePhysicsAccess::add(universe, id, universe.craft(id).part_colliders(), WELD);
  const auto initial_x = universe.sample_live_craft(witness)->state.position.x;

  bool budget_bound = false;
  double elapsed = 0;
  for (double duration : {1.0 / 120, 1.0 / 24}) {
    for (auto &craft : universe.crafts())
      if (static_cast<CraftId>(craft.runtime_id()) == slider)
        craft.newtonian().apply_force_at_part(0, {}, {0, -1000});
    const auto result = UniverseTickAccess::tick(universe, duration);
    REQUIRE_FALSE(result.blocked);
    elapsed += duration;
    CHECK(universe.ut_sec() == Approx(elapsed));
    const auto *local = UniversePhysicsAccess::neighborhood(universe, witness);
    REQUIRE(local == UniversePhysicsAccess::neighborhood(universe, slider));
    REQUIRE(local);
    CHECK(local->last_world_steps() <= 512);
    for (const auto &fact : result.facts) {
      if (const auto *notice = std::get_if<ContactRefinementDiagnostic>(&fact);
          notice && notice->stats.budget_enlargements > 0) {
        budget_bound = true;
        CHECK(notice->ut_sec == universe.ut_sec());
        CHECK(notice->stats.maximum_enlargement > 1);
        CHECK(local->last_world_steps() == 512);
      }
    }
    const double displacement = universe.sample_live_craft(witness)->state.position.x - initial_x;
    CHECK(displacement == Approx(12 * elapsed - 4.9 * elapsed * elapsed).margin(0.002));
  }
  CHECK(budget_bound);
}

TEST_CASE(
    "An oblique contact publishes the observed normal transfer with explicit unavailable totals"
) {
  using namespace flop::world;
  test::CollisionFixture scene(test::CollisionFixture::Kind::edge, 1);
  auto &universe = scene.universe;
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  const auto target = scene.ids.front();
  const auto before = universe.sample_live_craft(target)->state.velocity;
  const auto tick = UniverseTickAccess::tick(universe, NOMINAL_STEP_SEC);
  REQUIRE_FALSE(tick.blocked);
  flop::Vec2d normal_impulse;
  int points = 0;
  for (const auto &fact : tick.facts) {
    if (const auto *impact = std::get_if<PartCollision>(&fact)) {
      ++points;
      normal_impulse -= impact->normal * impact->normal_impulse_newton_sec;
      CHECK_FALSE(impact->tangential_impulse_newton_sec);
      CHECK_FALSE(impact->first_angular_impulse_kg_m2_per_s);
      CHECK_FALSE(impact->second_angular_impulse_kg_m2_per_s);
    }
  }
  REQUIRE(points > 0);
  const auto after = universe.sample_live_craft(target)->state.velocity;
  const double actual = 10 * (after.x - before.x + 9.8 * NOMINAL_STEP_SEC);
  // The initial normal is horizontal. The small rotation during the interval
  // allows a limited projection of the unavailable friction onto that axis.
  CHECK(actual == Approx(normal_impulse.x).epsilon(0.08).margin(0.5));
}

TEST_CASE("A passive encounter preserves warp until a pilot opens a control session") {
  using namespace flop::world;
  using test::CollisionFixture;
  CollisionFixture scene(CollisionFixture::Kind::welded, 1, 10, false);
  auto &universe = scene.universe;
  int warp_steps = 4;
  double passive_warp = 20;
  double controlled_warp = 20;
  SECTION("controllable warp") {}
  SECTION("rails warp") {
    warp_steps = 5;
    passive_warp = 50;
    controlled_warp = 1;
  }
  universe.submit(StepWarp{warp_steps});
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  REQUIRE(universe.warp().warp == passive_warp);

  const auto id = scene.ids.back();
  const auto *local = UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(local);
  REQUIRE(local->representation() == CollisionRepresentation::compound);
  const auto episode = [&]() -> std::optional<CollisionEpisodeId> {
    const auto tick = universe.step();
    REQUIRE_FALSE(tick.blocked);
    for (const auto &fact : tick.facts) {
      const auto *impact = std::get_if<PartCollision>(&fact);
      if (!impact || impact->contact_phase != ContactPhase::first_impact) continue;
      CHECK(impact->first_representation == CollisionRepresentation::compound);
      CHECK(impact->second_representation == CollisionRepresentation::compound);
      return impact->episode;
    }
    return {};
  }();
  REQUIRE(episode);
  CHECK(universe.warp().warp == passive_warp);

  const auto session = universe.open_control(id);
  REQUIRE(session);
  const auto promoted = universe.step();
  REQUIRE_FALSE(promoted.blocked);
  REQUIRE(universe.control(*session));
  CHECK(universe.control(*session)->craft() == id);
  CHECK(universe.warp().warp == controlled_warp);
  local = UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(local);
  CHECK(local->representation() == CollisionRepresentation::detailed);
  for (const auto &fact : promoted.facts) {
    if (const auto *impact = std::get_if<PartCollision>(&fact)) {
      CHECK(impact->episode == *episode);
      CHECK(impact->contact_phase == ContactPhase::continued);
    }
  }
}

TEST_CASE("A retained encounter coasts analytically through certified clearance") {
  using namespace flop::world;
  Universe universe(
      {.bodies = {{"Root", 1.5e6, 4 * 9.8, 86400, {}}}, .physics = {.enabled = true}}
  );
  const auto a = add(universe, pod({3e6, 0}, {0, 5000}));
  const auto b = add(universe, pod({3e6 + 4, 0}, {0, 5000}));
  const auto seed = universe.craft(b).orbit_state();
  constexpr double end = 30;
  const auto expected = universe.craft(b).state_at(end);
  const auto tick = UniverseTickAccess::tick(universe, end);
  REQUIRE_FALSE(tick.blocked);
  CHECK(universe.ut_sec() == end);
  const auto *local = UniversePhysicsAccess::neighborhood(universe, a);
  REQUIRE(local);
  REQUIRE(local->contains(b));
  CHECK(local->last_world_steps() == 0);
  CHECK(universe.craft(b).orbit_state() == seed);
  CHECK((universe.sample_live_craft(b)->state.position - expected.position).length() < 0.001);
  CHECK_FALSE(std::ranges::any_of(tick.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact);
  }));
}

TEST_CASE("A failed promotion keeps the compound encounter at its committed epoch") {
  using namespace flop::world;
  using flop::physics::PhysicsNeighborhood;
  test::CollisionFixture scene(test::CollisionFixture::Kind::centered, 1, 10, false);
  auto &universe = scene.universe;
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  const auto a = scene.ids.front();
  const auto b = scene.ids.back();
  const auto *active = UniversePhysicsAccess::neighborhood(universe, a);
  REQUIRE(active);
  REQUIRE(active->representation() == CollisionRepresentation::compound);
  const auto before = universe.sample_live_craft(b).value();
  std::vector<std::unique_ptr<PhysicsNeighborhood>> occupied;
  while (!PhysicsNeighborhood::at_world_capacity()) {
    occupied.push_back(
        std::make_unique<PhysicsNeighborhood>(universe.orbital_origins(), active->snapshot())
    );
  }
  const auto session = universe.open_control(a);
  REQUIRE(session);
  const auto blocked = universe.step();
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->reason == TickBlockReason::world_capacity);
  CHECK_FALSE(blocked.advanced);
  CHECK(universe.ut_sec() == before.ut_sec);
  CHECK(universe.sample_live_craft(b)->state.position == before.state.position);
  CHECK(UniversePhysicsAccess::neighborhood(universe, a) == active);
  CHECK(UniversePhysicsAccess::neighborhood(universe, b) == active);
  CHECK(universe.control(*session));
  CHECK(std::ranges::none_of(blocked.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact);
  }));

  REQUIRE_FALSE(occupied.empty());
  occupied.pop_back();
  const auto retry = universe.step();
  REQUIRE_FALSE(retry.blocked);
  REQUIRE(retry.advanced);
  CHECK(
      UniversePhysicsAccess::neighborhood(universe, a)->representation() ==
      CollisionRepresentation::detailed
  );
  CHECK(universe.control(*session));
}

TEST_CASE("A pending force promotes the passive component before the force is integrated") {
  using namespace flop::world;
  test::CollisionFixture scene(test::CollisionFixture::Kind::welded, 20, 10, false);
  auto &universe = scene.universe;
  REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
  const auto a = scene.ids.front();
  const auto b = scene.ids.back();
  REQUIRE(
      UniversePhysicsAccess::neighborhood(universe, b)->representation() ==
      CollisionRepresentation::compound
  );
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(b);
  craft.newtonian().apply_force_at_part(1, {}, {0, 1000});
  const auto step = universe.step();
  REQUIRE_FALSE(step.blocked);
  REQUIRE(step.advanced);
  CHECK(universe.warp().warp == 20);
  CHECK(craft.newtonian().pending_part_loads().empty());
  CHECK(std::abs(craft.newtonian().angular_momentum_kg_m2_per_s()) > 0.1);
  const auto *detailed = UniversePhysicsAccess::neighborhood(universe, b);
  REQUIRE(detailed);
  CHECK(detailed->contains(a));
  CHECK(detailed->representation() == CollisionRepresentation::detailed);
}

TEST_CASE("An off-center rebound admits a downstream craft before striking it") {
  using namespace flop::world;
  using test::CollisionFixture;
  constexpr double duration = 0.6;
  constexpr flop::Vec2d downstream{-69.7933, -28.8144};
  bool in_other_neighborhood = false;
  SECTION("downstream craft starts on rails") {}
  SECTION("downstream craft starts in a separate passive neighborhood") {
    in_other_neighborhood = true;
  }

  const auto replay = [&](int intervals) {
    CollisionFixture scene(CollisionFixture::Kind::edge, 1, 10, false);
    auto &universe = scene.universe;
    scene.add("downstream", downstream, {}, 10, 1);
    if (in_other_neighborhood) scene.add("companion", downstream + flop::Vec2d{0, -3.5}, {}, 10, 1);
    const auto target = scene.ids.front();
    const auto downstream_id = scene.ids[2];
    REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    const auto *initial = UniversePhysicsAccess::neighborhood(universe, target);
    const auto *other = UniversePhysicsAccess::neighborhood(universe, downstream_id);
    REQUIRE(initial);
    CHECK((other != nullptr) == in_other_neighborhood);
    CHECK(initial != other);

    std::optional<double> first_contact;
    std::optional<double> first_reforecast;
    std::size_t checkpoints{};
    for (int i = 0; i < intervals; ++i) {
      const auto run = UniverseTickAccess::tick(universe, duration / intervals);
      REQUIRE_FALSE(run.blocked);
      for (const auto &fact : run.facts) {
        if (const auto *checkpoint = std::get_if<EncounterReforecast>(&fact)) {
          if (!first_reforecast) first_reforecast = checkpoint->ut_sec;
          ++checkpoints;
        }
        if (const auto *contact = std::get_if<PartCollision>(&fact);
            contact && contact->first.craft == target && contact->second.craft == downstream_id &&
            contact->contact_phase == ContactPhase::first_impact) {
          REQUIRE_FALSE(first_contact);
          first_contact = contact->ut_sec;
        }
      }
    }
    CAPTURE(intervals, checkpoints);
    CHECK(universe.ut_sec() == Approx(duration));
    REQUIRE(first_contact);
    if (intervals == 1) {
      REQUIRE(first_reforecast);
      CHECK(*first_reforecast < *first_contact);
      CHECK(checkpoints < 36);
    }
    return *first_contact;
  };
  CHECK(replay(1) == Approx(replay(36)).margin(1.0 / 60));
}
