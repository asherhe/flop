#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/world/comoving_frame.hpp"
#include "flop/world/universe.hpp"
#include "flop/world/universe_context.hpp"

namespace {
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using flop::orbit::OriginId;
using flop::world::BodyConfig;
using flop::world::BodyId;
using flop::world::BodyOrbitConfig;
using flop::world::Universe;

const BodyConfig ROOT{"root", 10, 1, 100, {}};
const BodyConfig CHILD{"child", 2, 1, 50, BodyOrbitConfig{"root", 4, 0, 0, 0, 100}};
} // namespace

TEST_CASE("Resonant orbits resolve siblings and reject invalid references") {
  auto moon = CHILD;
  moon.name = "moon";
  moon.orbit->resonance = flop::world::OrbitResonance{"child", 2};
  moon.tidal_locked = true;
  const Universe universe({.bodies = {moon, CHILD, ROOT}});
  CHECK(
      universe.body("moon").config().orbit->semimajor_axis_meters ==
      Approx(4 * std::pow(2.0, 2.0 / 3.0))
  );
  CHECK(
      universe.body("moon").config().day_length_sec ==
      Approx(2 * 2 * std::numbers::pi * std::sqrt(64.0 / 100.0))
  );
  moon.orbit->resonance->body = "moon";
  CHECK_THROWS_WITH(Universe({.bodies = {ROOT, moon}}), ContainsSubstring("Cyclic"));
  moon.orbit->resonance->body = "missing";
  CHECK_THROWS_WITH(Universe({.bodies = {ROOT, moon}}), ContainsSubstring("Unknown resonance"));
}

TEST_CASE("Tidally locked rotation periods are resolved from the parent orbit") {
  auto locked = CHILD;
  locked.tidal_locked = true;
  locked.day_length_sec = 0;
  const Universe universe({.bodies = {locked, ROOT}});
  CHECK(
      universe.body("child").config().day_length_sec ==
      Approx(2 * std::numbers::pi * std::sqrt(64.0 / 100.0))
  );
  CHECK(universe.body("root").config().day_length_sec == 100);
  auto root = ROOT;
  root.tidal_locked = true;
  CHECK_THROWS_WITH(Universe({.bodies = {root}}), ContainsSubstring("must have an orbit"));
  locked.orbit->parent_name = "missing";
  CHECK_THROWS_WITH(Universe({.bodies = {ROOT, locked}}), ContainsSubstring("Unknown parent"));
}

TEST_CASE("Universe owns finite UT, gravity, and a nonempty body hierarchy") {
  const Universe universe({.bodies = {ROOT}});
  CHECK(universe.ut_sec() == 0);
  CHECK(universe.gravitational_constant() == 6.67430e-11);
  REQUIRE(universe.bodies().size() == 1);
  CHECK(universe.body("root").name() == "root");
  CHECK(universe.body("root").mass_kg() == Approx(100 / universe.gravitational_constant()));
  CHECK(universe.orbital_origins().origin(universe.origin_id("root")).name == "root");

  const Universe other({.bodies = {ROOT}, .initial_ut_sec = -25, .gravitational_constant = 7e-11});
  CHECK(other.ut_sec() == -25);
  CHECK(other.body("root").mass_kg() == Approx(100 / 7e-11));
  CHECK(
      other.body("root").gravitational_parameter() ==
      universe.body("root").gravitational_parameter()
  );
}

TEST_CASE("Universe initializes and owns the shared resource registry") {
  using flop::craft::ResourceFlow;
  std::vector<flop::craft::ResourceTypeConfig> resource_configs{
      {"NTO", "N2O4", 1.0, ResourceFlow::stage}
  };
  const Universe universe({.bodies = {ROOT}, .resources = resource_configs});
  resource_configs.front().name = "changed";

  CHECK(universe.resources().at("NTO").name == "N2O4");
  CHECK(universe.resources().at("NTO").kg_per_unit == 1.0);
  CHECK(universe.resources().at("NTO").flow == ResourceFlow::stage);
  CHECK(Universe({.bodies = {ROOT}}).resources().resources().empty());
  CHECK_THROWS_WITH(
      Universe({.bodies = {ROOT}, .resources = {{"NTO", "N2O4", 0, ResourceFlow::stage}}}),
      ContainsSubstring("Invalid resource type")
  );
}

TEST_CASE("Universe satisfies the UniverseContext interface") {
  using flop::craft::ResourceFlow;
  using flop::world::UniverseContext;
  const Universe universe(
      {.bodies = {ROOT}, .resources = {{"NTO", "N2O4", 1.0, ResourceFlow::stage}}}
  );
  const UniverseContext &context = universe;
  CHECK(context.ut_sec() == universe.ut_sec());
  CHECK(context.resources().at("NTO").name == "N2O4");
  CHECK(&context.orbital_origins() == &universe.orbital_origins());
  CHECK(context.orbital_origins().origin(universe.origin_id("root")).name == "root");
}

TEST_CASE("Universe resolves names independently of input order") {
  const Universe first({.bodies = {ROOT, CHILD}});
  const Universe reversed({.bodies = {CHILD, ROOT}});
  CHECK(first.body("child").name() == reversed.body("child").name());
  CHECK(first.orbital_origins().origin(first.origin_id("child")).parent == first.origin_id("root"));
  CHECK(
      reversed.orbital_origins().origin(reversed.origin_id("child")).parent ==
      reversed.origin_id("root")
  );
  CHECK(first.origin_id("child") != reversed.origin_id("child"));
  CHECK(
      first.body_state("child", 100).position.x ==
      Approx(reversed.body_state("child", 100).position.x)
  );
  CHECK_THROWS_WITH(first.body("missing"), ContainsSubstring("Unknown celestial body: missing"));
}

TEST_CASE("Universe body motion queries use the supplied UT") {
  const Universe universe({.bodies = {CHILD, ROOT}});
  const double quarter_turn = 100 + 4 * std::numbers::pi / 10;
  const auto root = universe.body_state("root", quarter_turn);
  CHECK(root.position.length() == 0);
  CHECK(root.velocity.length() == 0);
  const auto child = universe.body_state("child", quarter_turn);
  CHECK(child.approx({{0, 4}, {-5, 0}}));
  CHECK(universe.ut_sec() == 0);
  CHECK_THROWS_AS(
      universe.body_state("child", std::numeric_limits<double>::infinity()), std::invalid_argument
  );
}

TEST_CASE("Live body queries resolve typed IDs in the committed frame catalog") {
  const double quarter_turn_sec = 100 + 4 * std::numbers::pi / 10;
  const Universe universe({.bodies = {CHILD, ROOT}, .initial_ut_sec = quarter_turn_sec});
  const auto child = universe.find_body_id("child");
  const auto root = universe.find_body_id("root");
  REQUIRE(child);
  REQUIRE(root);
  CHECK(*child != *root);
  CHECK(universe.body("child").id() == *child);
  CHECK_FALSE(universe.find_body_id("missing"));

  const auto root_frame = universe.origin_id("root");
  const auto child_frame = universe.origin_id("child");
  const auto child_sample = universe.sample_live_body(*child, root_frame);
  REQUIRE(child_sample);
  CHECK(child_sample->ut_sec == quarter_turn_sec);
  CHECK(child_sample->output_origin_id == root_frame);
  CHECK(child_sample->state.approx({{0, 4}, {-5, 0}}));
  CHECK_FALSE(child_sample->craft);

  const auto root_sample = universe.sample_live_body(*root, child_frame);
  REQUIRE(root_sample);
  CHECK(root_sample->state.approx({{0, -4}, {5, 0}}));
  const auto root_native = universe.sample_live_body(*root, root_frame);
  REQUIRE(root_native);
  CHECK(root_native->state == flop::orbit::StateVectors{});

  CHECK_FALSE(universe.sample_live_body(BodyId::invalid, root_frame));
  CHECK_FALSE(universe.sample_live_body(BodyId{3}, root_frame));
  CHECK_FALSE(universe.sample_live_body(*root, OriginId{}));
  CHECK_FALSE(universe.sample_live_body(*root, OriginId{3}));
}

TEST_CASE("Universe rejects invalid body identities and topology") {
  CHECK_THROWS_WITH(Universe({.bodies = {}}), ContainsSubstring("exactly one root"));
  auto child = CHILD;
  SECTION("duplicate names") {
    child.name = "root";
  }
  SECTION("empty name") {
    child.name.clear();
  }
  SECTION("unknown parent") {
    child.orbit->parent_name = "missing";
  }
  SECTION("self cycle") {
    child.orbit->parent_name = "child";
  }
  SECTION("second root") {
    child.orbit.reset();
  }
  CHECK_THROWS_AS(Universe({.bodies = {ROOT, child}}), std::invalid_argument);
}

TEST_CASE("Universe reports missing parents and rejects multi-body cycles") {
  auto orphan = CHILD;
  orphan.orbit->parent_name = "missing";
  CHECK_THROWS_WITH(
      Universe({.bodies = {ROOT, orphan}}),
      ContainsSubstring("Unknown parent celestial body 'missing' for 'child'")
  );

  auto first = CHILD;
  first.name = "first";
  first.orbit->parent_name = "second";
  auto second = CHILD;
  second.name = "second";
  second.orbit->parent_name = "first";
  CHECK_THROWS_WITH(
      Universe({.bodies = {ROOT, first, second}}), ContainsSubstring("Cyclic origin hierarchy")
  );
}

TEST_CASE("Universe rejects invalid body physics and orbit data") {
  auto child = CHILD;
  SECTION("invalid physical value") {
    child.radius_meters = 0;
  }
  SECTION("unbound orbit") {
    child.orbit->eccentricity = 1;
  }
  SECTION("unrepresentable orbital seed") {
    child.orbit->semimajor_axis_meters = 1e300;
  }
  CHECK_THROWS(Universe({.bodies = {ROOT, child}}));
}

TEST_CASE("Universe rejects invalid initial time and gravitational constant") {
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_THROWS_AS(Universe({.bodies = {ROOT}, .initial_ut_sec = infinity}), std::invalid_argument);
  CHECK_THROWS_AS(Universe({.bodies = {ROOT}, .initial_ut_sec = nan}), std::invalid_argument);
  CHECK_THROWS_AS(
      Universe({.bodies = {ROOT}, .initial_ut_sec = 0, .gravitational_constant = 0}),
      std::invalid_argument
  );
  CHECK_THROWS_AS(
      Universe({.bodies = {ROOT}, .initial_ut_sec = 0, .gravitational_constant = -1}),
      std::invalid_argument
  );
  CHECK_THROWS_AS(
      Universe({.bodies = {ROOT}, .initial_ut_sec = 0, .gravitational_constant = infinity}),
      std::invalid_argument
  );
  CHECK_THROWS_AS(
      Universe({.bodies = {ROOT}, .initial_ut_sec = 0, .gravitational_constant = nan}),
      std::invalid_argument
  );
}

TEST_CASE("Universe ticks strictly forward in supplied simulation seconds") {
  Universe universe({.bodies = {ROOT}, .initial_ut_sec = 100});
  universe.tick(0);
  CHECK(universe.ut_sec() == 100);
  universe.tick(0.02);
  CHECK(universe.ut_sec() > 100);
  universe.tick(20);
  CHECK(universe.ut_sec() == Approx(120.02));
}

TEST_CASE("Universe rejects invalid ticks without changing UT") {
  Universe universe({.bodies = {ROOT}, .initial_ut_sec = 1});
  const double infinity = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_THROWS_AS(universe.tick(-1), std::invalid_argument);
  CHECK_THROWS_AS(universe.tick(infinity), std::invalid_argument);
  CHECK_THROWS_AS(universe.tick(nan), std::invalid_argument);
  CHECK_THROWS_AS(universe.tick(std::numeric_limits<double>::denorm_min()), std::invalid_argument);
  CHECK(universe.ut_sec() == 1);
  Universe near_limit({.bodies = {ROOT}, .initial_ut_sec = std::numeric_limits<double>::max()});
  CHECK_THROWS_AS(near_limit.tick(std::numeric_limits<double>::max()), std::invalid_argument);
  CHECK(near_limit.ut_sec() == std::numeric_limits<double>::max());
}

TEST_CASE("Sun and Hamswell form a deterministic typed scenario") {
  const BodyConfig sun{"Sun", 6e8, 286, 614 * 3600, {}};
  const BodyConfig hamswell{
      "Hamswell", 3e6, 9.8, 24 * 3600, BodyOrbitConfig{"Sun", 9.2e10, 0.015, 0, 0, 0}
  };
  Universe universe({.bodies = {hamswell, sun}});
  const auto at_epoch = universe.body_state("Hamswell", 0);
  CHECK(at_epoch.position.approx({9.2e10 * (1 - 0.015), 0}));
  CHECK(at_epoch.velocity.y > 0);
  const auto later = universe.body_state("Hamswell", 3600);
  CHECK(later.position.y > 0);
  CHECK(std::isfinite(later.position.x));
  universe.tick(3600);
  CHECK(universe.body_state("Hamswell", universe.ut_sec()).position.y == later.position.y);
}

TEST_CASE("Gravity queries use the selected primary and coordinate frame") {
  const Universe universe({.bodies = {ROOT, CHILD}});
  const auto root = universe.origin_id("root");
  const auto child = universe.origin_id("child");
  const flop::world::GravityField &gravity = universe;
  const auto root_gravity = gravity.acceleration_m_per_s2({{100, {{10, 0}, {}}, root}, {}, root});
  CHECK(root_gravity.x == Approx(-1.0));
  CHECK(root_gravity.y == Approx(0.0));
  const auto child_from_root =
      gravity.acceleration_m_per_s2({{100, {{5, 0}, {}}, root}, {}, child});
  const auto child_local =
      gravity.acceleration_m_per_s2({{100, {{0.5, 0}, {}}, child}, {0.5, 0}, child});
  CHECK(child_from_root.x == Approx(-4.0));
  CHECK(child_local.approx(child_from_root));
  CHECK_THROWS_AS(
      gravity.acceleration_m_per_s2({{100, {{}, {}}, child}, {}, child}), std::domain_error
  );
  CHECK_THROWS_AS(
      gravity.acceleration_m_per_s2({{100, {{1, 0}, {}}, {}}, {}, child}), std::invalid_argument
  );
}

TEST_CASE("Comoving frame steps retain precise differential gravity and snapshots") {
  const Universe universe({.bodies = {ROOT}});
  const auto root = universe.origin_id("root");
  const flop::orbit::OrbitState seed{0, {{1e12, 0}, {0, 1e-5}}, root};
  const flop::world::GravityPoint point{seed, {}, root};
  const auto delta = universe.differential_acceleration_m_per_s2(point, {1e-6, 0});
  CHECK(delta.x == Approx(2e-40).epsilon(1e-12).margin(0));
  flop::world::ComovingFrame frame(seed, {1e5, 1e5});
  const flop::world::CoordFrame &live = frame;
  CHECK_FALSE(live.last_step());
  const flop::orbit::UniversalPropagator orbit(100, seed);
  const auto committed = frame.advance(universe.orbital_origins(), {1, orbit.state_at(1), root});
  REQUIRE(committed);
  auto step = live.last_step();
  REQUIRE(step);
  CHECK(step->begin().origin.epoch == 0);
  CHECK(step->end().origin.epoch == 1);
  const auto acceleration = step->effective_acceleration_m_per_s2(0.5, {{1e-6, 0}, {}}, universe);
  CHECK(acceleration.x == Approx(2e-40).epsilon(1e-10).margin(0));
  CHECK_THROWS_AS(step->effective_acceleration_m_per_s2(2, {}, universe), std::invalid_argument);
}
