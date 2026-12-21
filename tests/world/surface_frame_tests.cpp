#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/math/utils.hpp"
#include "flop/world/terrain_profile.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using flop::world::test::UniversePhysicsAccess;
using flop::world::test::UniverseTickAccess;

constexpr double START_UT = 137;
constexpr double RADIUS_M = 100000;
constexpr double DAY_SEC = 1000;
constexpr double ROTATION_RATE = 2 * std::numbers::pi / DAY_SEC;
constexpr physics::WeldSettings WELD{20, 20, 0.7f, 0.7f};
const physics::PartColliders BOX{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};

// The elevation is a datum for the initial pose. No ground is installed.
struct Flight {
  double longitude_rad{0.37};
  double altitude_m{1500};
  double elevation_m{};
  bool generated_terrain{false};
  double horizontal_m_per_s{80};
  double vertical_m_per_s{6};
  double angle_rad{0.25};
  double spin_rad_per_s{0.4};
};

struct SurfaceFlight {
  TerrainProfile terrain{"Planet", RADIUS_M};
  Universe universe;
  CraftId anchor;
  std::optional<CraftId> distant;

  explicit SurfaceFlight(
      Flight starting = {}, double gravity = 8, bool controlled = true, int warp_steps = 0
  ) :
      universe(
          {.bodies = {{"Planet", RADIUS_M, gravity, DAY_SEC, {}}},
           .initial_ut_sec = START_UT,
           .physics = {.enabled = true}}
      ),
      anchor(add("flight", starting)) {
    const std::array geometry{BOX, BOX};
    UniversePhysicsAccess::enable(universe, anchor, anchor, geometry, WELD, {100, 10}, 4);
    if (controlled) REQUIRE(universe.open_control(anchor));
    if (warp_steps) {
      universe.submit(StepWarp{warp_steps});
      REQUIRE_FALSE(universe.step(StepRequest::service).blocked);
    }
  }

  CraftId add(std::string name, Flight start) {
    // Construct the initial world motion independently of the production transform.
    const double prime_meridian = START_UT * ROTATION_RATE;
    const double angle = prime_meridian + start.longitude_rad;
    const auto outward = Vec2d{std::cos(angle), std::sin(angle)};
    const double radius =
        RADIUS_M +
        (start.generated_terrain ? terrain.elevation(start.longitude_rad) : start.elevation_m) +
        start.altitude_m;
    const auto position = radius * outward;
    const auto velocity =
        start.vertical_m_per_s * outward +
        (start.horizontal_m_per_s + radius * ROTATION_RATE) * outward.perpendicular();
    constexpr double mass = 10;
    constexpr double half_spacing = 1.1;
    constexpr double inertia = 2 * mass * (2.0 / 3.0 + half_spacing * half_spacing);
    craft::CraftConfig config{
        std::move(name),
        craft::CraftOrbitState{"Planet", {position, velocity}, START_UT},
        {start.angle_rad + angle, (start.spin_rad_per_s + ROTATION_RATE) * inertia},
        {{"Pod",
          "pod",
          "Pod",
          {-half_spacing, 0},
          0,
          {{"right", "rear", "left"}},
          {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}},
         {"Pod", "rear", "Rear", {half_spacing, 0}, 0, {{"left", "pod", "right"}}, {}}},
        true
    };
    return universe.add_craft(
        std::move(config),
        {{"Pod",
          "Pod",
          mass,
          true,
          {{"left", {-half_spacing, 0}}, {"right", {half_spacing, 0}}},
          {},
          BOX}}
    );
  }

  void add_distant(Flight start) {
    distant = add("distant flight", start);
    const std::array geometry{BOX, BOX};
    UniversePhysicsAccess::add(universe, *distant, geometry, WELD);
  }

  void transfer(std::optional<std::string_view> body) {
    REQUIRE(UniversePhysicsAccess::transfer_frame(universe, anchor, body));
  }

  void tick() {
    const auto result = universe.step();
    REQUIRE_FALSE(result.blocked);
    REQUIRE(result.advanced);
  }

  [[nodiscard]] auto parts(CraftId id) const {
    const CoordFrameSnapshot parallel{{universe.ut_sec(), {}, universe.origin_id("Planet")}};
    return universe.sample_craft_parts(id, parallel);
  }

  [[nodiscard]] const auto &frame() const {
    return UniversePhysicsAccess::neighborhood(universe, anchor)->snapshot();
  }
};

void check_parts(
    const std::vector<CoordState> &actual,
    const std::vector<CoordState> &expected,
    double position,
    double velocity,
    double angle,
    double spin
) {
  REQUIRE(actual.size() == expected.size());
  for (std::size_t part = 0; part < actual.size(); ++part) {
    CAPTURE(part);
    CHECK(
        (actual[part].pose.position_meters - expected[part].pose.position_meters).length() <
        position
    );
    CHECK((actual[part].velocity_m_per_s - expected[part].velocity_m_per_s).length() < velocity);
    CHECK(
        std::abs(shortest_angle_delta(actual[part].pose.angle_rad, expected[part].pose.angle_rad)) <
        angle
    );
    CHECK(
        std::abs(
            actual[part].angular_velocity_rad_per_s - expected[part].angular_velocity_rad_per_s
        ) < spin
    );
  }
}

void check_flight(
    const SurfaceFlight &surface,
    CraftId id,
    const SurfaceFlight &flight,
    CraftId reference,
    double position,
    double velocity
) {
  CAPTURE(surface.universe.ut_sec(), id);
  REQUIRE(surface.universe.ut_sec() == flight.universe.ut_sec());
  const auto a = surface.universe.sample_live_craft(id).value().state;
  const auto b = flight.universe.sample_live_craft(reference).value().state;
  CHECK((a.position - b.position).length() < position);
  CHECK((a.velocity - b.velocity).length() < velocity);
  const auto &attitude = surface.universe.craft(id).newtonian();
  const auto &expected = flight.universe.craft(reference).newtonian();
  CHECK(std::abs(shortest_angle_delta(attitude.angle_rad(), expected.angle_rad())) < 0.004);
  CHECK(
      std::abs(attitude.angular_velocity_rad_per_s() - expected.angular_velocity_rad_per_s()) <
      0.002
  );
  CHECK(
      attitude.angular_momentum_kg_m2_per_s() ==
      Catch::Approx(expected.angular_momentum_kg_m2_per_s()).margin(0.02)
  );
  check_parts(surface.parts(id), flight.parts(reference), position, velocity, 0.004, 0.002);
}

} // namespace

TEST_CASE("Spinning free flight agrees in surface and comoving neighborhoods", "[surface-frame]") {
  SurfaceFlight flight({}, 8, true, 4);
  SurfaceFlight surface({}, 8, true, 4);
  const auto session = surface.universe.session_for_craft(surface.anchor);
  REQUIRE(surface.universe.warp().warp == 20);
  surface.transfer("Planet");
  CHECK(surface.frame().angular_velocity_rad_per_s == Catch::Approx(ROTATION_RATE));
  check_parts(
      surface.parts(surface.anchor),
      flight.parts(flight.anchor),
      0.00002,
      0.00002,
      0.000002,
      0.000002
  );

  for (int step = 0; step < 18; ++step) {
    surface.tick();
    flight.tick();
    if ((step + 1) % 3 == 0) {
      check_flight(surface, surface.anchor, flight, flight.anchor, 0.22, 0.065);
      const auto before = surface.parts(surface.anchor);
      surface.transfer({});
      check_parts(surface.parts(surface.anchor), before, 0.00002, 0.00002, 0.000002, 0.000002);
      if (step + 1 != 18) {
        surface.transfer("Planet");
        check_parts(surface.parts(surface.anchor), before, 0.00002, 0.00002, 0.000002, 0.000002);
      }
    }
  }
  CHECK(surface.universe.ut_sec() - START_UT == Catch::Approx(6));
  CHECK(surface.frame().angular_velocity_rad_per_s == 0);
  CHECK(surface.universe.session_for_craft(surface.anchor) == session);
  for (int step = 0; step < 3; ++step) {
    surface.tick();
    flight.tick();
  }
  CHECK(surface.universe.ut_sec() - START_UT == Catch::Approx(7));
  check_flight(surface, surface.anchor, flight, flight.anchor, 0.22, 0.065);
}

TEST_CASE(
    "A long surface group recenters when its distant craft passes four kilometers",
    "[surface-frame]"
) {
  SurfaceFlight flight;
  SurfaceFlight surface;
  const Flight distant{.longitude_rad = 0.4075, .horizontal_m_per_s = 100};
  surface.add_distant(distant);
  flight.add_distant(distant);
  surface.transfer("Planet");
  const auto fixed_origin = [](const CoordFrameSnapshot &frame) {
    return frame.origin_offset_meters.rotate(-frame.orientation_rad);
  };
  const auto original = fixed_origin(surface.frame());
  bool recentered = false;
  for (int step = 0; step < 240; ++step) {
    const auto *world = UniversePhysicsAccess::neighborhood(surface.universe, surface.anchor);
    const auto before = world->part_state(*surface.distant, 1).pose.position_meters.length();
    surface.tick();
    flight.tick();
    if (!recentered && (fixed_origin(surface.frame()) - original).length() > 1) {
      CAPTURE(step, before);
      CHECK(before > 3995);
      CHECK(before <= 4000);
      const auto after = world->part_state(*surface.distant, 1).pose.position_meters.length();
      CHECK(after < 2100);
      check_flight(surface, *surface.distant, flight, *flight.distant, 0.09, 0.055);
      recentered = true;
    }
  }
  REQUIRE(recentered);
  check_flight(surface, surface.anchor, flight, flight.anchor, 0.09, 0.055);
  check_flight(surface, *surface.distant, flight, *flight.distant, 0.09, 0.055);
  const auto before = surface.parts(*surface.distant);
  surface.transfer({});
  check_parts(surface.parts(*surface.distant), before, 0.00055, 0.00005, 0.000002, 0.000002);
}

TEST_CASE(
    "A discarded surface solve restores the frame before a shorter retry", "[surface-frame]"
) {
  SurfaceFlight surface;
  surface.add_distant({.longitude_rad = 0.40934, .horizontal_m_per_s = 100});
  surface.transfer("Planet");
  auto &local = UniversePhysicsAccess::resident(surface.universe, surface.anchor);
  const auto initial = surface.frame();
  const auto before = surface.parts(*surface.distant);
  const auto saved = local.world.save_for_rollback();
  PhysicsManager::NeighborhoodStep speculative;
  REQUIRE_FALSE(local.prepare(surface.universe, speculative, START_UT + 0.2, false, {}));
  speculative.frame_step->limit_to(START_UT + 0.16);
  CHECK(
      speculative.frame_step->snapshot_at(START_UT + 0.08)->orientation_rad ==
      Catch::Approx((START_UT + 0.08) * ROTATION_RATE)
  );
  local.collect_inputs(surface.universe, speculative);
  (void)local.solve(surface.universe, speculative, true);
  REQUIRE(local.world.recenter_offset(SurfaceFrame::RECENTER_METERS).length() > 1000);
  REQUIRE(surface.frame().origin.epoch > surface.universe.ut_sec());

  local.world.restore(saved);
  CHECK(surface.frame().origin == initial.origin);
  CHECK(surface.frame().orientation_rad == initial.orientation_rad);
  CHECK(surface.frame().angular_velocity_rad_per_s == initial.angular_velocity_rad_per_s);
  CHECK(surface.frame().origin_offset_meters == initial.origin_offset_meters);
  CHECK(surface.frame().origin_offset_velocity_m_per_s == initial.origin_offset_velocity_m_per_s);
  check_parts(surface.parts(*surface.distant), before, 1e-12, 1e-12, 1e-12, 1e-12);

  REQUIRE_FALSE(UniverseTickAccess::tick(surface.universe, 1.0 / 60).blocked);
  CHECK(surface.frame().origin.epoch == surface.universe.ut_sec());
  CHECK(surface.frame()
            .origin_offset_meters.rotate(-surface.frame().orientation_rad)
            .approx(initial.origin_offset_meters.rotate(-initial.orientation_rad), 0, 1e-9));
}

TEST_CASE(
    "A replacement surface frame rejects the previous frame's prepared step", "[surface-frame]"
) {
  SurfaceFlight flight;
  flight.transfer("Planet");
  const auto prepare = [&] {
    auto &local = UniversePhysicsAccess::resident(flight.universe, flight.anchor);
    return std::get<SurfaceFrame>(local.frame).prepare_step(START_UT + 0.1);
  };
  auto stale = prepare();
  flight.transfer({});
  flight.transfer("Planet");

  auto &replacement =
      std::get<SurfaceFrame>(UniversePhysicsAccess::resident(flight.universe, flight.anchor).frame);
  REQUIRE(replacement.snapshot().origin.epoch == START_UT);
  CHECK_THROWS_AS(
      (void)replacement.finish_step(std::move(stale), flight.universe.orbital_origins(), {}),
      std::invalid_argument
  );
  CHECK(replacement.snapshot().origin.epoch == START_UT);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.1).blocked);
  CHECK(flight.frame().origin.epoch == Catch::Approx(START_UT + 0.1));
}

TEST_CASE(
    "An out-of-range surface transfer leaves the whole neighborhood intact", "[surface-frame]"
) {
  SurfaceFlight flight(
      {.horizontal_m_per_s = physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S + 40}
  );
  const auto before = flight.parts(flight.anchor);
  const auto *owner = UniversePhysicsAccess::neighborhood(flight.universe, flight.anchor);
  CHECK_FALSE(UniversePhysicsAccess::transfer_frame(flight.universe, flight.anchor, "Planet"));
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, flight.anchor) == owner);
  check_parts(flight.parts(flight.anchor), before, 1e-12, 1e-12, 1e-12, 1e-12);
  flight.tick();
}

TEST_CASE(
    "A clear compound group coasts with inertial spin in a surface frame", "[surface-frame]"
) {
  SurfaceFlight surface({}, 8, false);
  REQUIRE(UniversePhysicsAccess::return_to_rails_for_warp(surface.universe));
  const auto neighbor = surface.add("neighbor", {.altitude_m = 1505});
  const auto admission =
      UniversePhysicsAccess::admit_encounter(surface.universe, surface.anchor, neighbor);
  REQUIRE_FALSE(admission.blocked);
  const auto *world = UniversePhysicsAccess::neighborhood(surface.universe, surface.anchor);
  REQUIRE(world);
  REQUIRE(world->contains(neighbor));
  REQUIRE(world->representation() == CollisionRepresentation::compound);
  surface.transfer("Planet");
  const auto tick = UniverseTickAccess::tick(surface.universe, 0.2);
  REQUIRE_FALSE(tick.blocked);
  CHECK(surface.universe.ut_sec() == Catch::Approx(START_UT + 0.2));
  world = UniversePhysicsAccess::neighborhood(surface.universe, surface.anchor);
  REQUIRE(world);
  REQUIRE(world->contains(neighbor));
  CHECK(world->last_world_steps() == 0);
  CHECK(world->snapshot().angular_velocity_rad_per_s == Catch::Approx(ROTATION_RATE));

  const CoordFrameSnapshot parallel{
      {surface.universe.ut_sec(), {}, surface.universe.origin_id("Planet")}
  };
  const auto into_parallel =
      CoordTransform::between(surface.universe.orbital_origins(), world->snapshot(), parallel);
  for (const auto id : {surface.anchor, neighbor}) {
    auto solved = world->part_states(id);
    for (auto &part : solved)
      part = into_parallel.transform_state(part);
    check_parts(solved, surface.parts(id), 0.00002, 0.00002, 0.000002, 0.000002);
  }
}

TEST_CASE("Body-relative flight fixture starts above generated terrain", "[terrain]") {
  Flight start;
  start.longitude_rad = 0.37;
  start.altitude_m = 45;
  start.generated_terrain = true;
  start.horizontal_m_per_s = 12;
  start.vertical_m_per_s = -3;
  start.angle_rad = 0.4;
  start.spin_rad_per_s = -0.2;
  SurfaceFlight scenario(start, 6, true, 4);
  const auto motion = scenario.universe.sample_live_craft(scenario.anchor).value().state;
  const double radius = motion.position.length();
  CHECK(
      radius - RADIUS_M - scenario.terrain.elevation(start.longitude_rad) ==
      Catch::Approx(start.altitude_m).margin(1e-8)
  );
  const auto outward = motion.position / radius;
  CHECK(motion.velocity.dot(outward) == Catch::Approx(start.vertical_m_per_s).margin(1e-8));
  CHECK(
      motion.velocity.dot(outward.perpendicular()) - radius * ROTATION_RATE ==
      Catch::Approx(start.horizontal_m_per_s).margin(1e-8)
  );
  const auto &attitude = scenario.universe.craft(scenario.anchor).newtonian();
  CHECK(
      attitude.angle_rad() ==
      Catch::Approx(start.angle_rad + START_UT * ROTATION_RATE + start.longitude_rad)
  );
  CHECK(
      attitude.angular_velocity_rad_per_s() == Catch::Approx(start.spin_rad_per_s + ROTATION_RATE)
  );
  bool found_valley = false;
  for (int i = 0; i < 1000; ++i) {
    const double candidate = i * 0.00002;
    if (scenario.terrain.elevation(candidate) < -0.1) {
      start.longitude_rad = candidate;
      start.altitude_m = 0.01;
      SurfaceFlight valley(start, 6, false, 0);
      const auto valley_motion = valley.universe.sample_live_craft(valley.anchor).value().state;
      CHECK(valley_motion.position.length() < RADIUS_M);
      CHECK(
          valley_motion.position.length() - RADIUS_M - valley.terrain.elevation(candidate) ==
          Catch::Approx(start.altitude_m).margin(1e-8)
      );
      found_valley = true;
      break;
    }
  }
  CHECK(found_valley);
  CHECK(scenario.universe.session_for_craft(scenario.anchor));
  CHECK(scenario.universe.warp().warp == 20);
}
