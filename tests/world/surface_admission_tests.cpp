#include <algorithm>
#include <numbers>
#include <ranges>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/world/terrain_profile.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using test::UniversePhysicsAccess;
using test::UniverseTickAccess;

struct SurfaceFlight {
  static constexpr double radius_meters = 10000;
  static constexpr double day_length_sec = 100;
  const std::vector<physics::PartColliders> geometry{
      {.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}
  };
  TerrainProfile terrain{"Planet", radius_meters};
  Universe universe{{
      .bodies = {{"Planet", radius_meters, 0.01, day_length_sec, {}}},
      .physics = {.enabled = true},
  }};

  CraftId add(double clearance_meters, Vec2d surface_velocity_m_per_s, bool resident = true) {
    const auto distance_meters = radius_meters + terrain.elevation(0) + clearance_meters;
    const auto rotation_speed_m_per_s = 2 * std::numbers::pi * distance_meters / day_length_sec;
    const auto id = universe.add_craft(
        {"Vehicle",
         craft::CraftOrbitState{
             "Planet",
             {{distance_meters, 0}, surface_velocity_m_per_s + Vec2d{0, rotation_speed_m_per_s}},
             0
         },
         {},
         {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
        {{"Pod", "Pod", 10, true, {}, {}, geometry.front()}}
    );
    if (resident)
      UniversePhysicsAccess::enable(universe, id, id, geometry, {5, 4, 0.6f, 0.6f}, {100, 10}, 4);
    return id;
  }

  bool in_surface_frame(CraftId id) {
    const auto *world = UniversePhysicsAccess::neighborhood(universe, id);
    return world && std::holds_alternative<SurfaceFrame>(
                        UniversePhysicsAccess::resident(universe, id).frame
                    );
  }
};

TEST_CASE("Surface admission follows low slow motion including corotating hover") {
  SurfaceFlight flight;
  Vec2d velocity_m_per_s;
  SECTION("descending") {
    velocity_m_per_s = {-12, 0};
  }
  SECTION("hovering") {
    velocity_m_per_s = {};
  }
  const auto id = flight.add(33, velocity_m_per_s);
  REQUIRE(flight.universe.sample_live_craft(id)->state.velocity.length() > 600);
  const auto result = UniverseTickAccess::tick(flight.universe, 0.004);
  REQUIRE_FALSE(result.blocked);
  REQUIRE(flight.in_surface_frame(id));
  const auto fact = std::ranges::find_if(result.facts, [](const TickFact &item) {
    const auto *admission = std::get_if<SurfaceAdmission>(&item);
    return admission && admission->decision == SurfaceAdmission::Decision::enter;
  });
  REQUIRE(fact != result.facts.end());
  CHECK(
      std::get<SurfaceAdmission>(*fact).surface_speed_m_per_s ==
      Catch::Approx(velocity_m_per_s.length()).margin(0.01)
  );
  CHECK(flight.universe.warp().warp == 1);
}

TEST_CASE("Surface eligibility leaves a passive hover without an assembly") {
  SurfaceFlight flight;
  const auto id = flight.add(30, {}, false);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.01).blocked);
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(flight.universe, id));
}

TEST_CASE("Fast surface passes remain external while terrain limits a steep approach") {
  SurfaceFlight flight;
  SECTION("shallow") {
    const auto id = flight.add(25, {0, 160});
    REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
    CHECK_FALSE(flight.in_surface_frame(id));
  }
  SECTION("steep") {
    const auto id = flight.add(25, {-140, 0}, false);
    const auto result = UniverseTickAccess::tick(flight.universe, 0.3);
    REQUIRE(result.blocked);
    CHECK(result.blocked->reason == TickBlockReason::terrain_unresolved);
    CHECK(std::ranges::any_of(result.candidates, [](const auto &candidate) {
      return candidate.reason == TimedEventReason::localized_collision &&
             candidate.terrain_contact.has_value();
    }));
    CHECK_FALSE(flight.in_surface_frame(id));
  }
}

TEST_CASE("Prepared braking opens surface admission during the same interval") {
  SurfaceFlight flight;
  const auto id = flight.add(38, {-57, 0});
  (*flight.universe.crafts().begin()).newtonian().apply_force_at_part(0, {}, {4000, 0});
  const auto result = UniverseTickAccess::tick(flight.universe, 0.012);
  REQUIRE_FALSE(result.blocked);
  REQUIRE(flight.in_surface_frame(id));
  CHECK(std::ranges::any_of(result.candidates, [](const TimedEventCandidate &candidate) {
    return candidate.reason == TimedEventReason::admission_opportunity && candidate.ut_sec > 0;
  }));
}

TEST_CASE("Surface admission hysteresis retains a departing craft inside the release band") {
  SurfaceFlight flight;
  const auto id = flight.add(38, {54, 0});
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  REQUIRE(flight.in_surface_frame(id));

  (*flight.universe.crafts().begin()).newtonian().apply_force_at_part(0, {}, {1000, 0});
  const auto result = UniverseTickAccess::tick(flight.universe, 0.03);
  REQUIRE_FALSE(result.blocked);
  CHECK(flight.in_surface_frame(id));
  CHECK(std::ranges::none_of(result.facts, [](const TickFact &fact) {
    const auto *admission = std::get_if<SurfaceAdmission>(&fact);
    return admission && admission->decision == SurfaceAdmission::Decision::release;
  }));
}

TEST_CASE("An oversized surface group remains external with terrain forecasting") {
  SurfaceFlight flight;
  const auto anchor = flight.add(33, {});
  const auto distant = flight.add(8400, {}, false);
  UniversePhysicsAccess::add(flight.universe, distant, flight.geometry, {5, 4, 0.6f, 0.6f});
  const auto result = UniverseTickAccess::tick(flight.universe, 0.004);
  REQUIRE_FALSE(result.blocked);
  CHECK_FALSE(flight.in_surface_frame(anchor));
  CHECK(std::ranges::any_of(result.facts, [](const TickFact &fact) {
    const auto *admission = std::get_if<SurfaceAdmission>(&fact);
    return admission && admission->decision == SurfaceAdmission::Decision::refuse &&
           admission->extent_meters > 8000;
  }));
}

} // namespace
