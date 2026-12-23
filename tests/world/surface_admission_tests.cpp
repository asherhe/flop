#include <algorithm>
#include <numbers>
#include <ranges>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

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
  double day_length_sec = 100;
  double surface_gravity_m_per_s2 = 0.01;
  double half_extent_meters = 1;
  const std::vector<physics::PartColliders> geometry{
      {.polygons = {
           {{-half_extent_meters, -half_extent_meters},
            {half_extent_meters, -half_extent_meters},
            {half_extent_meters, half_extent_meters},
            {-half_extent_meters, half_extent_meters}}
       }}
  };
  TerrainProfile terrain{"Planet", radius_meters};
  Universe universe{{
      .bodies = {{"Planet", radius_meters, surface_gravity_m_per_s2, day_length_sec, {}}},
      .physics = {.enabled = true},
  }};

  CraftId add(
      double clearance_meters,
      Vec2d surface_velocity_m_per_s,
      bool resident = true,
      double longitude_rad = 0
  ) {
    const auto distance_meters =
        radius_meters + terrain.elevation(longitude_rad) + clearance_meters;
    const auto rotation_speed_m_per_s = 2 * std::numbers::pi * distance_meters / day_length_sec;
    const auto epoch_sec = universe.ut_sec();
    const auto angle_rad = longitude_rad + 2 * std::numbers::pi * epoch_sec / day_length_sec;
    const auto position_meters = Vec2d{distance_meters, 0}.rotate(angle_rad);
    const auto velocity_m_per_s =
        (surface_velocity_m_per_s + Vec2d{0, rotation_speed_m_per_s}).rotate(angle_rad);
    const auto id = universe.add_craft(
        {"Vehicle",
         craft::CraftOrbitState{"Planet", {position_meters, velocity_m_per_s}, epoch_sec},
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

TEST_CASE("A direct terrain impact does not repeatedly shorten the approach") {
  SurfaceFlight flight{
      .day_length_sec = 86400,
      .surface_gravity_m_per_s2 = 8,
      .half_extent_meters = 0.5,
  };
  const auto segment = GENERATE(28089, 5039);
  const auto longitude_rad = 2 * std::numbers::pi * (segment + 0.5) / flight.terrain.sample_count();
  const auto id = flight.add(25, {-100, 0}, false, longitude_rad);
  const auto result = UniverseTickAccess::tick(flight.universe, 0.3);
  REQUIRE_FALSE(result.blocked);
  CHECK(flight.universe.ut_sec() == 0.3);
  CHECK(flight.in_surface_frame(id));
  CHECK(std::ranges::count_if(result.candidates, &TimedEventCandidate::instant_ground) == 1);
  CHECK(
      std::ranges::count(
          result.candidates, TimedEventReason::coverage_limit, &TimedEventCandidate::reason
      ) <= 2
  );
}

TEST_CASE("Fast surface passes stay external until a steep approach strikes terrain") {
  SurfaceFlight flight;
  SECTION("shallow") {
    const auto id = flight.add(25, {0, 160});
    REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
    CHECK_FALSE(flight.in_surface_frame(id));
  }
  SECTION("steep") {
    const auto id = flight.add(25, {-140, 0}, false);
    const auto result = UniverseTickAccess::tick(flight.universe, 0.3);
    INFO((result.blocked ? result.blocked->detail : ""));
    REQUIRE_FALSE(result.blocked);
    CHECK(std::ranges::count_if(result.candidates, &TimedEventCandidate::instant_ground) == 1);
    CHECK(flight.in_surface_frame(id));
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

TEST_CASE("Nearby surface craft share static terrain across the longitude seam") {
  SurfaceFlight flight;
  const auto first = flight.add(20, {}, true, std::numbers::pi - 0.005);
  const auto second = flight.add(20, {}, true, -std::numbers::pi + 0.005);
  const auto result = UniverseTickAccess::tick(flight.universe, 0.004);
  REQUIRE_FALSE(result.blocked);
  const auto *shared = UniversePhysicsAccess::neighborhood(flight.universe, first);
  REQUIRE(shared);
  CHECK(shared == UniversePhysicsAccess::neighborhood(flight.universe, second));
  CHECK(shared->has_terrain());
  CHECK(flight.in_surface_frame(first));
  const auto grouping = std::ranges::find_if(result.facts, [](const TickFact &fact) {
    const auto *link = std::get_if<SurfaceGrouping>(&fact);
    return link && link->reason == SurfaceGrouping::Reason::proximity && !link->decline;
  });
  REQUIRE(grouping != result.facts.end());
  const auto &link = std::get<SurfaceGrouping>(*grouping);
  CHECK(link.first == first);
  CHECK(link.second == second);
  CHECK(link.distance_meters == Catch::Approx(100).margin(2));
}

TEST_CASE("Distant craft retain independent worlds over the same terrain body") {
  SurfaceFlight flight;
  const auto first = flight.add(20, {}, true, 0);
  const auto second = flight.add(20, {}, true, 0.3);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  const auto *left = UniversePhysicsAccess::neighborhood(flight.universe, first);
  const auto *right = UniversePhysicsAccess::neighborhood(flight.universe, second);
  REQUIRE(left);
  REQUIRE(right);
  REQUIRE(left->has_terrain());
  REQUIRE(right->has_terrain());
  CHECK(left->terrain_body() == right->terrain_body());
  CHECK(left != right);
}

TEST_CASE("A mandatory contact link can displace proximity in a bounded surface chain") {
  SurfaceFlight flight;
  std::vector<CraftId> chain;
  for (int index = 0; index < 21; ++index)
    chain.push_back(flight.add(33, {}, true, 0.047 * index));
  const auto result = UniverseTickAccess::tick(flight.universe, 0.004);
  REQUIRE_FALSE(result.blocked);
  CHECK(
      UniversePhysicsAccess::neighborhood(flight.universe, chain.front()) !=
      UniversePhysicsAccess::neighborhood(flight.universe, chain.back())
  );
  const auto declined = std::ranges::find_if(result.facts, [](const TickFact &fact) {
    const auto *link = std::get_if<SurfaceGrouping>(&fact);
    return link && link->reason == SurfaceGrouping::Reason::proximity &&
           link->decline == SurfaceGrouping::Decline::extent && link->extent_meters > 8000;
  });
  REQUIRE(declined != result.facts.end());
  const auto edge = std::get<SurfaceGrouping>(*declined);
  const auto mandatory =
      UniversePhysicsAccess::regroup_after_contact(flight.universe, edge.first, edge.second);
  REQUIRE_FALSE(mandatory.blocked);
  CHECK(
      UniversePhysicsAccess::neighborhood(flight.universe, edge.first) ==
      UniversePhysicsAccess::neighborhood(flight.universe, edge.second)
  );
  CHECK(
      UniversePhysicsAccess::neighborhood(flight.universe, chain.front()) !=
      UniversePhysicsAccess::neighborhood(flight.universe, chain.back())
  );
  CHECK(std::ranges::any_of(mandatory.facts, [&](const TickFact &fact) {
    const auto *link = std::get_if<SurfaceGrouping>(&fact);
    return link && link->reason == SurfaceGrouping::Reason::mandatory &&
           link->first == edge.first && link->second == edge.second && !link->decline;
  }));
}

TEST_CASE("Surface neighbors keep their world inside the proximity release band") {
  SurfaceFlight flight{.day_length_sec = 5000};
  const auto first = flight.add(32, {}, true, 0);
  const auto second = flight.add(32, {0, 10}, true, 0.050);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  const auto *shared = UniversePhysicsAccess::neighborhood(flight.universe, first);
  REQUIRE(shared);
  REQUIRE(shared == UniversePhysicsAccess::neighborhood(flight.universe, second));
  for (int i = 0; i < 30; ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.1).blocked);
    CHECK(shared == UniversePhysicsAccess::neighborhood(flight.universe, first));
    CHECK(shared == UniversePhysicsAccess::neighborhood(flight.universe, second));
  }
  const auto separation_meters = (flight.universe.sample_live_craft(first)->state.position -
                                  flight.universe.sample_live_craft(second)->state.position)
                                     .length();
  REQUIRE(separation_meters > 512);
  REQUIRE(separation_meters < 576);
  for (int i = 0; i < 60; ++i) {
    REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.1).blocked);
    if (UniversePhysicsAccess::neighborhood(flight.universe, first) !=
        UniversePhysicsAccess::neighborhood(flight.universe, second))
      break;
  }
  CHECK(
      UniversePhysicsAccess::neighborhood(flight.universe, first) !=
      UniversePhysicsAccess::neighborhood(flight.universe, second)
  );
}

TEST_CASE("A fast projectile keeps its external terrain sweep beside a surface resident") {
  SurfaceFlight flight;
  const auto lander = flight.add(33, {});
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  REQUIRE(flight.in_surface_frame(lander));
  const auto projectile = flight.add(25, {-1400, 1000}, false, 0.007);
  const auto result = UniverseTickAccess::tick(flight.universe, 0.06);
  INFO((result.blocked ? result.blocked->detail : ""));
  REQUIRE_FALSE(result.blocked);
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &candidate) {
    return candidate.craft_id == projectile && candidate.terrain_contact.has_value();
  }));
  CHECK(flight.in_surface_frame(projectile));
  CHECK(flight.in_surface_frame(lander));
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, lander)->has_terrain());
}

TEST_CASE("An arriving surface craft wakes its interaction target alone") {
  SurfaceFlight flight;
  const auto arrival = flight.add(20, {0, 8});
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  REQUIRE(flight.in_surface_frame(arrival));
  constexpr double target_longitude_rad = 0.00032;
  const auto target = flight.add(
      20 + flight.terrain.elevation(0) - flight.terrain.elevation(target_longitude_rad),
      {},
      false,
      target_longitude_rad
  );
  const auto parked = flight.add(33, {}, false, 0.009);
  const auto farther_parked = flight.add(33, {}, false, 0.055);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  CHECK(
      UniversePhysicsAccess::neighborhood(flight.universe, target) ==
      UniversePhysicsAccess::neighborhood(flight.universe, arrival)
  );
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, arrival)->has_terrain());
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(flight.universe, parked));
  CHECK_FALSE(UniversePhysicsAccess::neighborhood(flight.universe, farther_parked));
}

TEST_CASE("Ordinary interaction favors the suitable surface world over a larger comoving world") {
  SurfaceFlight flight;
  const auto visitor = flight.add(155, {});
  const auto companion = flight.add(168, {}, false);
  UniversePhysicsAccess::add(flight.universe, companion, flight.geometry, {5, 4, 0.6f, 0.6f});
  const auto lander = flight.add(20, {});
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  REQUIRE_FALSE(flight.in_surface_frame(visitor));
  REQUIRE(
      UniversePhysicsAccess::neighborhood(flight.universe, visitor) ==
      UniversePhysicsAccess::neighborhood(flight.universe, companion)
  );
  const auto *surface = UniversePhysicsAccess::neighborhood(flight.universe, lander);
  REQUIRE(surface);
  REQUIRE(surface->has_terrain());

  const auto encounter = UniversePhysicsAccess::admit_encounter(flight.universe, visitor, lander);
  REQUIRE_FALSE(encounter.blocked);
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, lander) == surface);
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, visitor) == surface);
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, companion) == surface);
  REQUIRE_FALSE(UniverseTickAccess::tick(flight.universe, 0.004).blocked);
  CHECK(UniversePhysicsAccess::neighborhood(flight.universe, lander)->has_terrain());
}

} // namespace
