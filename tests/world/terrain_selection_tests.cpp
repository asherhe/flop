#include <algorithm>
#include <ranges>
#include <variant>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/world/universe.hpp"

#include "support/part_plugin_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using namespace flop;
using namespace flop::world;
using flop::world::test::UniverseTickAccess;

CraftId add_craft(Universe &world, Vec2d position, Vec2d velocity) {
  const craft::CraftOrbitState state{"Ground", {position, velocity}, world.ut_sec()};
  const physics::PartColliders shape{.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}};
  return world.add_craft(
      {"Pod", state, {}, {{"Pod", "pod", "Pod", {}, 0, {}, {}}}},
      {{"Pod", "Pod", 10, true, {}, {}, shape}}
  );
}

TEST_CASE("Terrain limits a prefix before a later rapid craft encounter", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto falling = add_craft(world, {1020, 0}, {-100, 0});
  class CountSettlement final : public craft::plugin::PartPlugin {
  public:
    CountSettlement() : PartPlugin(true) {}
    void tick(craft::CraftContext &, const craft::plugin::StepState &) override { ++evaluations; }
    void settle_prepared(craft::CraftContext &, double seconds) override {
      ++settlements;
      duration = seconds;
    }
    int evaluations{};
    int settlements{};
    double duration{};
  };
  auto plugin = std::make_unique<CountSettlement>();
  const auto &counts = *plugin;
  auto &vehicle = *static_cast<CraftAccess &>(world).mutable_craft(falling);
  craft::test::PartPluginAccess::install(vehicle.part("pod"), std::move(plugin));
  (void)add_craft(world, {3000, 0}, {});
  (void)add_craft(world, {3400, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.5);
  REQUIRE(result.blocked);
  CHECK(result.blocked->reason == TickBlockReason::terrain_unresolved);
  CHECK(result.blocked->craft_id == falling);
  CHECK(world.ut_sec() > 0);
  CHECK(world.ut_sec() < 0.3);
  CHECK(counts.evaluations == 1);
  CHECK(counts.settlements == 1);
  CHECK(counts.duration == Catch::Approx(world.ut_sec()));
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == falling && event.reason == TimedEventReason::localized_collision &&
           event.body.has_value() && event.terrain_contact.has_value();
  }));
  CHECK(std::ranges::none_of(result.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact) || std::holds_alternative<WarpChanged>(fact);
  }));
}

TEST_CASE("Terrain already requiring attention blocks without repeating advancement", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}});
  const auto craft = add_craft(world, {990, 0}, {10, 0});
  for (int attempt = 0; attempt < 2; ++attempt) {
    const auto result = UniverseTickAccess::tick(world, 1);
    REQUIRE(result.blocked);
    CHECK(result.blocked->reason == TickBlockReason::terrain_unresolved);
    CHECK(result.blocked->craft_id == craft);
    CHECK(world.ut_sec() == 0);
    CHECK(result.facts.empty());
    CHECK(std::ranges::any_of(result.candidates, [](const TimedEventCandidate &event) {
      return event.reason == TimedEventReason::coverage_limit && event.ut_sec == 0;
    }));
  }
}

TEST_CASE("An instant craft impulse exposes a new terrain candidate", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {1040, 0}, {10, 0});
  const auto striker = add_craft(world, {1065, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.2);
  REQUIRE(result.blocked);
  CHECK(result.blocked->reason == TickBlockReason::terrain_unresolved);
  auto contacts = result.facts | std::views::filter([](const TickFact &fact) {
                    const auto *collision = std::get_if<PartCollision>(&fact);
                    return collision && collision->response == CollisionResponse::instant;
                  });
  CHECK(std::ranges::distance(contacts) == 1);
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return (event.craft_id == target || event.craft_id == striker) && event.body &&
           event.reason == TimedEventReason::localized_collision;
  }));
}

TEST_CASE("An outward impulse at a terrain limit exposes a new craft candidate", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto approaching = add_craft(world, {1020, 0}, {-100, 0});
  const auto peer = add_craft(world, {1100, 0}, {});
  REQUIRE(UniverseTickAccess::tick(world, 0.5).blocked);
  const auto before = world.sample_live_craft(approaching).value();
  UniverseTickAccess::install_seed(
      world,
      approaching,
      {world.ut_sec(),
       {before.state.position + Vec2d{0.001, 0}, {1000, 0}},
       before.output_origin_id}
  );
  UniverseTickAccess::publish_at_current_ut(world);
  const auto response = UniverseTickAccess::tick(world, 0.12);
  REQUIRE_FALSE(response.blocked);
  CHECK(std::ranges::any_of(response.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == approaching && event.peer == peer &&
           event.reason == TimedEventReason::localized_collision;
  }));
}

TEST_CASE("Equal-time contacts on one craft remain visible together", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {3000, 0}, {});
  const auto first = add_craft(world, {3000, 400}, {0, -1000});
  const auto second = add_craft(world, {3000, -400}, {0, 1000});
  const auto result = UniverseTickAccess::tick(world, 0.43);
  REQUIRE_FALSE(result.blocked);
  auto events =
      result.candidates | std::views::filter([&](const TimedEventCandidate &event) {
        return event.craft_id == target && event.reason == TimedEventReason::localized_collision;
      });
  REQUIRE(std::ranges::distance(events) == 2);
  CHECK((*events.begin()).peer == first);
  CHECK((*std::next(events.begin())).peer == second);
  CHECK((*events.begin()).ut_sec == (*std::next(events.begin())).ut_sec);
}

TEST_CASE("A current terrain contact stays visible with a rapid craft contact", "[terrain]") {
  Universe world({.bodies = {{"Ground", 1000, 0.001, 1e30, {}}}, .physics = {.enabled = true}});
  const auto target = add_craft(world, {990, 0}, {});
  const auto striker = add_craft(world, {992, 0}, {-1000, 0});
  const auto result = UniverseTickAccess::tick(world, 0.1);
  REQUIRE(result.blocked);
  CHECK(world.ut_sec() == 0);
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == target && event.body && event.terrain_contact && event.ut_sec == 0;
  }));
  CHECK(std::ranges::any_of(result.candidates, [&](const TimedEventCandidate &event) {
    return event.craft_id == target && event.peer == striker &&
           event.reason == TimedEventReason::localized_collision && event.ut_sec == 0;
  }));
  CHECK(std::ranges::none_of(result.facts, [](const TickFact &fact) {
    return std::holds_alternative<PartCollision>(fact);
  }));
}

} // namespace
