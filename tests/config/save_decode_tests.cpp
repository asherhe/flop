#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/save.hpp"
#include "flop/world/universe.hpp"

using namespace flop::config;

TEST_CASE("Saved balances override defaults while preserving capacity and orbit") {
  const AssetResolver resolver(FLOP_FIXTURES "/decoder");
  std::vector types{ConfigDecoder<flop::craft::PartTypeConfig>::decode(ConfigView(
      YAML::Load(R"(
name: Tank
mass: 1
crossfeed: true
attachment_nodes: []
plugins: [{id: fuel, type: ResourceContainerPlugin, max_amount: {Fuel: 12}, amount: {Fuel: 1}}]
)"),
      "assets/parts/Tank/Tank.yaml"
  ))};
  types.front().type_id = "Tank";
  const auto saved = load_save(resolver, AssetPath("assets/save.yaml"), types);
  REQUIRE(saved.size() == 1);
  REQUIRE(saved.front().plugins_resolved);
  REQUIRE(saved.front().persistent_instance);
  const flop::world::Universe universe(
      {.bodies = {{"Root", 1000, 10, 86400, {}}},
       .resources = {{"Fuel", "Fuel", 1, flop::craft::ResourceFlow::stage}}}
  );
  const flop::craft::Craft craft(saved.front(), universe, types);
  const auto &balance =
      std::get<flop::craft::plugin::ResourceConfig>(craft.part("tank").plugins.at(0).values);
  CHECK(balance.max_amount_units.at("Fuel") == 12);
  CHECK(balance.amount_units.at("Fuel") == 7);
  CHECK(balance.priority.at("Fuel") == 3);
  CHECK(craft.orbit_state().state.position.x == 10000);
  CHECK(craft.orbit_state().state.velocity.y == 30);
  CHECK(craft.orbit_state().epoch == 5);
}

TEST_CASE("A save rejects a craft that omits its orbit") {
  const AssetResolver resolver(FLOP_FIXTURES "/decoder");
  CHECK_THROWS_WITH(
      load_save(resolver, AssetPath("assets/no_orbit.yaml"), {}),
      Catch::Matchers::ContainsSubstring("must state its orbit")
  );
}
