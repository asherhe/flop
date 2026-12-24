#include <fstream>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/save.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/world/universe.hpp"

#include "support/temp_directory.hpp"

using namespace flop::config;

TEST_CASE("Saved balances override defaults while preserving capacity and orbit") {
  const flop::test::TempDirectory temp;
  const AssetResolver resolver(temp.path());
  {
    std::ofstream file(temp.path() / "save.yaml");
    file << R"(craft:
  - name: Probe
    orbit: {parent: Root, pos: {x: 10000, y: 1}, vel: {x: 2, y: 30}, t0: 5}
    rotation: {angle: 0, momentum: 0}
    parts:
      - type: Tank
        id: tank
        name: Tank
        transform: {pos: {x: 0, y: 0}, rot: 0}
        attachments: []
        plugins: [{id: store, definition: fuel, amount: {Fuel: 7}, priority: {Fuel: 3}}]
)";
    file.close();
    REQUIRE(file.good());
  }
  std::vector types{ConfigDecoder<flop::craft::PartTypeConfig>::decode(ConfigView(
      YAML::Load(R"(
name: Tank
mass: 1
crossfeed: true
aero: {axis: {x: 0, y: 1}, axial_front: 0, axial_rear: 0, transverse: 0, application_point: {x: 0, y: 0}, angular_damping: 0}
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
  const auto *container = craft.part("tank").get_plugin<flop::craft::plugin::ResourcePlugin>();
  REQUIRE(container);
  const auto *slot = container->find_slot("Fuel");
  REQUIRE(slot);
  CHECK(slot->max_amount_units == 12);
  CHECK(slot->amount_units == 7);
  CHECK(slot->priority == 3);
  CHECK(craft.orbit_state().state.position.x == 10000);
  CHECK(craft.orbit_state().state.velocity.y == 30);
  CHECK(craft.orbit_state().epoch == 5);
}

TEST_CASE("A save rejects a craft that omits its orbit") {
  const flop::test::TempDirectory temp;
  {
    std::ofstream file(temp.path() / "no_orbit.yaml");
    file << "craft:\n  - name: Template\n    rotation: {angle: 0, momentum: 0}\n    parts: []\n";
    file.close();
    REQUIRE(file.good());
  }
  const AssetResolver resolver(temp.path());
  CHECK_THROWS_WITH(
      load_save(resolver, AssetPath("assets/no_orbit.yaml"), {}),
      Catch::Matchers::ContainsSubstring("must state its orbit")
  );
}
