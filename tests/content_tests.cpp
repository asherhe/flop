#include <cstdlib>
#include <filesystem>

#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/material.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"

namespace {
using namespace flop::config;
namespace fs = std::filesystem;

TEST_CASE("Shipped catalogs, parts, saves, templates and materials load together") {
  const auto *override_root = std::getenv("FLOP_CONTENT_ROOT");
  const fs::path root(override_root ? override_root : FLOP_CONTENT_ROOT);
  const AssetResolver resolver(root);
  flop::world::UniverseConfig catalog;
  for (auto &definition : load_body_catalog(resolver))
    catalog.bodies.push_back(std::move(definition.physical));
  REQUIRE_FALSE(catalog.bodies.empty());
  catalog.resources = load_config<std::vector<flop::craft::ResourceTypeConfig>>(
      resolver, AssetPath("assets/resources.yaml")
  );
  REQUIRE_FALSE(catalog.resources.empty());
  REQUIRE_NOTHROW(resolver.resolve(flop::app::scene_save_path()));
  std::vector<flop::craft::PartTypeConfig> types;
  for (const auto &entry : fs::directory_iterator(root / "parts")) {
    if (entry.is_directory())
      types.push_back(load_part_type(resolver, entry.path().filename().string()));
  }
  REQUIRE_FALSE(types.empty());
  for (const std::string folder : {"materials", "spacecraft", "saves"}) {
    CAPTURE(folder);
    int count = 0;
    for (const auto &entry : fs::recursive_directory_iterator(root / folder)) {
      if (entry.path().extension() != ".yaml") continue;
      const AssetPath path("assets/" + entry.path().lexically_relative(root).generic_string());
      CAPTURE(path.address());
      if (folder == "materials") {
        REQUIRE_NOTHROW(load_config<MaterialConfig>(resolver, path));
      } else if (folder == "spacecraft") {
        CHECK_FALSE(load_craft_config(resolver, path, types).orbit);
      } else {
        auto crafts = load_save(resolver, path, types);
        REQUIRE_FALSE(crafts.empty());
        // Assembly resolves the parent bodies, resources and attachment graph.
        flop::world::Universe universe(catalog);
        for (auto &craft : crafts) {
          CAPTURE(craft.name);
          universe.add_craft(std::move(craft), types);
        }
      }
      ++count;
    }
    CHECK(count > 0);
  }
}
} // namespace
