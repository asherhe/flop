#include <cstdlib>
#include <filesystem>

#include <catch2/catch_test_macros.hpp>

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
  REQUIRE_FALSE(load_body_catalog(resolver).empty());
  REQUIRE_FALSE(
      load_config<std::vector<flop::craft::ResourceTypeConfig>>(
          resolver, AssetPath("assets/resources.yaml")
      )
          .empty()
  );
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
        REQUIRE_FALSE(load_save(resolver, path, types).empty());
      }
      ++count;
    }
    CHECK(count > 0);
  }
}
} // namespace
