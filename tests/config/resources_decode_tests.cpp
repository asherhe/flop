#include <filesystem>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/body.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/world/universe.hpp"

namespace {
using Catch::Matchers::ContainsSubstring;
using flop::config::AssetPath;
using flop::config::AssetResolver;
using flop::config::ConfigDecoder;
using flop::config::ConfigView;
using flop::config::load_config;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;

std::vector<ResourceTypeConfig> decode(std::string source) {
  return ConfigDecoder<std::vector<ResourceTypeConfig>>::decode(
      ConfigView(YAML::Load(source), "assets/resources.yaml")
  );
}

} // namespace

TEST_CASE("Resource decoder identifies invalid fields at their YAML locations") {
  CHECK_THROWS_WITH(
      decode("- {type: Fuel, name: Fuel, density: 0, flow: Stage}\n"),
      ContainsSubstring("[[0].density]")
  );
  CHECK_THROWS_WITH(
      decode("- {type: Fuel, name: Fuel, density: 1, flow: Pipe}\n"),
      ContainsSubstring("[[0].flow]")
  );
  CHECK_THROWS_WITH(
      decode(
          "- {type: Fuel, name: Fuel, density: 1, flow: None}\n"
          "- {type: Fuel, name: Fuel, density: 1, flow: Craft}\n"
      ),
      ContainsSubstring("[[1].type]")
  );
}
