#include <algorithm>
#include <string>
#include <string_view>

#include <catch2/catch_test_macros.hpp>
#include <yaml-cpp/yaml.h>

#include "flop/render/shaders/shader_embed.hpp"

TEST_CASE("The linked shader package contains reflected craft sprite variants") {
  using namespace flop::render::shaders;
  const auto manifest = embedded_manifest();
  constexpr std::string_view shader_id = "shader:craft/sprite";

  for (const std::string_view stage : {"vertex", "fragment"}) {
    for (const std::string_view format : {"spirv", "dxil"}) {
      CAPTURE(stage, format);
      const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
      const auto count = std::ranges::count_if(manifest, [&](const Entry &entry) {
        return entry.id == shader_id && entry.stage == stage && entry.format == format;
      });
      REQUIRE(count == (expected ? 1 : 0));
      if (!expected) continue;

      const auto &entry = *std::ranges::find_if(manifest, [&](const Entry &candidate) {
        return candidate.id == shader_id && candidate.stage == stage && candidate.format == format;
      });
      CHECK(entry.code != nullptr);
      CHECK(entry.size > 0);
      const auto reflection = YAML::Load(std::string(entry.reflection_json));
      REQUIRE(reflection.IsMap());
      CHECK(reflection["stage"].as<std::string>() == stage);
      CHECK(entry.uniform_buffers == (stage == "vertex" ? 1 : 0));
      CHECK(entry.samplers == (stage == "fragment" ? 1 : 0));
      if (format == "dxil") {
        CHECK(reflection["resources"].IsSequence());
      }
    }
  }
}
