#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/render/shader/registry.hpp"

namespace {
using namespace flop::render::shader;
constexpr unsigned char vertex_bytes[] = {1, 2};
constexpr unsigned char fragment_bytes[] = {3};
constexpr Entry mock_manifest[] = {
    {"mock.program", "vertex", "spirv", "vertex", vertex_bytes, sizeof(vertex_bytes), 0, 0, 0, 0},
    {"mock.program",
     "fragment",
     "spirv",
     "fragment",
     fragment_bytes,
     sizeof(fragment_bytes),
     0,
     0,
     0,
     0},
    {"mock.program",
     "fragment",
     "dxil",
     "fragment",
     fragment_bytes,
     sizeof(fragment_bytes),
     0,
     0,
     0,
     0},
    {"other.program", "vertex", "dxil", "vertex", vertex_bytes, sizeof(vertex_bytes), 0, 0, 0, 0},
};
} // namespace

TEST_CASE("Shader library selects entries by ID, stage, and format") {
  ShaderRegistry registry{mock_manifest};
  REQUIRE(registry.contains("mock.program"));
  REQUIRE_FALSE(registry.contains("missing.program"));
  const auto &shader = registry.find("mock.program");
  CHECK_THROWS_AS(shader.stage(Stage::vertex, ShaderFormat::dxil), std::out_of_range);
  const auto &entry = shader.stage(Stage::fragment, ShaderFormat::dxil);
  REQUIRE(entry.code == fragment_bytes);
  REQUIRE(entry.entrypoint == "fragment");
}

TEST_CASE("Shader library reports a missing shader") {
  ShaderRegistry registry{mock_manifest};
  CHECK_THROWS_AS(registry.find("missing.program"), std::out_of_range);
}
