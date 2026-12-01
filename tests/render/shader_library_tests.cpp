#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/render/shader/registry.hpp"

namespace {
using namespace flop::render::shader;
constexpr unsigned char vertex_bytes[] = {1, 2};
constexpr unsigned char fragment_bytes[] = {3};
constexpr ReflectedTexture dxil_textures[] = {{"albedo", 0}};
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
     1,
     0,
     0,
     0,
     {dxil_textures, {}}},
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
  REQUIRE(entry.reflection.textures.size() == 1);
  CHECK(entry.reflection.textures.data() == dxil_textures);
  CHECK(shader.stage(Stage::fragment, ShaderFormat::spirv).reflection.textures.empty());
}

TEST_CASE("Shader library reports a missing shader") {
  ShaderRegistry registry{mock_manifest};
  CHECK_THROWS_AS(registry.find("missing.program"), std::out_of_range);
}

TEST_CASE("Shader library validates uniform reflection when loading a shader") {
  ReflectedUniformMember geometry{"origin_pixels", ScalarType::float32, 2, 0, 8};
  ReflectedUniformMember transform{"pixel_to_clip", ScalarType::float32, 4, 0, 16};
  ReflectedUniformBuffer buffers[] = {
      {"Camera", 0, 16, {&transform, 1}},
      {"QuadGeometry", 1, 16, {&geometry, 1}},
  };
  auto entry = mock_manifest[0];
  entry.uniform_buffers = 2;
  entry.reflection.uniform_buffers = buffers;

  SECTION("uniform slots come from reflection") {
    const ShaderRegistry registry{{&entry, 1}};
    const auto reflection =
        registry.find(entry.id).stage(Stage::vertex, ShaderFormat::spirv).reflection;
    REQUIRE(reflection.uniform_buffers.size() == 2);
    CHECK(reflection.uniform_buffers[0].slot == 0);
    CHECK(reflection.uniform_buffers[1].slot == 1);
  }
  SECTION("a mismatch in the uniform buffer count is rejected") {
    entry.uniform_buffers = 3;
    CHECK_THROWS_AS(ShaderRegistry({&entry, 1}), std::runtime_error);
  }
  SECTION("duplicate uniform slots are rejected") {
    buffers[1].slot = 0;
    CHECK_THROWS_AS(ShaderRegistry({&entry, 1}), std::runtime_error);
  }
  SECTION("a draw uniform that extends past its buffer is rejected") {
    geometry.offset = 12;
    CHECK_THROWS_AS(ShaderRegistry({&entry, 1}), std::runtime_error);
  }
}
