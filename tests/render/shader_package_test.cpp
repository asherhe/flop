#include <algorithm>
#include <span>
#include <string_view>

#include <catch2/catch_test_macros.hpp>

#include "flop/render/shader/shader_embed.hpp"

namespace {
using namespace flop::render::shader;

constexpr std::string_view sprite_textures[] = {
    "albedo", "normal_map", "emission_map", "local_light"
};
constexpr std::string_view geometry_members[] = {"origin_viewport", "xy_axis"};
constexpr std::string_view lighting_members[] = {
    "sun_direction", "sun_color", "planet_shine_direction_and_spread", "planet_shine_color"
};

void check_buffer(
    const Entry &entry, std::string_view name, std::span<const std::string_view> names
) {
  REQUIRE(entry.uniform_buffers == 1);
  REQUIRE(entry.reflection.uniform_buffers.size() == 1);
  const auto &buffer = entry.reflection.uniform_buffers.front();
  CHECK(buffer.name == name);
  CHECK(buffer.slot == 0);
  CHECK(buffer.size == names.size() * 16);
  REQUIRE(buffer.members.size() == names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    CAPTURE(names[i]);
    const auto member = std::ranges::find(buffer.members, names[i], &ReflectedUniformMember::name);
    REQUIRE(member != buffer.members.end());
    CHECK(member->type == ScalarType::float32);
    CHECK(member->components == 4);
    CHECK(member->offset == i * 16);
    CHECK(member->size == 16);
  }
}
} // namespace

TEST_CASE("The linked shader package contains reflected craft sprite variants") {
  const auto manifest = embedded_manifest();

  for (const std::string_view shader_id : {"shader:craft/sprite", "shader:craft/lit_sprite"}) {
    const bool lit = shader_id == "shader:craft/lit_sprite";
    for (const std::string_view stage : {"vertex", "fragment"}) {
      for (const std::string_view format : {"spirv", "dxil"}) {
        CAPTURE(shader_id, stage, format);
        const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
        const auto matches = [&](const Entry &entry) {
          return entry.id == shader_id && entry.stage == stage && entry.format == format;
        };
        REQUIRE(std::ranges::count_if(manifest, matches) == (expected ? 1 : 0));
        if (!expected) continue;

        const auto &entry = *std::ranges::find_if(manifest, matches);
        CHECK(entry.code != nullptr);
        CHECK(entry.size > 0);
        if (stage == "vertex") {
          CHECK(entry.samplers == 0);
          CHECK(entry.reflection.textures.empty());
          check_buffer(entry, "SpriteGeometry", geometry_members);
        } else {
          const auto textures = entry.reflection.textures;
          const unsigned texture_count = lit ? 4 : 1;
          CHECK(entry.samplers == texture_count);
          REQUIRE(textures.size() == texture_count);
          for (unsigned slot = 0; slot < texture_count; ++slot) {
            const auto texture = std::ranges::find(textures, slot, &ReflectedTexture::slot);
            REQUIRE(texture != textures.end());
            CHECK(texture->name == sprite_textures[slot]);
          }
          if (lit) {
            check_buffer(entry, "SpriteLighting", lighting_members);
          } else {
            CHECK(entry.uniform_buffers == 0);
            CHECK(entry.reflection.uniform_buffers.empty());
          }
        }
      }
    }
  }
}
