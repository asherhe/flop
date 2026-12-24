#include <algorithm>
#include <string_view>

#include <catch2/catch_test_macros.hpp>

#include "flop/render/shader/shader_embed.hpp"

TEST_CASE("The linked shader package contains reflected craft sprite variants") {
  using namespace flop::render::shader;
  const auto manifest = embedded_manifest();
  constexpr std::string_view id = "shader:craft/lit_sprite";
  for (const std::string_view stage : {"vertex", "fragment"}) {
    const Entry *spirv = nullptr;
    const Entry *dxil = nullptr;
    for (const std::string_view format : {"spirv", "dxil"}) {
      CAPTURE(stage, format);
      const auto matches = [&](const Entry &entry) {
        return entry.id == id && entry.stage == stage && entry.format == format;
      };
      const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
      REQUIRE(std::ranges::count_if(manifest, matches) == (expected ? 1 : 0));
      if (!expected) continue;
      const auto &entry = *std::ranges::find_if(manifest, matches);
      REQUIRE(entry.code != nullptr);
      CHECK(entry.size > 0);
      CHECK_FALSE(entry.entrypoint.empty());
      CHECK(entry.reflection.uniform_buffers.size() == entry.uniform_buffers);
      CHECK(entry.reflection.textures.size() == entry.samplers);
      if (stage == "vertex") CHECK_FALSE(entry.reflection.uniform_buffers.empty());
      else {
        CHECK(entry.reflection.uniform_buffers.empty());
        REQUIRE(entry.reflection.textures.size() == 3);
        for (const std::string_view name : {"albedo", "emission_map", "lighting"})
          CHECK(std::ranges::count(entry.reflection.textures, name, &ReflectedTexture::name) == 1);
      }
      if (format == "spirv") spirv = &entry;
      else dxil = &entry;
    }
    REQUIRE(spirv);
    if (!dxil) continue;
    CHECK(spirv->samplers == dxil->samplers);
    CHECK(spirv->storage_textures == dxil->storage_textures);
    CHECK(spirv->storage_buffers == dxil->storage_buffers);
    REQUIRE(spirv->reflection.textures.size() == dxil->reflection.textures.size());
    for (const auto &texture : spirv->reflection.textures) {
      const auto match =
          std::ranges::find(dxil->reflection.textures, texture.slot, &ReflectedTexture::slot);
      REQUIRE(match != dxil->reflection.textures.end());
      CHECK(match->name == texture.name);
    }
    REQUIRE(spirv->reflection.uniform_buffers.size() == dxil->reflection.uniform_buffers.size());
    for (const auto &buffer : spirv->reflection.uniform_buffers) {
      const auto match = std::ranges::find(
          dxil->reflection.uniform_buffers, buffer.slot, &ReflectedUniformBuffer::slot
      );
      REQUIRE(match != dxil->reflection.uniform_buffers.end());
      REQUIRE(buffer.members.size() == match->members.size());
      for (std::size_t i = 0; i < buffer.members.size(); ++i) {
        const auto &a = buffer.members[i];
        const auto &b = match->members[i];
        CHECK(a.name == b.name);
        CHECK(a.type == b.type);
        CHECK(a.components == b.components);
        CHECK(a.offset == b.offset);
        CHECK(a.size == b.size);
        CHECK(buffer.size >= a.offset + a.size);
        CHECK(match->size >= b.offset + b.size);
      }
    }
  }
}
