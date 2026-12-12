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
struct UniformMember {
  std::string_view name;
  unsigned components{4};
};
constexpr UniformMember camera_members[] = {{"pixel_to_clip"}};
constexpr UniformMember geometry_members[] = {{"origin_pixels", 2}, {"xy_axis"}};
constexpr UniformMember normal_members[] = {{"origin_pixels", 2}, {"xy_axis"}, {"rotation"}};
constexpr UniformMember particle_members[] = {{"origin_pixels", 2}, {"xy_axis"}, {"color"}};
constexpr UniformMember light_members[] = {
    {"center_radii"}, {"falloff_z_offset", 2}, {"light_color"}
};
constexpr UniformMember map_shape_members[] = {{"bounds"}, {"silhouette", 3}, {"shape_color"}};
constexpr UniformMember ui_sprite_members[] = {
    {"bounds"}, {"uv_rect"}, {"tint"}, {"rotation_axes"}, {"white_opacity", 1}
};
constexpr UniformMember lighting_members[] = {
    {"sun_direction"}, {"sun_color"}, {"planet_shine_direction_and_spread"}, {"planet_shine_color"}
};

unsigned check_buffer(
    const Entry &entry, std::string_view name, std::span<const UniformMember> members
) {
  const auto buffers = entry.reflection.uniform_buffers;
  const auto buffer = std::ranges::find(buffers, name, &ReflectedUniformBuffer::name);
  REQUIRE(buffer != buffers.end());
  CHECK(buffer->slot < entry.uniform_buffers);
  const auto padded_size = members.size() * 16;
  const auto trailing_padding = 16 - members.back().components * sizeof(float);
  CHECK(buffer->size == (entry.format == "spirv" ? padded_size - trailing_padding : padded_size));
  REQUIRE(buffer->members.size() == members.size());
  for (std::size_t i = 0; i < members.size(); ++i) {
    const auto &[member_name, components] = members[i];
    CAPTURE(member_name);
    const auto member =
        std::ranges::find(buffer->members, member_name, &ReflectedUniformMember::name);
    REQUIRE(member != buffer->members.end());
    CHECK(member->type == ScalarType::float32);
    CHECK(member->components == components);
    CHECK(member->offset == i * 16);
    CHECK(member->size == components * sizeof(float));
  }
  return buffer->slot;
}
} // namespace

TEST_CASE("Scene geometry shaders use one shared vertex camera uniform") {
  struct GeometryShader {
    std::string_view id, buffer;
    std::span<const UniformMember> members;
  };
  const GeometryShader shaders[] = {
      {"shader:craft/sprite", "SpriteGeometry", geometry_members},
      {"shader:craft/lit_sprite", "SpriteGeometry", geometry_members},
      {"shader:craft/normal", "NormalGeometry", normal_members},
      {"shader:particle", "ParticleGeometry", particle_members},
      {"shader:point_light", "LightGeometry", light_members},
      {"shader:map/shape", "MapShape", map_shape_members},
      {"shader:ui/sprite", "UiSprite", ui_sprite_members},
  };
  const auto manifest = embedded_manifest();
  for (const auto &shader : shaders) {
    for (const std::string_view format : {"spirv", "dxil"}) {
      CAPTURE(shader.id, format);
      const auto matches = [&](const Entry &entry) {
        return entry.id == shader.id && entry.stage == "vertex" && entry.format == format;
      };
      const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
      REQUIRE(std::ranges::count_if(manifest, matches) == (expected ? 1 : 0));
      if (!expected) continue;

      const auto &entry = *std::ranges::find_if(manifest, matches);
      CHECK(entry.uniform_buffers == 2);
      CHECK(entry.reflection.uniform_buffers.size() == 2);
      const auto geometry_slot = check_buffer(entry, shader.buffer, shader.members);
      const auto camera_slot = check_buffer(entry, "Camera", camera_members);
      CHECK(geometry_slot != camera_slot);
    }
  }
}

TEST_CASE("The UI sprite shader binds the atlas to its fragment stage") {
  const auto manifest = embedded_manifest();
  for (const std::string_view format : {"spirv", "dxil"}) {
    CAPTURE(format);
    const auto fragment = std::ranges::find_if(manifest, [&](const Entry &entry) {
      return entry.id == "shader:ui/sprite" && entry.stage == "fragment" && entry.format == format;
    });
    const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
    REQUIRE((fragment != manifest.end()) == expected);
    if (!expected) continue;
    CHECK(fragment->samplers == 1);
    const auto textures = fragment->reflection.textures;
    REQUIRE(textures.size() == 1);
    CHECK(textures.front().name == "atlas");
    CHECK(textures.front().slot == 0);
  }
}

TEST_CASE("The map trajectory shader uses the shared camera binding") {
  const auto manifest = embedded_manifest();
  for (const std::string_view format : {"spirv", "dxil"}) {
    CAPTURE(format);
    const auto vertex = std::ranges::find_if(manifest, [&](const Entry &entry) {
      return entry.id == "shader:map/trajectory" && entry.stage == "vertex" &&
             entry.format == format;
    });
    const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
    REQUIRE((vertex != manifest.end()) == expected);
    if (!expected) continue;
    CHECK(vertex->uniform_buffers == 1);
    CHECK(check_buffer(*vertex, "Camera", camera_members) == 0);
    const auto fragment = std::ranges::find_if(manifest, [&](const Entry &entry) {
      return entry.id == "shader:map/trajectory" && entry.stage == "fragment" &&
             entry.format == format;
    });
    REQUIRE(fragment != manifest.end());
    constexpr UniformMember style_members[] = {{"trajectory_color"}, {"sweep_phase", 1}};
    CHECK(check_buffer(*fragment, "TrajectoryStyle", style_members) == 0);
  }
}

TEST_CASE("The map composite binds the processed world and its masked overlays") {
  const auto manifest = embedded_manifest();
  for (const std::string_view format : {"spirv", "dxil"}) {
    CAPTURE(format);
    const auto fragment = std::ranges::find_if(manifest, [&](const Entry &entry) {
      return entry.id == "shader:map/composite" && entry.stage == "fragment" &&
             entry.format == format;
    });
    const bool expected = format == "spirv" || FLOP_TEST_EXPECT_DXIL;
    REQUIRE((fragment != manifest.end()) == expected);
    if (!expected) continue;

    constexpr UniformMember members[] = {{"source_rect"}, {"extents"}, {"gray_trajectories", 1}};
    CHECK(check_buffer(*fragment, "MapComposite", members) == 0);
    constexpr std::string_view names[] = {"world", "orbits", "coverage", "trajectory_mask"};
    const auto textures = fragment->reflection.textures;
    REQUIRE(fragment->samplers == std::size(names));
    REQUIRE(textures.size() == std::size(names));
    for (unsigned slot = 0; slot < std::size(names); ++slot) {
      const auto texture = std::ranges::find(textures, slot, &ReflectedTexture::slot);
      REQUIRE(texture != textures.end());
      CHECK(texture->name == names[slot]);
    }
  }
}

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
            CHECK(entry.uniform_buffers == 1);
            CHECK(entry.reflection.uniform_buffers.size() == 1);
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
