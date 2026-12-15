#include <algorithm>
#include <cmath>
#include <filesystem>
#include <optional>
#include <string>
#include <variant>
#include <vector>
#include <yaml-cpp/yaml.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/body.hpp"
#include "flop/config/decode/craft.hpp"
#include "flop/config/decode/material.hpp"
#include "flop/config/decode/part.hpp"
#include "flop/config/decode/part_plugin.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/world/universe.hpp"

namespace {
using Catch::Matchers::ContainsSubstring;
using flop::config::AssetPath;
using flop::config::AssetReference;
using flop::config::AssetResolver;
using flop::config::ConfigDecoder;
using flop::config::ConfigView;
using flop::config::load_config;
using flop::config::load_part_type;
using flop::craft::PartTypeConfig;
} // namespace

TEST_CASE("Part colliders are installed in craft order and stay in part-local metres") {
  using namespace flop;
  auto type = ConfigDecoder<PartTypeConfig>::decode(ConfigView(
      YAML::Load(R"(
name: Wedge
mass: 1
crossfeed: false
attachment_nodes: []
plugins: []
colliders:
  - [[0, 0], [1, 0], [0, 2]]
)"),
      "assets/parts/Wedge/Wedge.yaml"
  ));
  type.type_id = "Wedge";
  auto box = type;
  box.type_id = "Box";
  box.colliders.polygons = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
  world::Universe universe({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  const auto id = universe.add_craft(
      {"Two parts",
       craft::CraftOrbitState{"Root", {{4e6, 0}, {0, 1000}}, 0},
       {},
       {{"Wedge", "w", "Wedge", {2, 0}, 0.5, {}, {}}, {"Box", "b", "Box", {-2, 0}, 0, {}, {}}},
       true},
      {box, type}
  );
  const auto &installed = universe.craft(id);
  const auto shapes = installed.part_colliders();
  REQUIRE(shapes.size() == 2);
  CHECK(shapes[0].polygons == type.colliders.polygons);
  CHECK(shapes[1].polygons == box.colliders.polygons);
  REQUIRE(shapes[0].polygons.at(0).size() == 3);
  CHECK(shapes[0].polygons[0][2] == Vec2d{0, 2});
}

TEST_CASE("Malformed collider geometry reports the part configuration field") {
  for (const auto shapes :
       {"[]",
        "[[[0,0],[1,0]]]",
        "[[[0,0],[1,0],[2,0]]]",
        "[[[0,0],[1,0],[0,1],[0,0]]]",
        "[[[0,0],[1,0],[0,.nan]]]",
        "[[[0,0],[1,0],[0,1,2]]]",
        "[[[0,0],[1,0],[0.2,0.2],[0,1]]]"}) {
    CAPTURE(shapes);
    const ConfigView part(
        YAML::Load(
            std::string{"name: Bad\nmass: 1\ncrossfeed: false\nattachment_nodes: []\nplugins: "
                        "[]\ncolliders: "} +
            shapes
        ),
        "assets/parts/Bad/Bad.yaml"
    );
    CHECK_THROWS_WITH(ConfigDecoder<PartTypeConfig>::decode(part), ContainsSubstring("colliders"));
  }
}

TEST_CASE("Shipped part types decode dry mass and attachment nodes") {
  const AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  const auto pod = load_part_type(resolver, "TestingCommandPod");
  const auto tank = load_part_type(resolver, "TestingTank");
  const auto engine = load_part_type(resolver, "TestingEngine");
  CHECK(pod.type_id == "TestingCommandPod");
  CHECK(pod.mass_kg == 800);
  CHECK(tank.mass_kg == 600);
  CHECK(engine.mass_kg == 1200);
  CHECK(pod.colliders.polygons.size() == 1);
  CHECK(tank.colliders.polygons.size() == 1);
  REQUIRE(engine.colliders.polygons.size() == 2);
  CHECK(engine.colliders.polygons[1].front() == flop::Vec2d{-1, -0.75});
  const auto engine_light = std::ranges::find(
      engine.plugins, "LightPlugin", &flop::craft::plugin::PartPluginConfig::name
  );
  REQUIRE(engine_light != engine.plugins.end());
  const auto &engine_light_config =
      std::get<flop::craft::plugin::LightConfig>(engine_light->values);
  CHECK(engine_light_config.light_position_meters.y == -0.75);
  CHECK(engine_light_config.strength == 0.0);
  CHECK(engine_light_config.z_offset_meters == 1.5);
  CHECK(engine_light_config.outer_radius_meters == 4.5);
  REQUIRE(engine.attachment_nodes.size() == 2);
  CHECK(engine.attachment_nodes[0].position_meters.y == 0.75);
  const auto sprite =
      std::ranges::find(pod.plugins, "SpritePlugin", &flop::craft::plugin::PartPluginConfig::name);
  REQUIRE(sprite != pod.plugins.end());
  const auto &sprite_config = std::get<flop::craft::plugin::SpriteConfig>(sprite->values);
  const auto &textures = sprite_config.material.settings.resources.textures;
  CHECK(
      std::get<AssetReference>(textures.at("albedo").source).path.address() ==
      "assets/parts/TestingCommandPod/albedo.png"
  );
  CHECK(sprite_config.size_meters.x == 2.0);
  CHECK(sprite_config.size_meters.y == 2.0);
  CHECK(sprite_config.pivot.x == 0.5);
  CHECK(sprite_config.pivot.y == 0.5);
  CHECK(sprite_config.material.material_id == "material:craft/lit_sprite");
  CHECK_FALSE(sprite_config.material.settings.blend);
  CHECK(
      std::get<AssetReference>(textures.at("emission_map").source).path.address() ==
      "assets/parts/TestingCommandPod/emission.png"
  );
  const auto light =
      std::ranges::find(pod.plugins, "LightPlugin", &flop::craft::plugin::PartPluginConfig::name);
  REQUIRE(light != pod.plugins.end());
  const auto &light_config = std::get<flop::craft::plugin::LightConfig>(light->values);
  CHECK(light_config.light_position_meters.y == -0.125);
  CHECK(light_config.color.r == 1.0f);
  CHECK(light_config.color.g == Catch::Approx(236.0 / 255.0));
  CHECK(light_config.intensity == 0.13);
  CHECK(light_config.z_offset_meters == 1.5);
  CHECK(light_config.inner_radius_meters == 0.25);
  CHECK(light_config.outer_radius_meters == 1.68);
  CHECK(light_config.falloff == 0.89);
  CHECK(light_config.strength == 1.0);
}

TEST_CASE("Engine nozzle mount decodes and supports partial overrides") {
  auto engine = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 100\nthrust: 1\nthrust_dir: {x: 0, y: 1}\n"
              "propellant_ratio: {NTO: 1}\nnozzle: {position: {x: 2, y: -3}, angle: 90}\n"
          ),
          "part.yaml"
      )
  );
  const auto &initial = std::get<flop::craft::plugin::EngineConfig>(engine.values);
  CHECK(initial.nozzle_position_meters == flop::Vec2d{2, -3});
  CHECK(initial.nozzle_angle_rad == Catch::Approx(std::acos(-1.0) / 2));
  flop::config::apply_part_plugin_fields(
      engine, ConfigView(YAML::Load("nozzle: {angle: 180}"), "craft.yaml")
  );
  const auto &updated = std::get<flop::craft::plugin::EngineConfig>(engine.values);
  CHECK(updated.nozzle_position_meters == flop::Vec2d{2, -3});
  CHECK(updated.nozzle_angle_rad == Catch::Approx(std::acos(-1.0)));
  CHECK_THROWS(
      flop::config::apply_part_plugin_fields(
          engine, ConfigView(YAML::Load("nozzle: {bad: 1}"), "craft.yaml")
      )
  );
}

TEST_CASE("light and engine flicker validation reports source fields") {
  auto light = flop::config::decode_part_plugin(
      "LightPlugin",
      ConfigView(
          YAML::Load(
              "light_position: {x: 0, y: 0}\ncolor: '#ffffff'\nintensity: 1\nz_offset: 1.5\n"
              "inner_radius: 0\nouter_radius: 1\nfalloff: 0.5\n"
          ),
          "part.yaml",
          "plugins.LightPlugin"
      )
  );
  for (const auto *invalid : {"outer_radius: -1", "intensity: -1", "falloff: 1.1", "color: nope"}) {
    auto copy = light;
    CHECK_THROWS(
        flop::config::apply_part_plugin_fields(
            copy, ConfigView(YAML::Load(invalid), "save.yaml", "plugins.LightPlugin")
        )
    );
  }
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          light, ConfigView(YAML::Load("inner_radius: 2"), "save.yaml", "plugins.LightPlugin")
      ),
      ContainsSubstring("[plugins.LightPlugin.inner_radius]")
  );
  auto engine = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load("isp: 100\nthrust: 1\nthrust_dir: {x: 0, y: 1}\npropellant_ratio: {NTO: 1}\n"),
          "part.yaml",
          "plugins.EnginePlugin"
      )
  );
  flop::config::apply_part_plugin_fields(
      engine, ConfigView(YAML::Load("screen_shake: {factor: 3, frequency_hz: 7}"), "save.yaml")
  );
  const auto &engine_config = std::get<flop::craft::plugin::EngineConfig>(engine.values);
  CHECK(engine_config.screen_shake_factor == 3);
  CHECK(engine_config.screen_shake_frequency_hz == 7);
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          engine,
          ConfigView(
              YAML::Load("screen_shake: {frequency_hz: -1}"), "save.yaml", "plugins.EnginePlugin"
          )
      ),
      ContainsSubstring("[plugins.EnginePlugin.screen_shake.frequency_hz]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          engine, ConfigView(YAML::Load("flicker_min: 2"), "save.yaml", "plugins.EnginePlugin")
      ),
      ContainsSubstring("[plugins.EnginePlugin.flicker_min]")
  );
}

TEST_CASE("light initial strength is configurable and rejects invalid overrides") {
  auto light = flop::config::decode_part_plugin(
      "LightPlugin",
      ConfigView(
          YAML::Load(
              "light_position: {x: 0, y: 0}\ncolor: '#ffffff'\nintensity: 1\nz_offset: 1.5\n"
              "inner_radius: 0\nouter_radius: 1\nfalloff: 0.5\nstrength: 0\n"
          ),
          "part.yaml",
          "plugins.LightPlugin"
      )
  );
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).strength == 0.0);
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          light, ConfigView(YAML::Load("strength: -1"), "save.yaml", "plugins.LightPlugin")
      ),
      ContainsSubstring("[plugins.LightPlugin.strength]")
  );
}

TEST_CASE("light z offset is required, nonnegative and overrideable") {
  const std::string without_distance =
      "light_position: {x: 0, y: 0}\ncolor: '#ffffff'\nintensity: 1\n"
      "inner_radius: 0\nouter_radius: 1\nfalloff: 0.5\n";
  CHECK_THROWS_WITH(
      flop::config::decode_part_plugin(
          "LightPlugin",
          ConfigView(YAML::Load(without_distance), "part.yaml", "plugins.LightPlugin")
      ),
      ContainsSubstring("z_offset")
  );

  const auto original = flop::config::decode_part_plugin(
      "LightPlugin",
      ConfigView(
          YAML::Load(without_distance + "z_offset: 1.5\n"), "part.yaml", "plugins.LightPlugin"
      )
  );
  for (const auto *invalid : {"z_offset: -1", "z_offset: .nan", "z_offset: .inf"}) {
    auto light = original;
    CHECK_THROWS_WITH(
        flop::config::apply_part_plugin_fields(
            light, ConfigView(YAML::Load(invalid), "save.yaml", "plugins.LightPlugin")
        ),
        ContainsSubstring("[plugins.LightPlugin.z_offset]")
    );
  }
  auto light = original;
  flop::config::apply_part_plugin_fields(
      light, ConfigView(YAML::Load("intensity: 2"), "craft.yaml", "plugins.LightPlugin")
  );
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).z_offset_meters == 1.5);
  flop::config::apply_part_plugin_fields(
      light, ConfigView(YAML::Load("z_offset: 0"), "save.yaml", "plugins.LightPlugin")
  );
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).z_offset_meters == 0.0);
  flop::config::apply_part_plugin_fields(
      light, ConfigView(YAML::Load("z_offset: 3.25"), "save.yaml", "plugins.LightPlugin")
  );
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).z_offset_meters == 3.25);
}

TEST_CASE("Visual plugin overrides update their own config types") {
  auto sprite = flop::config::decode_part_plugin(
      "SpritePlugin",
      ConfigView(
          YAML::Load(R"(
size_meters: {x: 1, y: 2}
pivot: {x: 0.5, y: 0.5}
material:
  id: material:craft/lit_sprite
  resources:
    textures:
      albedo: {path: assets/original.png, color_space: srgb}
      normal_map: {path: assets/normal.png, color_space: linear}
      emission_map: {path: assets/emission.png, color_space: linear}
)"),
          "part.yaml"
      )
  );
  auto light = flop::config::decode_part_plugin(
      "LightPlugin",
      ConfigView(
          YAML::Load(
              "light_position: {x: 0, y: 0}\ncolor: '#ffecb1'\nintensity: 1\nz_offset: 1\n"
              "inner_radius: 0\nouter_radius: 1\nfalloff: 0.5\n"
          ),
          "part.yaml"
      )
  );
  flop::config::apply_part_plugin_fields(
      sprite,
      ConfigView(
          YAML::Load(
              "material:\n  resources:\n    textures:\n"
              "      albedo: {path: assets/replacement.png, color_space: srgb}\n"
          ),
          "assets/spacecraft/test.yaml"
      )
  );
  flop::config::apply_part_plugin_fields(
      light, ConfigView(YAML::Load("intensity: 2"), "assets/spacecraft/test.yaml")
  );
  const auto &material = std::get<flop::craft::plugin::SpriteConfig>(sprite.values).material;
  const auto &textures = material.settings.resources.textures;
  const auto &albedo = std::get<AssetReference>(textures.at("albedo").source);
  CHECK(albedo.path.address() == "assets/replacement.png");
  CHECK(albedo.source_address == "assets/spacecraft/test.yaml");
  CHECK(albedo.key_path == "material.resources.textures.albedo.path");
  CHECK(material.material_id == "material:craft/lit_sprite");
  CHECK(textures.contains("normal_map"));
  CHECK(textures.contains("emission_map"));
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).intensity == 2);
  CHECK(
      std::get<flop::craft::plugin::LightConfig>(light.values).color.g ==
      Catch::Approx(236.0 / 255.0)
  );
  CHECK(std::get<flop::craft::plugin::SpriteConfig>(sprite.values).size_meters.y == 2.0);
}

TEST_CASE("Particle plugin decodes nested emitter and particle properties") {
  const std::string fields = R"(
emitter:
  line_pos: {x: 0, y: -1}
  line_width: 1
  line_angle: 180
  spread_angle: 30
  rate: [300, 500]
  speed: [20, 30]
  spin: [-90, 180]
particle:
  behaviour: particle:linear-quad
  lifetime: [0.2, 0.3]
  size:
    start: [0.1, 0.4]
    lifetime: {0: 1, 1: 0}
  color:
    lifetime:
      color: {0: '#ffffff'}
      alpha: {0: 0, 1: 1}
      intensity: {0: 2}
)";
  auto particle = flop::config::decode_part_plugin(
      "ParticlePlugin", ConfigView(YAML::Load(fields), "part.yaml", "plugins.ParticlePlugin")
  );
  const auto &config = std::get<flop::craft::plugin::ParticleConfig>(particle.values);
  CHECK(config.behaviour == flop::craft::plugin::ParticleBehaviourKind::linear_quad);
  CHECK(config.material.material_id == "material:particle");
  CHECK(config.rate_per_sec[0] == 300);
  CHECK(config.line_angle_rad == Catch::Approx(std::acos(-1.0)));
  CHECK(config.start_speed_m_per_s[1] == 30);
  CHECK(config.spin_rad_per_s[0] == Catch::Approx(-std::acos(-1.0) / 2));
  CHECK(config.spin_rad_per_s[1] == Catch::Approx(std::acos(-1.0)));
  CHECK(config.color.evaluate(0).r == 1.0);
  CHECK(config.alpha.evaluate(1) == 1.0);
  CHECK(config.intensity.evaluate(0) == 2.0);
  flop::config::apply_part_plugin_fields(
      particle, ConfigView(YAML::Load("emitter: {speed: [5, 8]}"), "craft.yaml")
  );
  CHECK(config.start_speed_m_per_s[0] == 5);
  CHECK(config.rate_per_sec[0] == 300);
  flop::config::apply_part_plugin_fields(
      particle,
      ConfigView(
          YAML::Load(
              "particle: {material: {id: material:particle/alternate, resources: {cbuffers: "
              "{ParticleGeometry: {color: [1, 1, 1, 1]}}}}}"
          ),
          "craft.yaml"
      )
  );
  CHECK(config.material.material_id == "material:particle/alternate");
  CHECK(config.material.settings.resources.cbuffers.at("ParticleGeometry").contains("color"));
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          particle,
          ConfigView(
              YAML::Load("particle: {color: {lifetime: {color: {0: '#GG0000'}}}}"),
              "save.yaml",
              "plugins.ParticlePlugin"
          )
      ),
      ContainsSubstring("[plugins.ParticlePlugin.particle.color.lifetime.color.0]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          particle,
          ConfigView(
              YAML::Load("emitter: {spin: [10, -10]}"), "save.yaml", "plugins.ParticlePlugin"
          )
      ),
      ContainsSubstring("[plugins.ParticlePlugin.emitter.spin]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          particle,
          ConfigView(
              YAML::Load("particle: {lifetime: [0, 1]}"), "save.yaml", "plugins.ParticlePlugin"
          )
      ),
      ContainsSubstring("[plugins.ParticlePlugin.particle.lifetime]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          particle,
          ConfigView(
              YAML::Load("emitter: {spread_angle: -1}"), "save.yaml", "plugins.ParticlePlugin"
          )
      ),
      ContainsSubstring("[plugins.ParticlePlugin.emitter.spread_angle]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          particle,
          ConfigView(
              YAML::Load("particle: {behaviour: wrong}"), "save.yaml", "plugins.ParticlePlugin"
          )
      ),
      ContainsSubstring("[plugins.ParticlePlugin.particle.behaviour]")
  );
}

TEST_CASE("Standalone and embedded materials share settings validation") {
  using flop::config::MaterialConfig;
  using flop::config::MaterialOverrideConfig;
  const auto definition = [](const std::string &settings) {
    return ConfigDecoder<MaterialConfig>::decode(
        ConfigView(YAML::Load("shader: shader:craft/sprite\n" + settings), "material.yaml")
    );
  };
  const auto embedded = [](const std::string &settings) {
    return ConfigDecoder<MaterialOverrideConfig>::decode(
        ConfigView(YAML::Load("id: material:craft/sprite\n" + settings), "part.yaml", "material")
    );
  };
  CHECK_THROWS_WITH(definition(""), ContainsSubstring("[blend]"));
  CHECK_FALSE(embedded("").settings.blend);
  CHECK(embedded("").settings.resources.textures.empty());
  CHECK_THROWS_WITH(
      ConfigDecoder<MaterialOverrideConfig>::decode(ConfigView(YAML::Load("{}"), "part.yaml")),
      ContainsSubstring("[id]")
  );
  const std::string partial_blend = "blend: {color: {src: one, dest: zero, op: add}}";
  CHECK_THROWS_WITH(definition(partial_blend), ContainsSubstring("[blend.alpha]"));
  CHECK_THROWS_WITH(embedded(partial_blend), ContainsSubstring("[material.blend.alpha]"));
  const std::string bad_texture =
      "blend: alpha\nresources: {textures: {albedo: {"
      "path: assets/albedo.png, solid: [1, 1, 1, 1], color_space: srgb}}}";
  CHECK_THROWS_WITH(definition(bad_texture), ContainsSubstring("[resources.textures.albedo]"));
  CHECK_THROWS_WITH(
      embedded(bad_texture), ContainsSubstring("[material.resources.textures.albedo]")
  );
  CHECK_THROWS_WITH(
      definition("blend: alpha\nid: material:craft/sprite"), ContainsSubstring("[id]")
  );
  CHECK_THROWS_WITH(
      embedded("shader: shader:craft/sprite"), ContainsSubstring("[material.shader]")
  );
}

TEST_CASE("Shipped material definitions decode presets, explicit blend and solid defaults") {
  using flop::config::MaterialConfig;
  using flop::render::material::BlendFactor;
  const AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  const auto sprite =
      load_config<MaterialConfig>(resolver, AssetPath("assets/materials/craft/lit_sprite.yaml"));
  CHECK(sprite.shader_id == "shader:craft/lit_sprite");
  REQUIRE(sprite.settings.blend);
  CHECK(sprite.settings.blend->color.dest == BlendFactor::one_minus_src_alpha);
  const auto &textures = sprite.settings.resources.textures;
  CHECK(textures.at("normal_map").color_space == flop::ColorSpace::linear);
  CHECK(std::get<flop::Color>(textures.at("normal_map").source).r == 0.5f);
  CHECK(std::get<flop::Color>(textures.at("emission_map").source).a == 0.0f);
  const auto particle =
      load_config<MaterialConfig>(resolver, AssetPath("assets/materials/particle.yaml"));
  REQUIRE(particle.settings.blend);
  const flop::render::material::BlendState additive{
      {BlendFactor::src_alpha, BlendFactor::one}, {BlendFactor::zero, BlendFactor::one}
  };
  CHECK(*particle.settings.blend == additive);
}

TEST_CASE("Sprite patches merge authored fields and reset them when switching material") {
  auto sprite = flop::config::decode_part_plugin(
      "SpritePlugin",
      ConfigView(
          YAML::Load(
              "size_meters: {x: 1, y: 1}\npivot: {x: 0.5, y: 0.5}\n"
              "material:\n  id: material:craft/lit_sprite\n  blend: alpha\n"
              "  resources:\n    cbuffers:\n"
              "      SpriteLighting: {sun_direction: [0, 0, 1, 0], sun_color: [1, 1, 1, 1]}\n"
          ),
          "assets/parts/fixture.yaml"
      )
  );
  flop::config::apply_part_plugin_fields(
      sprite,
      ConfigView(
          YAML::Load(
              "material:\n  blend: opaque\n  resources:\n    cbuffers:\n"
              "      SpriteLighting: {sun_direction: [-1, 0, 0, 0]}\n"
          ),
          "craft.yaml"
      )
  );
  const auto &material = std::get<flop::craft::plugin::SpriteConfig>(sprite.values).material;
  REQUIRE(material.settings.blend);
  CHECK_FALSE(material.settings.blend->enabled);
  const auto &cbuffers = material.settings.resources.cbuffers;
  const auto &fields = cbuffers.at("SpriteLighting");
  CHECK(std::get<std::vector<std::string>>(fields.at("sun_direction").value)[0] == "-1");
  CHECK(fields.at("sun_color").source_address == "assets/parts/fixture.yaml");
  flop::config::apply_part_plugin_fields(
      sprite, ConfigView(YAML::Load("material: {id: material:craft/sprite}"), "craft.yaml")
  );
  CHECK(material.material_id == "material:craft/sprite");
  CHECK_FALSE(material.settings.blend);
  CHECK(cbuffers.empty());
}

TEST_CASE("Sprite geometry rejects invalid dimensions and pivots") {
  auto sprite = flop::config::decode_part_plugin(
      "SpritePlugin",
      ConfigView(
          YAML::Load(
              "size_meters: {x: 1, y: 2}\npivot: {x: 0.5, y: 0.5}\n"
              "material: {id: material:test/sprite}\n"
          ),
          "part.yaml"
      )
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          sprite, ConfigView(YAML::Load("size_meters: {x: 0, y: 2}"), "part.yaml")
      ),
      ContainsSubstring("[size_meters.x]")
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          sprite, ConfigView(YAML::Load("pivot: {x: 0.5, y: 1.1}"), "part.yaml")
      ),
      ContainsSubstring("[pivot.y]")
  );
}

TEST_CASE("Part type decoder reports invalid mass at the authored field") {
  const ConfigView source(
      YAML::Load("name: Pod\nmass: -1\ncrossfeed: true\nattachment_nodes: []\nplugins: []\n"),
      "assets/parts/Pod/Pod.yaml"
  );
  CHECK_THROWS_WITH(ConfigDecoder<PartTypeConfig>::decode(source), ContainsSubstring("[mass]"));
}

TEST_CASE("Flight plugin decoder rejects unknown override fields") {
  auto plugin = flop::config::decode_part_plugin(
      "ReactionWheelPlugin", ConfigView(YAML::Load("torque: 5"), "assets/parts/Pod/Pod.yaml")
  );
  const ConfigView source(
      YAML::Load("torqe: 7"), "assets/spacecraft/test.yaml", "parts[0].plugins.ReactionWheelPlugin"
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(plugin, source),
      ContainsSubstring("[parts[0].plugins.ReactionWheelPlugin.torqe]")
  );
}

TEST_CASE("Plugin definitions still require their physical fields") {
  const ConfigView source(
      YAML::Load("enabled: true"), "assets/parts/Pod/Pod.yaml", "plugins.ReactionWheelPlugin"
  );
  CHECK_THROWS_WITH(
      flop::config::decode_part_plugin("ReactionWheelPlugin", source),
      ContainsSubstring("[plugins.ReactionWheelPlugin.torque]")
  );
}

TEST_CASE("Engine definitions require every field and overrides retain omitted values") {
  const ConfigView incomplete(
      YAML::Load("isp: 200\nthrust: 5\nthrust_dir: {x: 0, y: 1}\n"),
      "assets/parts/Engine/Engine.yaml",
      "plugins.EnginePlugin"
  );
  CHECK_THROWS_WITH(
      flop::config::decode_part_plugin("EnginePlugin", incomplete),
      ContainsSubstring("[plugins.EnginePlugin.propellant_ratio]")
  );

  auto plugin = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 200\nthrust: 5\nthrust_dir: {x: 0, y: 1}\n"
              "propellant_ratio: {Fuel: 1}\n"
          ),
          "assets/parts/Engine/Engine.yaml"
      )
  );
  flop::config::apply_part_plugin_fields(
      plugin, ConfigView(YAML::Load("thrust: 7"), "assets/spacecraft/test.yaml")
  );
  const auto &engine = std::get<flop::craft::plugin::EngineConfig>(plugin.values);
  CHECK(engine.isp_sec == 200);
  CHECK(engine.thrust_newtons == 7000);
  CHECK(engine.thrust_direction.y == 1);
  CHECK(engine.propellant_ratio.at("Fuel") == 1);
}

TEST_CASE("A saved craft instance assembles its three decoded part types") {
  const AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  const auto sun = load_config<flop::world::BodyConfig>(
      resolver, AssetPath("assets/celestialbodies/Sun/Sun.yaml")
  );
  const auto hamswell = load_config<flop::world::BodyConfig>(
      resolver, AssetPath("assets/celestialbodies/Hamswell/Hamswell.yaml")
  );
  const auto resources = load_config<std::vector<flop::craft::ResourceTypeConfig>>(
      resolver, AssetPath("assets/resources.yaml")
  );
  const flop::world::Universe universe({.bodies = {sun, hamswell}, .resources = resources});
  const std::vector<PartTypeConfig> types{
      load_part_type(resolver, "TestingCommandPod"),
      load_part_type(resolver, "TestingTank"),
      load_part_type(resolver, "TestingEngine"),
  };
  const auto saved =
      flop::config::load_save(resolver, AssetPath("assets/saves/orbital_test.yaml"), types);
  REQUIRE(saved.size() == 1);
  const auto &config = saved.front();
  REQUIRE(config.orbit.has_value());
  CHECK(config.orbit->parent_name == "Hamswell");

  flop::craft::Craft craft(config, universe, types);
  REQUIRE(craft.parts().size() == 3);
  CHECK(craft.part("TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca").dry_mass_kg == 1200);
  CHECK(craft.part("TestingTank-8910d1d2-41ba-47aa-a921-de2035c4e1c9").attachments.size() == 2);
  const auto &tank_plugins = craft.part("TestingTank-8910d1d2-41ba-47aa-a921-de2035c4e1c9").plugins;
  const auto tank_plugin = std::ranges::find(
      tank_plugins, "ResourceContainerPlugin", &flop::craft::plugin::PartPluginConfig::name
  );
  REQUIRE(tank_plugin != tank_plugins.end());
  const auto &tank_state = std::get<flop::craft::plugin::ResourceConfig>(tank_plugin->values);
  // capacity comes from the part type; the live balance comes from the save
  CHECK(tank_state.max_amount_units.at("NTO") == 3600);
  CHECK(tank_state.amount_units.at("NTO") == 1800);
  CHECK(tank_state.priority.at("Hydrazine") == 0);

  // the craft is seeded directly from the saved cartesian state
  CHECK(craft.orbit_state().state.position.x == config.orbit->state.position.x);
  CHECK(craft.orbit_state().state.velocity.y == config.orbit->state.velocity.y);
  CHECK(craft.orbit_state().epoch == 0);

  // a short powered step through the loaded craft: command input flows into the
  // control state, the engine burns, mass drops, motion stays finite, and the
  // orbit reseeds at the step endpoint
  flop::craft::plugin::CommandPlugin *command = nullptr;
  for (const auto &plugin :
       craft.part("TestingCommandPod-0d0bd316-8d65-40e4-925c-0d99ba5625f3").installed_plugins()) {
    if (auto *found = dynamic_cast<flop::craft::plugin::CommandPlugin *>(plugin.get())) {
      command = found;
    }
  }
  REQUIRE(command != nullptr);
  craft.control().set_throttle(1.0); // drive the throttle fully open this step.

  const double mass_before = craft.mass_properties().total_mass_kg;
  const auto seed_before = craft.orbit_state();
  craft.step(1.0, 1.0);

  CHECK(craft.control().throttle() == 1.0);
  CHECK(craft.mass_properties().total_mass_kg < mass_before);
  CHECK(std::isfinite(craft.orbit_state().state.position.x));
  CHECK(std::isfinite(craft.orbit_state().state.position.y));
  CHECK(std::isfinite(craft.orbit_state().state.velocity.x));
  CHECK(std::isfinite(craft.orbit_state().state.velocity.y));
  CHECK(std::isfinite(craft.newtonian().angle_rad()));
  CHECK(craft.orbit_state().epoch == 1.0);
  CHECK(craft.orbit_state().state.velocity != seed_before.state.velocity);
}

TEST_CASE("Craft plugin fields override matching part type fields") {
  PartTypeConfig pod{
      "Pod",
      "Pod",
      800,
      true,
      {},
      {flop::config::decode_part_plugin(
          "ReactionWheelPlugin",
          ConfigView(YAML::Load("torque: 5"), "part.yaml", "plugins.ReactionWheelPlugin")
      )}
  };
  pod.plugins[0].id = "ReactionWheelPlugin";
  const ConfigView craft_view(
      YAML::Load(R"(
name: Test
rotation: {angle: 0, momentum: 0}
orbit: {parent: Primary, pos: {x: 3000, y: 0}, vel: {x: 0, y: 10}, t0: 0}
parts:
  - type: Pod
    id: pod_1
    name: Pod
    transform: {pos: {x: 0, y: 0}, rot: 0}
    attachments: []
    plugins: [{id: wheel-instance, definition: ReactionWheelPlugin, enabled: false, torque: 7}]
)"),
      "assets/spacecraft/test.yaml"
  );
  auto config = ConfigDecoder<flop::craft::CraftConfig>::decode(craft_view);
  flop::config::resolve_craft_plugins(config, craft_view, {&pod, 1});
  const flop::world::Universe universe({.bodies = {{"Primary", 1000, 1, 3600, std::nullopt}}});
  const flop::craft::Craft craft(config, universe, {pod});
  const auto &plugins = craft.part("pod_1").plugins;
  const auto wheel = std::ranges::find(
      plugins, "ReactionWheelPlugin", &flop::craft::plugin::PartPluginConfig::name
  );
  REQUIRE(wheel != plugins.end());
  CHECK_FALSE(wheel->enabled);
  CHECK(
      std::get<flop::craft::plugin::ReactionWheelConfig>(wheel->values).torque_newton_meters == 7000
  );
}

TEST_CASE("Craft plugin instances resolve named emitter bindings and reject invalid references") {
  using namespace flop::craft;
  plugin::PartPluginConfig engine{"EnginePlugin", true, plugin::EngineConfig{}};
  engine.id = "engine";
  std::get<plugin::EngineConfig>(engine.values).particle_emitters = {"core", "trail"};
  plugin::PartPluginConfig core{"ParticlePlugin", true, plugin::ParticleConfig{}};
  core.id = "core";
  auto trail = core;
  trail.id = "trail";
  const PartTypeConfig part{"Pod", "Pod", 1000, true, {}, {engine, core, trail}};
  std::string yaml = R"(
name: Test
rotation: {angle: 0, momentum: 0}
parts:
  - type: Pod
    id: part-1
    name: Pod
    transform: {pos: {x: 0, y: 0}, rot: 0}
    attachments: []
    plugins:
      - {id: engine-1, definition: engine}
      - {id: core-1, definition: core}
      - {id: trail-1, definition: trail}
)";
  SECTION("inherited local names translate to instance IDs") {
    const ConfigView view(YAML::Load(yaml), "craft.yaml");
    auto config = ConfigDecoder<CraftConfig>::decode(view);
    flop::config::resolve_craft_plugins(config, view, {&part, 1});
    const auto &targets =
        std::get<plugin::EngineConfig>(config.parts[0].plugins[0].values).particle_emitters;
    CHECK(targets == std::array<std::string, 2>{"core-1", "trail-1"});
  }
  SECTION("a trail can be bound without a core") {
    auto only_trail = part;
    std::get<plugin::EngineConfig>(only_trail.plugins[0].values).particle_emitters = {"", "trail"};
    const ConfigView view(YAML::Load(yaml), "craft.yaml");
    auto config = ConfigDecoder<CraftConfig>::decode(view);
    flop::config::resolve_craft_plugins(config, view, {&only_trail, 1});
    const auto &targets =
        std::get<plugin::EngineConfig>(config.parts[0].plugins[0].values).particle_emitters;
    CHECK(targets[0].empty());
    CHECK(targets[1] == "trail-1");
  }
  SECTION("missing target is diagnosed at the source") {
    const auto at = yaml.find("definition: engine}");
    yaml.replace(
        at,
        std::string("definition: engine}").size(),
        "definition: engine, particle_emitters: {core: missing}}"
    );
    const ConfigView view(YAML::Load(yaml), "craft.yaml");
    auto config = ConfigDecoder<CraftConfig>::decode(view);
    CHECK_THROWS_WITH(
        flop::config::resolve_craft_plugins(config, view, {&part, 1}),
        ContainsSubstring("craft.yaml") && ContainsSubstring("emitter")
    );
  }
  SECTION("a target of the wrong type is rejected") {
    const auto at = yaml.find("definition: engine}");
    yaml.replace(
        at,
        std::string("definition: engine}").size(),
        "definition: engine, particle_emitters: {core: engine-1}}"
    );
    const ConfigView view(YAML::Load(yaml), "craft.yaml");
    auto config = ConfigDecoder<CraftConfig>::decode(view);
    CHECK_THROWS_WITH(
        flop::config::resolve_craft_plugins(config, view, {&part, 1}),
        ContainsSubstring("non-particle")
    );
  }
  SECTION("duplicate references are rejected") {
    const auto at = yaml.find("definition: engine}");
    yaml.replace(
        at,
        std::string("definition: engine}").size(),
        "definition: engine, particle_emitters: {core: core-1, trail: core-1}}"
    );
    const ConfigView view(YAML::Load(yaml), "craft.yaml");
    auto config = ConfigDecoder<CraftConfig>::decode(view);
    CHECK_THROWS_WITH(
        flop::config::resolve_craft_plugins(config, view, {&part, 1}),
        ContainsSubstring("referenced more than once")
    );
  }
}
