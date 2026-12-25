#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <variant>
#include <vector>
#include <yaml-cpp/yaml.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/craft.hpp"
#include "flop/config/decode/material.hpp"
#include "flop/config/decode/part.hpp"
#include "flop/config/decode/part_plugin.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/world/universe.hpp"

namespace {
using Catch::Matchers::ContainsSubstring;
using flop::config::AssetReference;
using flop::config::ConfigDecoder;
using flop::config::ConfigView;
using flop::craft::PartTypeConfig;
} // namespace

TEST_CASE("Part colliders are installed in craft order and stay in part-local metres") {
  using namespace flop;
  auto type = ConfigDecoder<PartTypeConfig>::decode(ConfigView(
      YAML::Load(R"(
name: Wedge
mass: 1
crossfeed: false
aero: {axis: {x: 0, y: 1}, axial_front: 0, axial_rear: 0, transverse: 0, application_point: {x: 0, y: 0}, angular_damping: 0}
attachment_nodes: []
plugins: []
friction: 0.25
restitution: 0.75
colliders:
  - [[0, 0], [1, 0], [0, 2]]
)"),
      "assets/parts/Wedge/Wedge.yaml"
  ));
  type.type_id = "Wedge";
  auto box = type;
  box.type_id = "Box";
  box.colliders.friction.reset();
  box.colliders.restitution.reset();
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
  CHECK(shapes[0].friction == 0.25f);
  CHECK(shapes[0].restitution == 0.75f);
  CHECK_FALSE(shapes[1].friction.has_value());
  CHECK_FALSE(shapes[1].restitution.has_value());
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
            std::string{"name: Bad\nmass: 1\ncrossfeed: false\n"
                        "aero: {axis: {x: 0, y: 1}, axial_front: 0, axial_rear: 0, transverse: 0, "
                        "application_point: {x: 0, y: 0}, angular_damping: 0}\n"
                        "attachment_nodes: []\nplugins: "
                        "[]\ncolliders: "} +
            shapes
        ),
        "assets/parts/Bad/Bad.yaml"
    );
    CHECK_THROWS_WITH(ConfigDecoder<PartTypeConfig>::decode(part), ContainsSubstring("colliders"));
  }
}

TEST_CASE("Engine nozzle mount decodes and supports partial overrides") {
  auto engine = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 100\nthrust: 1\n"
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

TEST_CASE("Engine gimbal config decodes when present and binds a nozzle sprite") {
  auto engine = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 100\nthrust: 1\npropellant_ratio: {NTO: 1}\n"
              "gimbal:\n  angle: 15\n  max_rate: 60\n  max_rate_time: 0.2\n"
              "  nozzle_sprite: {id: nozzle, pivot: {x: 0, y: 0.5625}}\n"
          ),
          "part.yaml"
      )
  );
  const auto &decoded = std::get<flop::craft::plugin::EngineConfig>(engine.values);
  REQUIRE(decoded.gimbal.has_value());
  CHECK(decoded.gimbal->max_angle_rad == Catch::Approx(15.0 * std::acos(-1.0) / 180.0));
  CHECK(decoded.gimbal->max_rate_rad_per_s == Catch::Approx(60.0 * std::acos(-1.0) / 180.0));
  CHECK(decoded.gimbal->max_rate_time_sec == Catch::Approx(0.2));
  CHECK(decoded.gimbal->nozzle_sprite_id == "nozzle");
  CHECK(decoded.gimbal->pivot_meters == flop::Vec2d{0, 0.5625});
}

TEST_CASE("Engine gimbal zero slew limits decode as instantaneous") {
  auto engine = flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 100\nthrust: 1\npropellant_ratio: {NTO: 1}\n"
              "gimbal:\n  angle: 15\n  max_rate: 0\n  max_rate_time: 0\n"
              "  nozzle_sprite: {id: nozzle, pivot: {x: 0, y: 0.5625}}\n"
          ),
          "part.yaml"
      )
  );
  const auto &decoded = std::get<flop::craft::plugin::EngineConfig>(engine.values);
  REQUIRE(decoded.gimbal.has_value());
  CHECK(decoded.gimbal->max_rate_rad_per_s == 0.0);
  CHECK(decoded.gimbal->max_rate_time_sec == 0.0);
  // negative slew limits are still rejected
  CHECK_THROWS(flop::config::decode_part_plugin(
      "EnginePlugin",
      ConfigView(
          YAML::Load(
              "isp: 100\nthrust: 1\npropellant_ratio: {NTO: 1}\n"
              "gimbal:\n  angle: 15\n  max_rate: -1\n  max_rate_time: 0.2\n"
              "  nozzle_sprite: {id: nozzle, pivot: {x: 0, y: 0.5625}}\n"
          ),
          "part.yaml"
      )
  ));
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
          YAML::Load(
              "isp: 100\nthrust: 1\npropellant_ratio: {NTO: 1}\n"
              "flicker: {speed: 1, min_strength: 1, max_strength: 2}\n"
          ),
          "part.yaml",
          "plugins.EnginePlugin"
      )
  );
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          engine,
          ConfigView(
              YAML::Load("flicker: {min_strength: 3}"), "save.yaml", "plugins.EnginePlugin"
          )
      ),
      ContainsSubstring("[plugins.EnginePlugin.flicker.min_strength]")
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
  flop::config::apply_part_plugin_fields(
      light, ConfigView(YAML::Load("strength: 0"), "save.yaml", "plugins.LightPlugin")
  );
  CHECK(std::get<flop::craft::plugin::LightConfig>(light.values).strength == 0);
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          light, ConfigView(YAML::Load("strength: -1"), "save.yaml", "plugins.LightPlugin")
      ),
      ContainsSubstring("[plugins.LightPlugin.strength]")
  );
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

TEST_CASE("Material definitions decode presets, explicit blend and solid defaults") {
  using flop::config::MaterialConfig;
  using flop::render::material::BlendFactor;
  const auto sprite = ConfigDecoder<MaterialConfig>::decode(ConfigView(
      YAML::Load(R"(
shader:
  main: shader:craft/lit_sprite
  normal: shader:craft/normal
blend: alpha
resources:
  textures:
    normal_map: {solid: [0.5, 0.5, 1, 1], color_space: linear}
    emission_map: {solid: [0, 0, 0, 0], color_space: linear}
)"),
      "sprite.yaml"
  ));
  CHECK(sprite.shaders.at("main") == "shader:craft/lit_sprite");
  CHECK(sprite.shaders.at("normal") == "shader:craft/normal");
  REQUIRE(sprite.settings.blend);
  CHECK(sprite.settings.blend->color.dest == BlendFactor::one_minus_src_alpha);
  const auto &textures = sprite.settings.resources.textures;
  CHECK(textures.at("normal_map").color_space == flop::ColorSpace::linear);
  CHECK(std::get<flop::Color>(textures.at("normal_map").source).r == 0.5f);
  CHECK(std::get<flop::Color>(textures.at("emission_map").source).a == 0.0f);
  const auto particle = ConfigDecoder<MaterialConfig>::decode(ConfigView(
      YAML::Load(R"(
shader: shader:particle
blend:
  color: {src: src_alpha, dest: one, op: add}
  alpha: {src: zero, dest: one, op: add}
)"),
      "particle.yaml"
  ));
  REQUIRE(particle.settings.blend);
  CHECK(particle.shaders.at("main") == "shader:particle");
  CHECK_THROWS_WITH(
      ConfigDecoder<MaterialConfig>::decode(ConfigView(
          YAML::Load("shader: {normal: 'shader:craft/normal'}\nblend: alpha"), "sprite.yaml"
      )),
      ContainsSubstring("[shader.main]")
  );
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
              "quad: {center: {x: 0, y: 0}, size: {x: 1, y: 1}}\n"
              "material:\n  id: material:craft/lit_sprite\n  blend: alpha\n"
              "  resources:\n    cbuffers:\n"
              "      FixtureLighting: {sun_direction: [0, 0, 1, 0], sun_color: [1, 1, 1, 1]}\n"
          ),
          "assets/parts/fixture.yaml"
      )
  );
  flop::config::apply_part_plugin_fields(
      sprite,
      ConfigView(
          YAML::Load(
              "material:\n  blend: opaque\n  resources:\n    cbuffers:\n"
              "      FixtureLighting: {sun_direction: [-1, 0, 0, 0]}\n"
          ),
          "craft.yaml"
      )
  );
  const auto &material = std::get<flop::craft::plugin::SpriteConfig>(sprite.values).material;
  REQUIRE(material.settings.blend);
  CHECK_FALSE(material.settings.blend->enabled);
  const auto &cbuffers = material.settings.resources.cbuffers;
  const auto &fields = cbuffers.at("FixtureLighting");
  CHECK(std::get<std::vector<std::string>>(fields.at("sun_direction").value)[0] == "-1");
  CHECK(fields.at("sun_color").source_address == "assets/parts/fixture.yaml");
  flop::config::apply_part_plugin_fields(
      sprite, ConfigView(YAML::Load("material: {id: material:craft/sprite}"), "craft.yaml")
  );
  CHECK(material.material_id == "material:craft/sprite");
  CHECK_FALSE(material.settings.blend);
  CHECK(cbuffers.empty());
  flop::config::apply_part_plugin_fields(
      sprite,
      ConfigView(
          YAML::Load(
              "material: {resources: {textures: {albedo: {path: assets/replacement.png, "
              "color_space: srgb}}}}"
          ),
          "assets/spacecraft/test.yaml"
      )
  );
  const auto &albedo =
      std::get<AssetReference>(material.settings.resources.textures.at("albedo").source);
  CHECK(albedo.path.address() == "assets/replacement.png");
  CHECK(albedo.source_address == "assets/spacecraft/test.yaml");
  CHECK(albedo.key_path == "material.resources.textures.albedo.path");
}

TEST_CASE("Sprite quad geometry decodes and rejects nonpositive dimensions") {
  auto sprite = flop::config::decode_part_plugin(
      "SpritePlugin",
      ConfigView(
          YAML::Load(
              "quad: {center: {x: 0.25, y: -0.5}, size: {x: 2, y: 1.75}, angle: 30, z_layer: 1}\n"
              "material: {id: material:test/sprite}\n"
          ),
          "part.yaml"
      )
  );
  const auto &quad = std::get<flop::craft::plugin::SpriteConfig>(sprite.values).quad;
  CHECK(quad.center_meters == flop::Vec2d{0.25, -0.5});
  CHECK(quad.size_meters == flop::Vec2d{2, 1.75});
  CHECK(quad.angle_rad == Catch::Approx(std::acos(-1.0) / 6));
  CHECK(quad.z_layer == 1);
  // z_layer defaults to zero and the centroid defaults to the part origin
  auto defaults = flop::config::decode_part_plugin(
      "SpritePlugin",
      ConfigView(
          YAML::Load("quad: {center: {x: 0, y: 0}, size: {x: 2, y: 1.75}}\nmaterial: {id: material:test/sprite}\n"),
          "part.yaml"
      )
  );
  const auto &defaulted = std::get<flop::craft::plugin::SpriteConfig>(defaults.values).quad;
  CHECK(defaulted.center_meters == flop::Vec2d{0, 0});
  CHECK(defaulted.z_layer == 0);
  CHECK_THROWS_WITH(
      flop::config::apply_part_plugin_fields(
          sprite, ConfigView(YAML::Load("quad: {center: {x: 0, y: 0}, size: {x: 0, y: 2}}"), "part.yaml")
      ),
      ContainsSubstring("[quad.size.x]")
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

TEST_CASE("Engine definitions require every field and overrides retain omitted values") {
  const ConfigView incomplete(
      YAML::Load("isp: 200\nthrust: 5\n"),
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
              "isp: 200\nthrust: 5\n"
              "propellant_ratio: {Fuel: 1}\nnozzle: {angle: 180}\n"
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
  CHECK(engine.nozzle_angle_rad == Catch::Approx(std::acos(-1.0)));
  CHECK(engine.propellant_ratio.at("Fuel") == 1);
  {
    const ConfigView source(
        YAML::Load("enabled: true"), "assets/parts/Pod/Pod.yaml", "plugins.ReactionWheelPlugin"
    );
    CHECK_THROWS_WITH(
        flop::config::decode_part_plugin("ReactionWheelPlugin", source),
        ContainsSubstring("[plugins.ReactionWheelPlugin.torque]")
    );
  }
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

TEST_CASE(
    "A saved decoupler records consumption independently of installed attachments", "[staging]"
) {
  using namespace flop;
  auto config = config::decode_part_plugin(
      "DecouplerPlugin",
      ConfigView(
          YAML::Load("detach_node: bottom\nimpulse: 240\ndirection: {x: 0, y: 2}"), "part.yaml"
      )
  );
  const auto &values = std::get<craft::plugin::DecouplerConfig>(config.values);
  REQUIRE_FALSE(values.consumed);
  CHECK(values.direction == Vec2d{0, 1});
  CHECK(values.impulse_kg_m_per_s == 240);
  config::apply_part_plugin_fields(config, ConfigView(YAML::Load("consumed: true"), "save.yaml"));

  world::Universe universe({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  const auto id = universe.add_craft(
      {"Decoupler",
       craft::CraftOrbitState{"Root", {{4e6, 0}, {0, 1000}}, 0},
       {},
       {{"Decoupler", "coupler", "Decoupler", {}, 0, {}, {config}}},
       true},
      {{"Decoupler", "Decoupler", 100, false, {{"bottom", {0, -0.25}}}, {}}}
  );
  const auto *decoupler =
      universe.craft(id).parts().front().get_plugin<craft::plugin::DecouplerPlugin>();
  REQUIRE(decoupler);
  CHECK(decoupler->consumed());
}
