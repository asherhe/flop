#include <string>
#include <yaml-cpp/yaml.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/body_visual.hpp"

namespace {

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using flop::config::BodyVisualConfig;
using flop::config::ConfigDecoder;
using flop::config::ConfigView;

BodyVisualConfig decode(std::string source) {
  return ConfigDecoder<BodyVisualConfig>::decode(
      ConfigView(YAML::Load(source), "assets/body.yaml")
  );
}

} // namespace

TEST_CASE("Atmosphere distances convert to metres and shine converts to linear color") {
  const auto visual = decode(R"(
name: Blue
color: '#ffffff'
surface_material:
  path: assets/plain.mat
  properties: {_HasAtmosphere: {type: Integer, value: 1}}
atmosphere:
  height: 32
  scale_height: 2.5
  sea_level_pressure: 1
  material:
    path: assets/haze.mat
    properties: {_MieAbsorptionCoeff: {type: Vector, value: [1, 2, 3, 0]}}
planet_shine: {color: '#8000ff', intensity: 0.5}
)");
  const auto &surface = visual.surface_material.properties;
  CHECK(surface.at("_HasAtmosphere").type == "Integer");

  REQUIRE(visual.atmosphere.has_value());
  // authored in kilometres, retained in metres
  CHECK(visual.atmosphere->height_meters == Approx(32000.0));
  CHECK(visual.atmosphere->scale_height_meters == Approx(2500.0));
  const auto &scatter = visual.atmosphere->material.properties;
  CHECK(scatter.at("_MieAbsorptionCoeff").type == "Vector");

  REQUIRE(visual.planet_shine.has_value());
  CHECK(visual.planet_shine->color.r == Approx(0.21586).margin(0.001));
  CHECK(visual.planet_shine->color.g == Approx(0.0).margin(0.001));
  CHECK(visual.planet_shine->color.b == Approx(1.0));
}

TEST_CASE("Surface albedo gain defaults to unity and accepts nonnegative linear values") {
  const auto surface = [](const std::string &fields) {
    return decode(
        "name: Planet\ncolor: '#ffffff'\natmosphere: false\n"
        "surface_material:\n  path: assets/shared/materials/surface.mat\n" +
        fields
    );
  };
  CHECK(surface("").albedo_gain == 1.0f);
  CHECK(surface("  albedo_gain: 0").albedo_gain == 0.0f);
  CHECK(surface("  albedo_gain: 0.5").albedo_gain == 0.5f);
  CHECK(surface("  albedo_gain: 1.5").albedo_gain == 1.5f);
  CHECK_THROWS_WITH(surface("  albedo_gain: -1"), ContainsSubstring("albedo_gain"));
  CHECK_THROWS_WITH(surface("  albedo_gain: .nan"), ContainsSubstring("albedo_gain"));
}

TEST_CASE("Hex colors decode to srgb and convert to linear explicitly") {
  const auto color =
      ConfigDecoder<flop::Color>::decode(ConfigView(YAML::Load("'#808000'"), "fixture.yaml"));
  CHECK(color.r == Approx(128.0 / 255.0));
  CHECK(color.g == Approx(color.r));
  CHECK(color.b == 0);
  CHECK(color.a == 1.0f);
  const auto linear = color.srgb_to_linear();
  CHECK(linear.r == Approx(0.21586).margin(0.0001));
  CHECK(linear.g == Approx(linear.r));
  CHECK(linear.b == 0);
  const auto translucent =
      ConfigDecoder<flop::Color>::decode(ConfigView(YAML::Load("'#808000A0'"), "fixture.yaml"));
  CHECK(translucent.r == color.r);
  CHECK(translucent.g == color.g);
  CHECK(translucent.b == color.b);
  CHECK(translucent.a == Approx(160.0 / 255.0));
  CHECK(translucent.srgb_to_linear().a == translucent.a);
  CHECK_THROWS_AS(
      ConfigDecoder<flop::Color>::decode(ConfigView(YAML::Load("'#zz0011'"), "fixture.yaml")),
      flop::config::ConfigError
  );
  CHECK_THROWS_AS(
      ConfigDecoder<flop::Color>::decode(ConfigView(YAML::Load("'#808000Az'"), "fixture.yaml")),
      flop::config::ConfigError
  );
}

TEST_CASE("A bare surface needs neither atmosphere nor shine") {
  const auto visual = decode(R"(
name: Bare
color: '#ffffff'
surface_material: {path: assets/plain.mat}
atmosphere: false
)");
  CHECK(visual.surface_material.path == "assets/plain.mat");
  CHECK_FALSE(visual.atmosphere.has_value());
  CHECK_FALSE(visual.planet_shine.has_value());
}

TEST_CASE("A truthy non-mapping atmosphere is rejected at its field") {
  CHECK_THROWS_WITH(
      decode(
          "name: Bad\ncolor: '#fff'\n"
          "surface_material: {path: assets/shared/materials/surface.mat}\n"
          "atmosphere: true\n"
      ),
      ContainsSubstring("[atmosphere]") && ContainsSubstring("mapping or false")
  );
}

TEST_CASE("A missing required visual field reports its path") {
  CHECK_THROWS_WITH(decode("name: Bad\natmosphere: false\n"), ContainsSubstring("[color]"));
}
