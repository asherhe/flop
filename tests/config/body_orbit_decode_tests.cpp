#include <numbers>
#include <string>
#include <yaml-cpp/yaml.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "flop/config/decode/body_orbit.hpp"

namespace {

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using flop::config::ConfigDecoder;
using flop::config::ConfigView;
using flop::world::BodyOrbitConfig;

BodyOrbitConfig decode(std::string source) {
  return ConfigDecoder<BodyOrbitConfig>::decode(
      ConfigView(YAML::Load(source), "assets/orbit.yaml", "orbit")
  );
}

const std::string ORBIT_YAML = "parent: Sun\nsemimajor_axis: 92000000\neccentricity: 0.015\n"
                               "longitude_periapsis: 90\nepoch_mean_anom: 180\nepoch_time: 17\n";

} // namespace

TEST_CASE("Body orbit decoder accepts rational resonance ratios") {
  const auto orbit = decode("parent: Sun\nresonance: {body: A, period_ratio: '2/1'}\neccentricity: 0\nlongitude_periapsis: 0\nepoch_mean_anom: 0\nepoch_time: 0\n");
  REQUIRE(orbit.resonance);
  CHECK(orbit.resonance->body == "A");
  CHECK(orbit.resonance->period_ratio == 2);
  CHECK_THROWS(decode("parent: Sun\nresonance: {body: A, period_ratio: '2:0'}\neccentricity: 0\nlongitude_periapsis: 0\nepoch_mean_anom: 0\nepoch_time: 0\n"));
}
