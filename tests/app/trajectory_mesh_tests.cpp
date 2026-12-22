#include <array>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/view/flight_view.hpp"
#include "flop/view/trajectory_mesh.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::view::build_trajectory_mesh;
using flop::view::camera::State;
using flop::view::OrthographicProjection;

constexpr OrthographicProjection projection{{200, 100}, 1.0};

} // namespace

TEST_CASE("Trajectory joins stay bounded at sharp bends and repeated points") {
  const std::array bend{Vec2d{-10, 0}, Vec2d{0, 0}, Vec2d{0, 0}, Vec2d{-10, 0.01}};
  const auto corner = projection.project({0, 0});
  const auto mesh = build_trajectory_mesh(bend, projection, 4.0, false);
  REQUIRE(mesh.size() == 6);
  CHECK((mesh[2] - corner).length() <= 8.0 + 1e-9);
  CHECK((mesh[3] - corner).length() <= 8.0 + 1e-9);

  const std::array reversal{Vec2d{-10, 0}, Vec2d{0, 0}, Vec2d{-10, 0}};
  const auto strip = build_trajectory_mesh(reversal, projection, 4.0, false);
  REQUIRE(strip.size() == 10);
  CHECK(strip[3] == strip[4]);
  CHECK(strip[5] == strip[6]);
  CHECK((strip[6] - strip[7]).length() == Approx(4.0));
}
