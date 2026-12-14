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
using flop::view::CameraState;
using flop::view::OrthographicProjection;

constexpr OrthographicProjection projection{{200, 100}, 1.0};

} // namespace

TEST_CASE("A trajectory mesh stays aligned and keeps its width through camera changes") {
  CameraState camera;
  camera.orientation_rad = 0.4;
  const std::array path{Vec2d{-2, 1}, Vec2d{3, 5}};
  const auto check_view = [&](int width, int height) {
    const auto transform = camera.projection({width, height});
    const std::array relative{path[0] - camera.position_meters, path[1] - camera.position_meters};
    const auto strip = build_trajectory_mesh(relative, transform, 4.0, false);
    REQUIRE(strip.size() == 4);
    const auto first = transform.project(relative[0]);
    const auto last = transform.project(relative[1]);
    CHECK(((strip[0] + strip[1]) * 0.5).approx(first));
    CHECK(((strip[2] + strip[3]) * 0.5).approx(last));
    CHECK((strip[0] - strip[1]).length() == Approx(4.0));
    CHECK((strip[2] - strip[3]).length() == Approx(4.0));
    CHECK((strip[0] - strip[1]).dot(last - first) == Approx(0.0).margin(1e-9));
  };

  check_view(720, 480);
  camera.update({17, -23, 3}, 720, 480, 1081, 961);
  check_view(1081, 961);
}

TEST_CASE("A closed trajectory mesh closes at its first joined vertex pair") {
  const std::array path{
      Vec2d{-10, -10}, Vec2d{10, -10}, Vec2d{10, 10}, Vec2d{-10, 10}, Vec2d{-10, -10}
  };
  const auto strip = build_trajectory_mesh(path, projection, 4.0, true);
  REQUIRE(strip.size() == 10);
  CHECK(strip[8] == strip[0]);
  CHECK(strip[9] == strip[1]);
  const auto corner = projection.project(path[0]);
  CHECK((strip[0] - corner).approx({-2, 2}));
  CHECK((strip[1] - corner).approx({2, -2}));
}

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

TEST_CASE("Trajectory mesh vertices carry the value of their source point") {
  using flop::view::TrajectoryMesh;
  const TrajectoryMesh open = build_trajectory_mesh(
      {Vec2d{0, 0}, Vec2d{10, 0}, Vec2d{10, 0}, Vec2d{0, 0}}, {1, 2, 9, 3}, 4.0, false
  );
  // The repeated point keeps its first value, and the reversal repeats its pair.
  REQUIRE(open.vertices.size() == 10);
  CHECK(open.values == std::vector<double>{1, 1, 2, 2, 2, 2, 2, 2, 3, 3});

  const TrajectoryMesh loop = build_trajectory_mesh(
      {Vec2d{-10, -10}, Vec2d{10, -10}, Vec2d{10, 10}, Vec2d{-10, -10}}, {0, 1, 2, 3}, 4.0, true
  );
  REQUIRE(loop.vertices.size() == 8);
  // The closing pair repeats the first vertices with the value at the end of the loop.
  CHECK(loop.vertices[6] == loop.vertices[0]);
  CHECK(loop.values == std::vector<double>{0, 0, 1, 1, 2, 2, 3, 3});

  CHECK(build_trajectory_mesh({Vec2d{0, 0}, Vec2d{1, 0}}, {}, 4.0, false).values.empty());
}