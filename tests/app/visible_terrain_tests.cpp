#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/view/visible_terrain.hpp"

using namespace flop;
using namespace flop::view;

TEST_CASE("Visible terrain covers rotated viewports with bounded sampling", "[terrain-view]") {
  TerrainView terrain("Planet", 100000);
  for (const double span : {0.2, 200.0}) {
    for (const double orientation : {0.0, 0.7, 1.57}) {
      OrthographicProjection camera{{1280, 720}, 720 / span, orientation, {}};
      const auto surface = terrain.visible({100000, 0}, 0, camera);
      REQUIRE_FALSE(surface.solid_viewport);
      REQUIRE(surface.surface.size() > 2);
      CHECK(surface.surface.size() < 300);
      const auto &a = surface.surface.front().camera_relative_meters;
      const auto &b = surface.surface.back().camera_relative_meters;
      const double half_diagonal = std::hypot(640.0, 360.0) / camera.pixels_per_meter;
      CHECK(a.y < -half_diagonal);
      CHECK(b.y > half_diagonal);
      for (std::size_t i = 1; i < surface.surface.size(); ++i)
        CHECK(
            (surface.surface[i].camera_relative_meters -
             surface.surface[i - 1].camera_relative_meters)
                .length() < 5.0
        );
    }
  }
  const auto below = terrain.visible({99000, 0}, 0, {{1280, 720}, 720 / 200.0, 0, {}});
  CHECK(below.solid_viewport);
  CHECK(below.surface.empty());
}

TEST_CASE(
    "Visible terrain follows rotation and retains the physical wrap and valleys", "[terrain-view]"
) {
  TerrainView terrain("Planet", 100000);
  const OrthographicProjection camera{{1280, 720}, 720 / 200.0, 0.4, {}};
  const auto wrap = terrain.visible({100000, 0}, 0, camera);
  const auto same = terrain.visible({100000, 0}, 2 * std::numbers::pi, camera);
  REQUIRE(wrap.surface.size() == same.surface.size());
  flop::world::TerrainProfile profile("Planet", 100000);
  bool valley = false;
  for (std::size_t i = 0; i < wrap.surface.size(); ++i) {
    CHECK(wrap.surface[i].camera_relative_meters.approx(
        same.surface[i].camera_relative_meters, 1e-10, 1e-8
    ));
    const auto p = wrap.surface[i].camera_relative_meters + Vec2d{100000, 0};
    const double angle = std::atan2(p.y, p.x);
    const auto index = static_cast<std::int64_t>(
        std::llround(angle * profile.sample_count() / (2 * std::numbers::pi))
    );
    CHECK(p.length() - 100000 == Catch::Approx(profile.sample(index)).margin(1e-8));
    valley |= p.length() < 100000;
  }
  CHECK(valley);
  const auto moved = terrain.visible({100000, 0}, 0.1, camera);
  REQUIRE_FALSE(moved.surface.empty());
  CHECK(
      (wrap.surface[wrap.surface.size() / 2].camera_relative_meters -
       moved.surface[moved.surface.size() / 2].camera_relative_meters)
          .length() > 1e-6
  );
}
