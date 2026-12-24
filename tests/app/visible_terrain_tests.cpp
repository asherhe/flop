#include <cmath>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/view/flight_view.hpp"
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
  const double seam_angle = 2 * std::numbers::pi * 256 / profile.sample_count();
  const Vec2d seam_camera{100000 * std::cos(seam_angle), 100000 * std::sin(seam_angle)};
  const auto seam = terrain.visible(seam_camera, 0, camera);
  REQUIRE(seam.surface.size() > 2);
  for (std::size_t i = 1; i < seam.surface.size(); ++i) {
    CHECK(
        (seam.surface[i].camera_relative_meters - seam.surface[i - 1].camera_relative_meters)
            .length() < 5.0
    );
  }
  const auto moved = terrain.visible({100000, 0}, 0.1, camera);
  REQUIRE_FALSE(moved.surface.empty());
  CHECK(
      (wrap.surface[wrap.surface.size() / 2].camera_relative_meters -
       moved.surface[moved.surface.size() / 2].camera_relative_meters)
          .length() > 1e-6
  );
}

TEST_CASE("Flight terrain fills the solid side of rotated viewport extremes", "[terrain-view]") {
  using namespace flop;
  world::Universe world({.bodies = {{"Planet", 100000, 6, 1000, {}}}});
  config::BodyVisualConfig visual;
  visual.name = "Planet";
  visual.color = "#729DE0";
  const std::vector visuals{visual};
  std::map<std::string, TerrainView> views;
  camera::State camera{std::string{"Planet"}};
  camera.offset = {100000, 0};
  const auto inside = [](Vec2d p, Vec2d a, Vec2d b, Vec2d c) {
    const double x = (b - a).cross(p - a);
    const double y = (c - b).cross(p - b);
    const double z = (a - c).cross(p - c);
    return (x >= -1e-5 && y >= -1e-5 && z >= -1e-5) || (x <= 1e-5 && y <= 1e-5 && z <= 1e-5);
  };
  for (const double span : {0.2, 200.0}) {
    for (const double orientation : {0.0, 0.7, 1.57}) {
      camera.offset = {span == 0.2 ? 99990.0 : 100000.0, 0};
      camera.lens_span_meters = span;
      camera.orientation_rad = orientation;
      const auto result = build_flight(
          camera, {world, world::CraftId::invalid, visuals, nullptr, {1280, 720}, {}, {}, &views}
      );
      REQUIRE(result.terrain.size() == 1);
      const auto &draw = result.terrain.front();
      const auto expected = parse_hex_color(visual.color)->srgb_to_linear();
      CHECK(draw.color.r == expected.r);
      CHECK(draw.color.g == expected.g);
      CHECK(draw.color.b == expected.b);
      REQUIRE(draw.up_normals.size() == draw.vertices.size());
      for (const auto up : draw.up_normals) {
        CHECK(std::hypot(up.x, up.y) == Catch::Approx(1.0f).margin(1e-6));
        // the camera sits on the +x side, so radial up points mostly toward +x
        CHECK(up.x > 0.9f);
      }
      // this world has no sun body, so terrain sunlight is unavailable
      CHECK(result.lighting.sun_radius == 0.0);
      const auto projection = camera.projection({1280, 720});
      for (int y = 0; y <= 720; y += 120) {
        for (int x = 0; x <= 1280; x += 160) {
          const Vec2d pixel{static_cast<double>(x), static_cast<double>(y)};
          const auto relative = camera.offset + projection.unproject(pixel);
          if (relative.length() >= 100000 - 8) continue;
          bool covered = false;
          for (std::size_t i = 2; i < draw.vertices.size(); ++i) {
            const auto a = draw.vertices[i - 2], b = draw.vertices[i - 1], c = draw.vertices[i];
            if (inside(pixel, {a.x, a.y}, {b.x, b.y}, {c.x, c.y})) {
              covered = true;
              break;
            }
          }
          CHECK(covered);
        }
      }
    }
  }
}
