#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/map_sweep.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/planet_grid.hpp"
#include "flop/view/screen.hpp"
#include "flop/view/screen_shake.hpp"
#include "flop/view/ui_grid.hpp"
#include "flop/world/control_session.hpp"

TEST_CASE("Announcements hold, fade, and restart when replaced") {
  flop::view::Announcement announcement;
  CHECK(announcement.draw().text.empty());

  announcement.show("Focus: Hamswell");
  announcement.advance(2.0);
  CHECK(announcement.draw().opacity == 1.0f);
  announcement.advance(0.5);
  CHECK(announcement.draw().opacity == 0.25f);

  announcement.show("Target: Mozza");
  CHECK(announcement.draw().text == "Target: Mozza");
  CHECK(announcement.draw().opacity == 1.0f);
  announcement.advance(2.5);
  CHECK(announcement.draw().opacity == 0.25f);
  announcement.advance(0.5);
  CHECK(announcement.draw().text.empty());
}

TEST_CASE("Queued crossing announcements display once in order") {
  flop::view::Announcement announcement;
  announcement.show("Time Warp: x1000");
  announcement.enqueue("Entered Mozza's SOI");
  announcement.enqueue("Entered Hamswell's SOI");
  announcement.show("Focus: Hamswell");

  CHECK(announcement.draw().text == "Entered Mozza's SOI");
  announcement.advance(2.5);
  CHECK(announcement.draw().text == "Entered Mozza's SOI");
  CHECK(announcement.draw().opacity == 0.25f);

  announcement.advance(5.0);
  CHECK(announcement.draw().text == "Entered Hamswell's SOI");
  CHECK(announcement.draw().opacity == 1.0f);
  announcement.advance(3.0);
  CHECK(announcement.draw().text.empty());
}

TEST_CASE("Orthographic projection round trips at multiple zooms") {
  const flop::Vec2d position{3.123456789, -7.987654321};
  for (const double pixels_per_meter : {0.125, 5.0, 256.0}) {
    const flop::view::OrthographicProjection projection{{1279, 721}, pixels_per_meter, 0.35};
    CHECK(projection.unproject(projection.project(position)).approx(position));
  }
}

TEST_CASE("Map focus smoothly recenters and fits a body on the shorter viewport axis") {
  using namespace flop;
  world::Universe universe(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}
       }}
  );
  const view::Viewport viewport{800, 1000};
  const Vec2d center{400, 500};
  view::CameraState camera{std::string("Root"), view::CameraZoom::map};
  camera.lens_span_meters = 2.5e11;
  camera.position_meters = {3e9, 2e9};
  const auto child = [&] {
    return view::build_map_view({universe, flop::world::CraftId::invalid, camera, viewport})
        .draw.bodies[1];
  };
  const auto start = child();

  REQUIRE(camera.frame_focus(std::string("Child"), universe, viewport));
  CHECK(camera.anchor() == view::Focus{std::string("Child")});
  CHECK(child().center_pixels.approx(start.center_pixels));
  CHECK(child().radius_pixels == Catch::Approx(start.radius_pixels));

  camera.advance_focus(0.125);
  const auto halfway = child();
  CHECK(halfway.center_pixels.approx((start.center_pixels + center) * 0.5));
  CHECK(halfway.radius_pixels > start.radius_pixels);
  CHECK(halfway.radius_pixels < 320.0);

  SECTION("The tween finishes with the full disk in frame") {
    camera.advance_focus(0.125);
    CHECK(child().center_pixels == center);
    CHECK(child().radius_pixels == Catch::Approx(320.0));
  }

  SECTION("Manual zoom takes over from the tween") {
    camera.update({.zoom = 1, .zoom_pivot = Vec2d{320, 120}}, 800, 1000, 800, 1000);
    const auto manual = child();
    camera.advance_focus(0.25);
    CHECK(child().center_pixels == manual.center_pixels);
    CHECK(child().radius_pixels == manual.radius_pixels);
  }
}

TEST_CASE("Map craft focus frames a closed orbit or the local area on an escape") {
  using namespace flop;
  const bool bound = GENERATE(true, false);
  world::Universe universe({.bodies = {{"Root", 3000, 9.8, 86400, {}}}});
  const auto root = universe.origin_id("Root");
  const double mu = universe.orbital_origins().origin(root).gravitational_parameter;
  const double radius = 5000;
  const Vec2d velocity{0, std::sqrt((bound ? 1.5 : 3.0) * mu / radius)};
  const auto craft = universe.add_craft(
      {"Test",
       craft::CraftOrbitState{"Root", {{radius, 0}, velocity}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const view::Viewport viewport{800, 600};
  view::CameraState camera{std::string("Root"), view::CameraZoom::map};
  REQUIRE(camera.frame_focus(craft, universe, viewport));
  camera.advance_focus(0.25);
  CHECK(camera.anchor() == view::Focus{craft});
  const auto snapshot =
      view::build_map_view({universe, flop::world::CraftId::invalid, camera, viewport});
  REQUIRE(snapshot.draw.craft_symbols.size() == 1);
  CHECK(snapshot.draw.craft_symbols.front().center_pixels == Vec2d{400, 300});
  const double reach = bound ? 2 * 15000 : 3000 + radius;
  CHECK(reach * snapshot.projection.pixels_per_meter == Catch::Approx(240.0));
}

TEST_CASE("Polar grid snaps world spacing and keeps twelve anchored sectors") {
  using namespace flop::view;
  const auto ring = [](double meters) {
    return polar_ring_interval(std::round(polar_ring_level(meters)));
  };
  CHECK(ring(0.14) == Catch::Approx(0.1));
  CHECK(ring(0.15) == Catch::Approx(0.2));
  CHECK(ring(4) == 5);
  CHECK(ring(8) == 10);
  const OrthographicProjection projection{{800, 600}, 1};
  CHECK(make_polar_grid({}, projection, 0).spoke_count == 12);
  CHECK(make_polar_grid({}, projection, 150).spoke_count == 12);
  CHECK(make_polar_grid({}, projection, 300).spoke_count == 24);
  CHECK(make_polar_grid({}, projection, 600).spoke_count == 48);

  const PixelRect crop{100, 200, 800, 600};
  CHECK(polar_grid_radius({500, 500}, crop) == Catch::Approx(1000 / std::sqrt(12.0)));
  CHECK(polar_grid_radius({-500, 500}, crop) == Catch::Approx(1000 * std::sqrt(13.0 / 12.0)));
}

TEST_CASE("Major polar rings follow 1-2-5 spacing with wider angular cells") {
  using namespace flop::view;
  for (const double interval : {1.0, 2.0, 5.0, 10.0, 20.0, 50.0}) {
    const double scale = polar_grid_cell_pixels / interval;
    const auto grid = make_polar_grid({}, {{800, 600}, scale}, 600);
    CHECK(grid.ring_spacing_pixels / scale == Catch::Approx(interval));
    CHECK(
        grid.major_ring_spacing_pixels / scale ==
        Catch::Approx(polar_ring_interval(std::round(polar_ring_level(interval)) + 2))
    );
    CHECK(
        std::fmod(grid.major_ring_spacing_pixels, grid.ring_spacing_pixels) ==
        Catch::Approx(0).margin(1e-9)
    );
  }

  const OrthographicProjection projection{{800, 600}, 1};
  CHECK(make_polar_grid({}, projection, 0).major_spoke_count == 12);
  constexpr double radius = 1500;
  const auto grid = make_polar_grid({}, projection, radius);
  CHECK(grid.major_spoke_count == 24);
  CHECK(grid.spoke_count == 96);
  CHECK(
      2 * std::numbers::pi * radius / grid.spoke_count / grid.ring_spacing_pixels ==
      Catch::Approx(2.0).margin(0.1)
  );
  CHECK(
      2 * std::numbers::pi * radius / grid.major_spoke_count / grid.major_ring_spacing_pixels ==
      Catch::Approx(2.0).margin(0.1)
  );
}

TEST_CASE("Polar rings measure distance from the surface") {
  using namespace flop::view;
  for (const double spacing : {20.0, 50.0, 100.0, 200.0}) {
    CHECK(polar_ring_phase(137.0, 137.0, spacing) == Catch::Approx(0));
    CHECK(polar_ring_phase(137.0 + 3 * spacing, 137.0, spacing) == Catch::Approx(0));
    CHECK(polar_ring_phase(137.0 + spacing / 4, 137.0, spacing) == Catch::Approx(spacing / 4));
  }
}

TEST_CASE("Major polar rings fade across a decade boundary") {
  using namespace flop::view;
  PolarGridPresentation presentation;
  const OrthographicProjection projection{{800, 600}, 1};
  std::array regions{PolarGridRegion{{}, make_polar_grid({}, projection, 600), {}, 0, {}}};
  auto &grid = regions.front().grid;
  grid.ring_level = 5.49;
  presentation.advance(regions, 1, 0);
  CHECK(grid.major_ring_spacing_pixels == 200);
  CHECK(grid.next_major_ring_spacing_pixels == 200);

  grid.ring_level = 5.65;
  presentation.advance(regions, 1, 0.08);
  CHECK(grid.ring_blend == 0.5f);
  CHECK(grid.major_ring_spacing_pixels == 200);
  CHECK(grid.next_major_ring_spacing_pixels == 500);
  presentation.advance(regions, 1, 0.08);
  CHECK(grid.major_ring_spacing_pixels == 500);
  CHECK(grid.major_spoke_count == 12);
}

TEST_CASE("Polar grid spacing dwells near the threshold and fades both ways") {
  using namespace flop::view;
  PolarGridPresentation presentation;
  const OrthographicProjection projection{{800, 600}, 1};
  std::array regions{PolarGridRegion{{}, make_polar_grid({}, projection, 1), {}, 0, {}}};
  auto &grid = regions.front().grid;
  grid.ring_level = 0.49;
  presentation.advance(regions, 1, 0);
  CHECK(grid.ring_spacing_pixels == 1);
  CHECK(grid.spoke_count == 12);

  grid.ring_level = 0.55;
  presentation.advance(regions, 1, 1);
  CHECK(grid.ring_blend == 0);
  CHECK(grid.spoke_blend == 0);

  grid.ring_level = 0.65;
  presentation.advance(regions, 1, 0.08);
  CHECK(grid.ring_blend == 0.5f);
  CHECK(grid.next_ring_spacing_pixels == 2);
  presentation.advance(regions, 1, 0.08);
  CHECK(grid.ring_spacing_pixels == 2);

  grid.ring_level = 0.45;
  presentation.advance(regions, 1, 1);
  CHECK(grid.ring_spacing_pixels == 2);
  grid.ring_level = 0.35;
  presentation.advance(regions, 1, 0.08);
  CHECK(grid.ring_blend == 0.5f);
}

TEST_CASE("Panning fades newly visible polar spoke subdivisions") {
  using namespace flop::view;
  PolarGridPresentation presentation;
  const OrthographicProjection projection{{800, 600}, 1};
  std::array regions{PolarGridRegion{{}, make_polar_grid({}, projection, 1), {}, 0, {}}};
  auto &grid = regions.front().grid;
  const auto pan_to = [&](double level, double elapsed) {
    grid.representative_radius_pixels =
        12 * std::exp2(level) * 50 * polar_grid_arc_to_ring_ratio / (2 * std::numbers::pi);
    presentation.advance(regions, 1, elapsed);
  };
  pan_to(0.49, 0);
  CHECK(grid.spoke_count == 12);
  pan_to(0.55, 1);
  CHECK(grid.spoke_blend == 0);
  pan_to(0.65, 0.08);
  CHECK(grid.spoke_blend == 0.5f);
  CHECK(grid.next_spoke_count == 24);
  pan_to(0.65, 0.08);
  CHECK(grid.spoke_count == 24);
  pan_to(0.45, 1);
  CHECK(grid.spoke_count == 24);
  pan_to(0.35, 0.08);
  CHECK(grid.spoke_blend == 0.5f);
}

TEST_CASE("Grid and body centers stay aligned when following a body or craft") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1e5, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}}
       }}
  );
  const auto craft = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{10000, 0}, {0, 50}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  for (const view::Focus focus : {view::Focus{std::string{"Planet"}}, view::Focus{craft}}) {
    view::CameraState camera{focus};
    camera.lens_span_meters = 1e5;
    camera.orientation_rad = 0.3;
    const auto map =
        view::build_map_view({world, flop::world::CraftId::invalid, camera, {800, 600}});
    const auto body = std::ranges::find(map.draw.bodies, "Planet", &view::MapDiscDraw::name);
    REQUIRE(body != map.draw.bodies.end());
    const auto region = std::ranges::find_if(map.draw.polar_grids, [&](const auto &entry) {
      return entry.parent && entry.grid.center_pixels.approx(body->center_pixels);
    });
    REQUIRE(region != map.draw.polar_grids.end());
    CHECK(region->grid.orientation_rad == camera.orientation_rad);
  }
}

TEST_CASE("Polar grids retain nested SOI boundaries independently of the fills") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}},
           {"Moon", 20, 10, 86400, world::BodyOrbitConfig{"Planet", 2e4, 0, 0, 0, 0}}
       }}
  );
  const auto planet = world.origin_id("Planet");
  const auto moon = world.origin_id("Moon");
  const double planet_soi = world.orbital_origins().origin(planet).sphere_of_influence_radius;
  const double moon_soi = world.orbital_origins().origin(moon).sphere_of_influence_radius;
  view::CameraState camera{std::string{"Planet"}};
  const view::Viewport viewport{800, 600};
  camera.lens_span_meters *= planet_soi * camera.projection(viewport).pixels_per_meter / 700.0;

  const auto close = view::build_map_view({world, flop::world::CraftId::invalid, camera, viewport});
  CHECK(close.draw.spheres_of_influence.size() == 1);
  REQUIRE(close.draw.polar_grids.size() == 3);
  CHECK_FALSE(close.draw.polar_grids[0].parent);
  CHECK(close.draw.polar_grids[1].parent == 0u);
  CHECK(close.draw.polar_grids[1].soi_radius_pixels == Catch::Approx(700));
  CHECK(close.draw.polar_grids[2].parent == 1u);
  CHECK(
      close.draw.polar_grids[0].grid.surface_radius_pixels ==
      Catch::Approx(3e6 * close.projection.pixels_per_meter)
  );
  CHECK(
      close.draw.polar_grids[1].grid.surface_radius_pixels ==
      Catch::Approx(1000 * close.projection.pixels_per_meter)
  );
  CHECK(
      close.draw.polar_grids[2].grid.surface_radius_pixels ==
      Catch::Approx(20 * close.projection.pixels_per_meter)
  );
  CHECK(
      close.draw.polar_grids[2].soi_radius_pixels ==
      Catch::Approx(moon_soi * close.projection.pixels_per_meter)
  );

  camera.position_meters.x = 850.0 / close.projection.pixels_per_meter;
  const auto edge = view::build_map_view({world, flop::world::CraftId::invalid, camera, viewport});
  REQUIRE(edge.draw.polar_grids.size() == 2);
  CHECK(edge.draw.polar_grids[1].grid.center_pixels.x < 0);
  CHECK(edge.draw.polar_grids[1].bounds.width > 0);
}

TEST_CASE("Map hover reveals more world on all four sides at the same scale") {
  using namespace flop;
  view::MapPresentation presentation;
  const view::Viewport drawable{1280, 720};
  const auto resting = presentation.viewport(drawable);
  REQUIRE(resting);
  CHECK(resting->destination.x == 944);
  CHECK(resting->destination.y == 16);
  CHECK(resting->destination.width == 320);
  CHECK(resting->destination.height == 220);

  CHECK(resting->projection_scale == 0.25);
  CHECK(resting->source.width / resting->projection_scale == drawable.width);
  CHECK(resting->source.height / resting->projection_scale == 880);

  presentation.advance(1.0, false, true);
  const auto hovered = presentation.viewport(drawable);
  REQUIRE(hovered);
  CHECK(hovered->destination.x == 880);
  CHECK(hovered->destination.y == 16);
  CHECK(hovered->destination.width == 384);
  CHECK(hovered->destination.height == 264);
  CHECK(hovered->source.width == hovered->destination.width);
  CHECK(hovered->source.height == hovered->destination.height);
  CHECK(hovered->projection_scale == resting->projection_scale);
  CHECK(hovered->source.width / hovered->projection_scale == 1536);
  CHECK(hovered->source.height / hovered->projection_scale == 1056);
  const Vec2d center{640, 360};
  CHECK(resting->to_drawable(center) == Vec2d{1104, 126});
  CHECK(hovered->to_drawable(center) == Vec2d{1072, 148});
  CHECK(resting->source.x - hovered->source.x == 32);
  CHECK(
      hovered->source.x + hovered->source.width - resting->source.x - resting->source.width == 32
  );
  CHECK(resting->source.y - hovered->source.y == 22);
  CHECK(
      hovered->source.y + hovered->source.height - resting->source.y - resting->source.height == 22
  );
  CHECK(hovered->with_drawable({1279, 719}).projection_scale == resting->projection_scale);

  view::MapPresentation unhovered;
  presentation.advance(0.1, true);
  unhovered.advance(0.1, true);
  const auto opening = presentation.viewport(drawable);
  const auto unhovered_opening = unhovered.viewport(drawable);
  REQUIRE(opening);
  REQUIRE(unhovered_opening);
  CHECK(opening->projection_scale == unhovered_opening->projection_scale);
  CHECK(opening->destination.width > unhovered_opening->destination.width);
  CHECK(opening->source.width / opening->projection_scale >= 1280);
  CHECK(opening->source.height / opening->projection_scale >= 880);

  presentation.advance(0.1, true);
  const auto full = presentation.viewport(drawable);
  REQUIRE(full);
  CHECK(full->covers_drawable());
  CHECK(full->source.width / full->projection_scale > 1280);
  CHECK(full->source.height / full->projection_scale == Catch::Approx(880));
}

TEST_CASE("Map expansion reverses in place and fills an odd drawable") {
  using namespace flop;
  view::MapPresentation presentation;
  const view::Viewport drawable{1281, 721};
  const auto resting = presentation.viewport(drawable);
  REQUIRE(resting);
  CHECK(resting->destination.x % 2 == 1);

  presentation.advance(0.08, true);
  const auto expanding = presentation.viewport(drawable);
  REQUIRE(expanding);
  CHECK(expanding->destination.width > resting->destination.width);
  CHECK(expanding->source.width == expanding->destination.width);
  CHECK(expanding->source.height == expanding->destination.height);
  const Vec2d middle{drawable.width * 0.5, drawable.height * 0.5};
  const Vec2d crop_center{
      expanding->source.x + expanding->source.width * 0.5,
      expanding->source.y + expanding->source.height * 0.5
  };
  CHECK(std::abs(middle.x - crop_center.x) <= 0.5);
  CHECK(std::abs(middle.y - crop_center.y) <= 0.5);

  presentation.advance(0.0, false);
  const auto turning = presentation.viewport(drawable);
  REQUIRE(turning);
  CHECK(turning->destination.x == expanding->destination.x);
  CHECK(turning->destination.width == expanding->destination.width);

  presentation.advance(0.08, false);
  const auto closed = presentation.viewport(drawable);
  REQUIRE(closed);
  CHECK(closed->destination.x == resting->destination.x);
  CHECK(closed->destination.width == resting->destination.width);

  presentation.advance(1.0, true);
  const auto full = presentation.viewport(drawable);
  REQUIRE(full);
  CHECK(full->destination.x == 0);
  CHECK(full->destination.y == 0);
  CHECK(full->destination.width == drawable.width);
  CHECK(full->destination.height == drawable.height);
  CHECK(full->projection_scale > resting->projection_scale);
  CHECK(full->to_target({1280.5, 720.5}, drawable) == Vec2d{1280.5, 720.5});
}

TEST_CASE("Map presentation fits after a resize during hover") {
  using namespace flop;
  view::MapPresentation presentation;
  presentation.advance(0.07, false, true);
  CHECK_FALSE(presentation.viewport({0, 0}));
  const view::Viewport drawable{40, 110};
  const auto map = presentation.viewport(drawable);
  REQUIRE(map);
  CHECK(map->destination.x >= 0);
  CHECK(map->destination.y >= 0);
  CHECK(map->destination.x + map->destination.width <= drawable.width);
  CHECK(map->destination.y + map->destination.height <= drawable.height);

  CHECK(map->source.width / map->projection_scale >= drawable.width);
  CHECK(map->source.height / map->projection_scale >= drawable.height);
  const auto resting = view::MapPresentation{}.viewport(drawable);
  REQUIRE(resting);
  CHECK(map->projection_scale == resting->projection_scale);
  CHECK(map->source.x == (drawable.width - map->source.width) / 2);
  CHECK(map->source.y == (drawable.height - map->source.height) / 2);
}

TEST_CASE(
    "A resized swapchain keeps the existing map crop and maps input through its destination"
) {
  using namespace flop;
  const view::Viewport drawable{1280, 720};
  const auto viewport = view::MapPresentation{}.viewport(drawable);
  REQUIRE(viewport);
  const view::Viewport next{641, 361};
  const auto resized = viewport->with_drawable(next);
  CHECK(resized.destination.x == 473);
  CHECK(resized.destination.y == 8);
  CHECK(resized.source.width == viewport->source.width);
  CHECK(resized.source.height == viewport->source.height);
  const Vec2d top_left{double(resized.destination.x), double(resized.destination.y)};
  CHECK(resized.to_target(top_left, next) == Vec2d{480, 250});
  CHECK_FALSE(resized.to_target(top_left - Vec2d{1, 0}, next));

  const auto full = view::MapViewport::full(drawable, drawable).with_drawable(next);
  CHECK(full.covers_drawable());
  CHECK(full.destination.width == next.width);
  CHECK(full.destination.height == next.height);
}

TEST_CASE("A planet's fixed 4px grid follows fractional pan and crops to the viewport") {
  using namespace flop;
  const view::Viewport size{801, 601};
  const Vec2d center{400.25, 300.75};
  const auto grid = view::PlanetGrid::visible(center, 99.5, size);
  REQUIRE(grid);
  CHECK(grid->origin_pixels.approx({300.25, 200.75}));
  CHECK(grid->normalized_step * 99.5 == Catch::Approx(4.0));
  const Vec2d pan{0.5, -0.25};
  const auto translated = view::PlanetGrid::visible(center + pan, 99.5, size);
  REQUIRE(translated);
  CHECK(translated->origin_pixels.approx(grid->origin_pixels + pan));
  CHECK(translated->normalized_origin == grid->normalized_origin);

  const auto clipped = view::PlanetGrid::visible(center, 20000.0, size);
  REQUIRE(clipped);
  CHECK(clipped->extent.width <= 202);
  CHECK(clipped->extent.height <= 152);
  CHECK(clipped->origin_pixels.approx({-3.75, -3.25}));
  CHECK(clipped->normalized_step * 20000.0 == Catch::Approx(4.0));
  CHECK(clipped->origin_pixels.x + clipped->extent.width * 4.0 >= size.width);
  CHECK(clipped->origin_pixels.y + clipped->extent.height * 4.0 >= size.height);
  CHECK_FALSE(view::PlanetGrid::visible(center, 3.5, size));
  CHECK_FALSE(view::PlanetGrid::visible({-100.0, 5.0}, 10.0, size));
}

TEST_CASE("A visible atmosphere keeps the same grid when the surface is offscreen") {
  using namespace flop;
  const Vec2d center{-11.5, 24.0};
  const view::Viewport viewport{50, 50};
  CHECK_FALSE(view::PlanetGrid::visible(center, 10.0, viewport));
  const auto haze = view::PlanetGrid::visible(center, 10.0, viewport, 2.0);
  REQUIRE(haze);
  CHECK(haze->origin_pixels.x == Catch::Approx(-3.5));
  CHECK(haze->normalized_origin.x == Catch::Approx(0.8));
  CHECK(haze->normalized_step == Catch::Approx(0.4));
  CHECK(haze->extent.width == 1);
}

TEST_CASE("The planet surface rotates at committed UT without rotating the camera grid") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 8, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}}
       }}
  );
  view::CameraState camera{std::string{"Planet"}};
  camera.orientation_rad = 0.25;
  const auto before =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {801, 601}});
  REQUIRE_FALSE(world.tick(2.0).blocked);
  const auto after =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {801, 601}});
  const auto &first = before.draw.bodies.back();
  const auto &second = after.draw.bodies.back();
  CHECK(first.name == "Planet");
  CHECK(first.surface_angle_rad == Catch::Approx(-0.25));
  CHECK(second.surface_angle_rad - first.surface_angle_rad == Catch::Approx(std::numbers::pi / 2));
  CHECK(second.center_pixels == first.center_pixels);
  CHECK(second.radius_pixels == first.radius_pixels);
}

TEST_CASE("UI grid maps integer texels and excludes odd drawable remainders") {
  using namespace flop;
  const view::Viewport drawable{1001, 601};
  const auto grid = view::UiGrid::make(drawable);
  REQUIRE(grid);
  const auto size = grid->drawable_extent();
  CHECK(size.width == 1000);
  CHECK(size.height == 600);
  const Vec2d center{10.5, 20.5};
  CHECK(grid->to_drawable(center) == Vec2d{21, 41});
  CHECK(grid->pick(grid->to_drawable(center)) == center);
  CHECK(grid->pick({999.5, 599.5}) == Vec2d{499.75, 299.75});
  CHECK_FALSE(grid->pick({1000, 20}));
  CHECK_FALSE(grid->pick({20, 600}));
  CHECK_FALSE(grid->pick({-0.5, 20}));
  const auto compact = view::UiGrid::make(drawable, 1);
  REQUIRE(compact);
  CHECK(compact->pick({1000.5, 600.5}) == Vec2d{1000.5, 600.5});
  CHECK_FALSE(view::UiGrid::make({1, 601}));
  CHECK_FALSE(view::UiGrid::make(drawable, 0));
}

TEST_CASE("Inset UI texels move with the map at odd drawable positions") {
  using namespace flop;
  const auto grid = view::UiGrid::make({7, 5}, {101, 17});
  REQUIRE(grid);
  CHECK(grid->to_drawable({1, 1}) == Vec2d{103, 19});
  CHECK(grid->pick({106, 20}) == Vec2d{2.5, 1.5});
  CHECK_FALSE(grid->pick({100, 17}));
  CHECK_FALSE(grid->pick({107, 17}));
  CHECK_FALSE(grid->pick({101, 21}));
  const auto shifted = view::UiGrid::make({7, 5}, {102, 18});
  REQUIRE(shifted);
  CHECK(shifted->to_drawable({1, 1}) - grid->to_drawable({1, 1}) == Vec2d{1, 1});

  const auto unscaled = view::UiGrid::make({7, 5}, {101, 17}, 1);
  REQUIRE(unscaled);
  CHECK(unscaled->to_drawable({1, 1}) == Vec2d{102, 18});
  CHECK(unscaled->pick({107, 21}) == Vec2d{6, 4});
}

TEST_CASE("A map icon anchor can project just beyond the crop for clipping") {
  using namespace flop;
  const view::MapViewport viewport{{200, 100}, {200, 100}, {101, 17, 71, 51}, {60, 20, 71, 51}};
  CHECK_FALSE(viewport.to_drawable({59, 31}));
  CHECK(viewport.to_drawable({59, 31}, 16) == Vec2d{100, 28});
  CHECK_FALSE(viewport.to_drawable({43, 31}, 16));
}

TEST_CASE("Bitmap text measures glyph advances and preserves space and fallback") {
  using namespace flop;
  CHECK(view::font7x9::layout("").extent == Vec2d{});
  const auto layout = view::font7x9::layout("1. \xc2\xb5\n7");
  CHECK(layout.extent == Vec2d{32, 28});
  REQUIRE(layout.glyphs.size() == 4);
  CHECK(layout.glyphs[0].position == Vec2d{});
  CHECK(layout.glyphs[1].atlas_x == 156);
  CHECK(layout.glyphs[1].atlas_y == 1);
  CHECK(layout.glyphs[2].position == Vec2d{24, 0});
  CHECK(layout.glyphs[2].atlas_x == 167);
  CHECK(layout.glyphs[2].atlas_y == 15);
  CHECK(layout.glyphs[3].position == Vec2d{0, 14});

  const auto units = view::font7x9::layout(
      std::string(view::font7x9::delta_v) + "1" + std::string(view::font7x9::meters_per_second)
  );
  REQUIRE(units.glyphs.size() == 3);
  CHECK(units.extent == Vec2d{40, 14});
  CHECK(units.glyphs[0].from_symbols);
  CHECK(units.glyphs[0].atlas_x == 0);
  CHECK(units.glyphs[0].atlas_y == 66);
  CHECK_FALSE(units.glyphs[1].from_symbols);
  CHECK(units.glyphs[1].position == Vec2d{16, 0});
  CHECK(units.glyphs[2].from_symbols);
  CHECK(units.glyphs[2].atlas_x == 16);
  CHECK(units.glyphs[2].atlas_y == 66);
}

TEST_CASE("Apsis markers fade between half and one icon width") {
  using namespace flop::view;
  CHECK(MapOrbitMarkerDraw{OrbitMarkerKind::periapsis, {}, 16}.label_alpha(32) == 0);
  CHECK(MapOrbitMarkerDraw{OrbitMarkerKind::apoapsis, {}, 24}.label_alpha(32) == 0.5f);
  CHECK(MapOrbitMarkerDraw{OrbitMarkerKind::apoapsis, {}, 32}.label_alpha(32) == 1);
  CHECK(MapOrbitMarkerDraw{OrbitMarkerKind::soi_capture, {}, 0}.label_alpha(32) == 1);
}

TEST_CASE("Map body labels fade near the surface and near their parent") {
  using flop::view::MapDiscDraw;
  CHECK(MapDiscDraw{{}, 1, true}.label_alpha(32) == 1);
  CHECK(MapDiscDraw{{}, 6.4, true}.label_alpha(32) == 0.5f);
  CHECK(MapDiscDraw{{}, 8, true}.label_alpha(32) == 0);
  CHECK(MapDiscDraw{{}, 8, false, 80}.label_alpha(32) == 0);
  CHECK(MapDiscDraw{{}, 6.4, false, 80}.label_alpha(32) == 0.5f);
  CHECK(MapDiscDraw{{}, 1, false, 48}.label_alpha(32) == 1);
  CHECK(MapDiscDraw{{}, 1, false, 40}.label_alpha(32) == 0.5f);
  CHECK(MapDiscDraw{{}, 1, false, 32}.label_alpha(32) == 0);
}

TEST_CASE("Map samples the current world and projects nearby objects with an independent camera") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}
       }}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Child", {{4, 2}, {0, 1}}, 0},
       {std::numbers::pi / 2},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const view::Viewport viewport{800, 600};
  view::CameraState flight{id};
  auto map = view::make_map_camera(world, id, viewport);
  REQUIRE(map.anchor() == view::Focus{id});
  const auto initial = view::build_map_view({world, id, map, viewport});
  REQUIRE(initial.draw.bodies.size() == 2);
  CHECK(initial.draw.bodies[1].radius_pixels < viewport.height * 0.5);
  map.lens_span_meters = 14.4;
  map.position_meters = {1, -1};
  const auto frame = view::build_map_view({world, id, map, viewport});
  const auto flight_frame = flop::view::build_flight(
      flight, {world, id, {{"Root", "white", {}, {}, {}}, {"Child", "white", {}, {}, {}}}}
  );
  CHECK(frame.ut_sec == flight_frame.ut_sec);
  CHECK(flight.position_meters == Vec2d{});
  REQUIRE(frame.samples.size() == 3);
  const auto &root = frame.samples.front();
  CHECK(root.id == view::Focus{std::string("Root")});
  CHECK_FALSE(root.primary);
  const auto &craft = frame.samples.back();
  CHECK(craft.ut_sec == frame.ut_sec);
  CHECK(craft.origin_id == world.origin_id("Child"));
  CHECK(craft.primary == craft.origin_id);
  CHECK(craft.state.velocity.approx({0, 1}));
  CHECK(frame.draw.bodies[1].center_pixels.approx({150, 350}));
  REQUIRE(frame.draw.craft_symbols.size() == 1);
  CHECK(frame.draw.craft_symbols[0].center_pixels.approx({350, 250}));
  CHECK(frame.draw.craft_symbols[0].heading_rad == Catch::Approx(std::numbers::pi / 2));
  REQUIRE(frame.draw.labels.size() == 3);
  CHECK(frame.draw.labels[1].name == "Child");
  CHECK(frame.draw.labels[1].body_index == 1);
  CHECK(
      frame.draw.bodies[1].semimajor_axis_pixels ==
      Catch::Approx(1e11 * frame.projection.pixels_per_meter)
  );
  CHECK(frame.draw.labels[1].anchor_pixels == frame.draw.bodies[1].center_pixels);
  CHECK(frame.draw.labels[2].id == view::Focus{id});
  CHECK(frame.draw.labels[2].name == "Test");
  CHECK(frame.draw.labels[2].anchor_pixels == frame.draw.craft_symbols[0].center_pixels);
  const auto inset = view::MapPresentation{}.viewport(viewport);
  REQUIRE(inset);
  const auto fitted = view::build_map_view({world, id, map, viewport, {}, {}, {}, {}, &*inset});
  CHECK(
      fitted.projection.pixels_per_meter ==
      Catch::Approx(frame.projection.pixels_per_meter * inset->projection_scale)
  );
  REQUIRE(fitted.draw.craft_symbols.size() == 1);
  CHECK(fitted.draw.craft_symbols[0].center_pixels.approx(
      Vec2d{400, 300} + Vec2d{-50, -50} * inset->projection_scale
  ));
  view::CameraState rotated{id};
  rotated.orientation_rad = std::numbers::pi / 4;
  const auto turned = view::build_map_view({world, id, rotated, viewport});
  REQUIRE(turned.draw.craft_symbols.size() == 1);
  CHECK(turned.draw.craft_symbols[0].heading_rad == Catch::Approx(std::numbers::pi / 4));

  world.tick(0.02);
  const auto updated = view::build_map_view({world, id, map, viewport});
  const auto live = world.sample_live_craft(id);
  REQUIRE(live);
  REQUIRE(live->craft);
  CHECK(updated.ut_sec == live->ut_sec);
  CHECK(updated.samples.back().ut_sec == live->ut_sec);
  CHECK(updated.samples.back().origin_id == live->output_origin_id);
  CHECK(updated.samples.back().primary == live->craft->primary_origin_id);
  CHECK(updated.samples.back().state == live->state);
}

TEST_CASE("Map trajectory patches meet at their timed crossing through camera changes") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1000, 100, 86400, {}},
           {"Child", 1e4, 1, 86400, world::BodyOrbitConfig{"Root", 1e6, 0, 0, 0, 0}},
           {"Sibling", 1e4, 1, 86400, world::BodyOrbitConfig{"Root", 2e6, 0, 0, 0, 0}}
       }}
  );
  const auto root = world.origin_id("Root");
  const auto child = world.origin_id("Child");
  constexpr double crossing_ut = 1e5;
  const Vec2d child_position{1e4, 2e4};
  const auto origin = world.orbital_origins().offset(child, root, crossing_ut).position;
  const auto crossing = origin + child_position;
  const std::array paths{
      view::TrajectoryPath{
          root,
          {{0, crossing + Vec2d{2e5, 4e5}}, {crossing_ut, crossing}},
          false,
          {{view::OrbitMarkerKind::soi_capture, {crossing_ut, crossing}}}
      },
      view::TrajectoryPath{
          child,
          {{crossing_ut, child_position}, {crossing_ut + 700, {2e4, 18e4}}},
          false,
          {{view::OrbitMarkerKind::periapsis, {crossing_ut + 700, {2e4, 18e4}}}}
      },
  };
  view::CameraState camera{std::string{"Root"}, view::CameraZoom::map};
  camera.position_meters = origin;
  camera.lens_span_meters = 3e6;

  const auto check_crossing = [&](const view::CameraState &view_camera, view::Viewport size) {
    const auto frame =
        view::build_map_view({world, flop::world::CraftId::invalid, view_camera, size, paths});
    const auto &strips = frame.draw.trajectory_strips;
    REQUIRE(strips.size() == 3);
    REQUIRE(strips[0].vertices.size() == 4);
    REQUIRE(strips[1].vertices.size() == 4);
    REQUIRE(strips[2].vertices.size() == 4);
    const auto first_end = (strips[0].vertices[2] + strips[0].vertices[3]) * 0.5;
    const auto next_start = (strips[1].vertices[0] + strips[1].vertices[1]) * 0.5;
    CHECK(first_end.approx(next_start));
    const auto root_center = frame.draw.bodies[0].center_pixels;
    const auto child_center = frame.draw.bodies[1].center_pixels;
    const auto scale = frame.projection.pixels_per_meter;
    CHECK(next_start.approx(root_center + Vec2d{crossing.x, -crossing.y} * scale));
    const auto entry = (strips[2].vertices[0] + strips[2].vertices[1]) * 0.5;
    CHECK(entry.approx(child_center + Vec2d{child_position.x, -child_position.y} * scale));
    CHECK_FALSE(entry.approx(next_start));
    REQUIRE(frame.draw.orbit_markers.size() == 3);
    CHECK(frame.draw.orbit_markers.front().kind == view::OrbitMarkerKind::soi_capture);
    CHECK(frame.draw.orbit_markers.front().anchor_pixels.approx(next_start));
    CHECK(frame.draw.orbit_markers[1].kind == view::OrbitMarkerKind::soi_capture);
    CHECK(frame.draw.orbit_markers[1].anchor_pixels.approx(entry));
    CHECK(frame.draw.orbit_markers[2].kind == view::OrbitMarkerKind::periapsis);
    CHECK(frame.draw.orbit_markers[2].anchor_pixels.approx(
        (strips[2].vertices[2] + strips[2].vertices[3]) * 0.5
    ));
    REQUIRE(frame.visible_trajectories.size() == strips.size());
    // Both placements of the child patch light up together, and the route is continuous.
    CHECK(frame.draw.sweep.active);
    for (const auto &strip : strips)
      REQUIRE(strip.sweep.size() == strip.vertices.size());
    CHECK(strips[1].sweep == strips[2].sweep);
    CHECK(strips[0].sweep.front() == 0.0f);
    CHECK(strips[0].sweep.back() == Catch::Approx(strips[1].sweep.front()));
    CHECK(strips[2].sweep.back() == 1.0f);
    for (std::size_t i = 0; i < strips.size(); ++i) {
      const auto &strip = strips[i];
      CHECK((strip.vertices[0] - strip.vertices[1]).length() == Catch::Approx(3.0));
      CHECK(strip.color.a == 1.0f);
      CHECK(frame.visible_trajectories[i].first_strip == i);
      CHECK(frame.visible_trajectories[i].strip_count == 1);
    }
  };
  check_crossing(camera, {800, 600});
  camera.update({25, -30, 2}, 660, 484, 990, 968);
  check_crossing(camera, {990, 968});
  for (const std::string focus : {"Child", "Sibling"}) {
    view::CameraState other{focus};
    other.lens_span_meters = camera.lens_span_meters;
    other.position_meters =
        camera.position_meters - world.body_state(focus, world.ut_sec()).position;
    check_crossing(other, {800, 600});
  }

  // Pan between the forecast position and the current body without changing the paths.
  camera.lens_span_meters = 2.5e5;
  camera.position_meters = crossing;
  const auto at_crossing =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {800, 600}, paths});
  REQUIRE(at_crossing.visible_trajectories.size() == 2);
  CHECK(at_crossing.visible_trajectories[1].path_index == 1);
  CHECK(at_crossing.visible_trajectories[1].attachment == root);
  camera.position_meters = world.body_state("Child", world.ut_sec()).position + child_position;
  const auto at_child =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {800, 600}, paths});
  REQUIRE(at_child.visible_trajectories.size() == 1);
  CHECK(at_child.visible_trajectories.front().path_index == 1);
  CHECK(at_child.visible_trajectories.front().attachment == child);
}

TEST_CASE("A clipped trajectory placement keeps all of its visible strips") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 10, 86400, {}}}});
  const auto root = world.origin_id("Root");
  const std::array paths{
      view::TrajectoryPath{root, {{0, {-200, 35}}, {1, {200, 35}}}, false},
      view::TrajectoryPath{
          root,
          {{1, {200, 35}}, {2, {200, 10}}, {6, {-200, 10}}, {7, {-200, -20}}, {11, {200, -20}}},
          false
      }
  };
  view::CameraState camera{std::string{"Root"}};
  camera.lens_span_meters = 720;
  const auto map =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {200, 100}, paths});
  REQUIRE(map.draw.trajectory_strips.size() == 3);
  REQUIRE(map.visible_trajectories.size() == 2);
  const auto &placement = map.visible_trajectories[1];
  CHECK(placement.path_index == 1);
  CHECK(placement.attachment == root);
  CHECK(placement.first_strip == 1);
  CHECK(placement.strip_count == 2);
  REQUIRE(placement.intervals.size() == 2);
  CHECK(placement.intervals[0].begin_ut == 3);
  CHECK(placement.intervals[0].end_ut == 5);
  CHECK(placement.intervals[1].begin_ut == 8);
  CHECK(placement.intervals[1].end_ut == 10);
}

TEST_CASE("Map trajectories preserve separate endpoints for a loop in a moving frame") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1000, 10, 86400, {}},
           {"Planet", 1000, 10, 86400, world::BodyOrbitConfig{"Root", 1e6, 0, 0, 0, 0}},
           {"Child", 100, 1, 86400, world::BodyOrbitConfig{"Planet", 1e5, 0, 0, 0, 0}}
       }}
  );
  const auto root = world.origin_id("Root");
  const auto planet = world.origin_id("Planet");
  const auto child = world.origin_id("Child");
  std::array paths{
      view::TrajectoryPath{root, {{-2, {1e6, 0}}, {-1, {1e6, 5e4}}}, false},
      view::TrajectoryPath{planet, {{-1, {1e5, 5e4}}, {0, {1e5, 0}}}, false},
      view::TrajectoryPath{
          child,
          {{0, {2e4, 0}}, {200, {0, 2e4}}, {400, {-2e4, 0}}, {800, {2e4, 0}}},
          true,
          {{view::OrbitMarkerKind::soi_capture, {0, {2e4, 0}}},
           {view::OrbitMarkerKind::periapsis, {0, {2e4, 0}}},
           {view::OrbitMarkerKind::apoapsis, {400, {-2e3, 0}}}}
      }
  };
  paths.back().fade_out_begin_ut = 200;
  const view::Viewport size{800, 600};
  view::CameraState inertial{std::string{"Root"}};
  // Far enough out that the root frame is in view around the planet's SOI.
  inertial.lens_span_meters = 3e6;
  inertial.position_meters = world.body_state("Planet", world.ut_sec()).position;
  const auto moving =
      view::build_map_view({world, flop::world::CraftId::invalid, inertial, size, paths});
  // Root, planet (two placements), child (three placements).
  REQUIRE(moving.draw.trajectory_strips.size() == 6);
  const auto &planet_strip = moving.draw.trajectory_strips[3].vertices;
  REQUIRE(planet_strip.size() == 8);
  const auto planet_end = world.body_state("Planet", world.ut_sec()).position +
                          world.orbital_origins().offset(child, planet, 800).position;
  CHECK(
      ((planet_strip[6] + planet_strip[7]) * 0.5)
          .approx(moving.projection.project(planet_end - inertial.position_meters + Vec2d{2e4, 0}))
  );
  const auto &open_strip = moving.draw.trajectory_strips[4].vertices;
  REQUIRE(open_strip.size() == 8);
  const auto end = world.orbital_origins().offset(child, root, 800).position;
  CHECK(((open_strip[6] + open_strip[7]) * 0.5)
            .approx(moving.projection.project(end - inertial.position_meters + Vec2d{2e4, 0})));
  CHECK_FALSE(
      ((open_strip[0] + open_strip[1]) * 0.5).approx((open_strip[6] + open_strip[7]) * 0.5)
  );
  const auto &opacity = moving.draw.trajectory_strips.back().vertex_opacity;
  REQUIRE(opacity.size() == 8);
  CHECK(opacity[0] == 1);
  CHECK(opacity[1] == 1);
  CHECK(opacity[2] == 1);
  CHECK(opacity[4] == Catch::Approx(20.0 / 27.0));
  CHECK(opacity[6] == 0);
  CHECK(opacity[7] == 0);
  CHECK(moving.draw.trajectory_strips[3].vertex_opacity == opacity);
  CHECK(moving.draw.trajectory_strips[4].vertex_opacity == opacity);
  CHECK(moving.draw.trajectory_strips.front().vertex_opacity.empty());
  REQUIRE(moving.draw.orbit_markers.size() == 3);
  CHECK(moving.draw.orbit_markers.front().kind == view::OrbitMarkerKind::soi_capture);

  const auto child_only = std::span{paths}.last(1);
  const auto stationary =
      view::build_map_view({world, flop::world::CraftId::invalid, inertial, size, child_only});
  REQUIRE(stationary.draw.trajectory_strips.size() == 1);
  const auto &closed_strip = stationary.draw.trajectory_strips.front().vertices;
  CHECK(closed_strip == moving.draw.trajectory_strips.back().vertices);
  REQUIRE(closed_strip.size() == 8);
  CHECK(closed_strip[6] == closed_strip[0]);
  CHECK(closed_strip[7] == closed_strip[1]);
  REQUIRE(stationary.draw.orbit_markers.size() == 3);
  CHECK(stationary.draw.orbit_markers[1].kind == view::OrbitMarkerKind::periapsis);
  CHECK(stationary.draw.orbit_markers[2].kind == view::OrbitMarkerKind::apoapsis);
}

TEST_CASE("The map hides subterranean periapsis and apoapsis outside the primary SOI") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}
       }}
  );
  const auto child = world.origin_id("Child");
  const double soi = world.orbital_origins().origin(child).sphere_of_influence_radius;
  const view::TrajectorySample periapsis{0, {5e4, 0}};
  const view::TrajectorySample apoapsis{100, {-2 * soi, 0}};
  const std::array paths{view::TrajectoryPath{
      child,
      {periapsis, apoapsis},
      false,
      {{view::OrbitMarkerKind::periapsis, periapsis}, {view::OrbitMarkerKind::apoapsis, apoapsis}}
  }};
  view::CameraState camera{std::string{"Child"}};
  camera.lens_span_meters = 5e5;
  const auto frame =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {800, 600}, paths});
  REQUIRE(frame.draw.trajectory_strips.size() == 1);
  CHECK(frame.draw.orbit_markers.empty());
}

TEST_CASE("The complete body catalog supplies one closed parent-relative orbit per non-root body") {
  using namespace flop;
  const auto scene = app::load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  const auto &world = *scene.universe;
  const auto &origins = world.orbital_origins();
  const auto paths = view::sample_body_orbits(origins);
  REQUIRE(paths.size() + 1 == world.bodies().size());
  std::size_t index = 0;
  for (const auto &body : origins.origins()) {
    if (!body.parent) continue;
    const auto &body_path = paths.at(index++);
    CHECK(body_path.body == body.id);
    const auto &path = body_path.path;
    CHECK(path.origin_id == body.parent);
    CHECK(path.closed);
    CHECK(path.samples.front().position_meters.approx(body.orbit_about_parent->state.position));
    CHECK(path.samples.back().position_meters == path.samples.front().position_meters);
    view::CameraState camera{origins.origin(path.origin_id).name};
    const auto mu = origins.origin(path.origin_id).gravitational_parameter;
    camera.lens_span_meters = 3 * orbit::geometry(mu, *body.orbit_about_parent).apoapsis;
    const auto map = view::build_map_view(
        {world,
         flop::world::CraftId::invalid,
         camera,
         {1280, 720},
         {},
         std::span{&body_path, 1},
         scene.body_visuals}
    );
    CHECK(map.draw.bodies.size() == world.bodies().size());
    CHECK(map.draw.trajectory_strips.empty());
    REQUIRE(map.draw.body_orbit_strips.size() == 1);
    const auto visual =
        std::ranges::find(scene.body_visuals, body.name, &config::BodyVisualConfig::name);
    REQUIRE(visual != scene.body_visuals.end());
    const auto tint = parse_hex_color(visual->color);
    REQUIRE(tint);
    const auto expected = tint->srgb_to_linear();
    const auto color = map.draw.body_orbit_strips.front().color;
    CHECK(color.a == 1.0f);
    CHECK(color.r == expected.r);
    CHECK(color.g == expected.g);
    CHECK(color.b == expected.b);
  }
}

TEST_CASE("A moon's orbit follows its moving parent and its SOI follows the moon") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}},
           {"Moon", 20, 10, 86400, world::BodyOrbitConfig{"Planet", 2e4, 0, 0, 0, 0}}
       }}
  );
  const auto paths = view::sample_body_orbits(world.orbital_origins());
  REQUIRE(paths.size() == 2);
  view::CameraState camera{std::string{"Root"}, view::CameraZoom::map};
  camera.position_meters = world.body_state("Planet", world.ut_sec()).position;
  camera.lens_span_meters = 1e5;
  const auto check_geometry = [&](view::Viewport size) {
    const auto map =
        view::build_map_view({world, flop::world::CraftId::invalid, camera, size, {}, paths});
    REQUIRE(map.draw.body_orbit_strips.size() == 1);
    const auto &orbit = map.draw.body_orbit_strips.back().vertices;
    const auto planet = world.body_state("Planet", world.ut_sec()).position;
    const auto expected = map.projection.project(
        (planet - camera.position_meters) + paths.back().path.samples.front().position_meters
    );
    CHECK(((orbit[0] + orbit[1]) * 0.5).approx(expected));
    REQUIRE(map.draw.spheres_of_influence.size() == 1);
    const auto moon = map.draw.bodies.back().center_pixels;
    const double radius =
        world.orbital_origins().origin(world.origin_id("Moon")).sphere_of_influence_radius *
        map.projection.pixels_per_meter;
    const auto &soi = map.draw.spheres_of_influence.front();
    CHECK(soi.center_pixels.approx(moon));
    CHECK(soi.radius_pixels == Catch::Approx(radius));
  };
  check_geometry({800, 600});
  REQUIRE_FALSE(world.tick(2.0).blocked);
  camera.update({15, -10, 2}, 720, 540, 1080, 1080);
  camera.orientation_rad = 0.31;
  check_geometry({1080, 1080});

  camera.position_meters = world.body_state("Moon", world.ut_sec()).position;
  camera.lens_span_meters = 5500;
  const auto close =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {800, 600}, {}, paths});
  REQUIRE(close.draw.body_orbit_strips.size() == 1);
  const auto &orbit = close.draw.body_orbit_strips.back().vertices;
  REQUIRE(orbit.size() >= 4);
  CHECK((orbit[0] - orbit[1]).length() == Catch::Approx(2.0));
  const auto moon = close.draw.bodies.back().center_pixels;
  bool on_orbit = false;
  for (std::size_t i = 2; i < orbit.size(); i += 2) {
    const auto start = (orbit[i - 2] + orbit[i - 1]) * 0.5;
    const auto end = (orbit[i] + orbit[i + 1]) * 0.5;
    const auto chord = end - start;
    const auto along = std::clamp((moon - start).dot(chord) / chord.dot(chord), 0.0, 1.0);
    if ((start + along * chord - moon).length() < 0.4) on_orbit = true;
  }
  CHECK(on_orbit);
}

TEST_CASE("The SOI fill fades against the map viewport corners") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}}
       }}
  );
  const double radius =
      world.orbital_origins().origin(world.origin_id("Planet")).sphere_of_influence_radius;
  const view::Viewport size{800, 600};
  view::CameraState camera{std::string{"Planet"}};
  camera.lens_span_meters *= radius * camera.projection(size).pixels_per_meter / 520.0;

  const auto covered = view::build_map_view({world, flop::world::CraftId::invalid, camera, size});
  REQUIRE(covered.draw.spheres_of_influence.size() == 1);
  CHECK(
      covered.draw.spheres_of_influence.front().visibility ==
      Catch::Approx((500.0 / 520.0 - 0.8) / 0.4)
  );

  const auto resized =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {1280, 960}});
  REQUIRE(resized.draw.spheres_of_influence.size() == 1);
  CHECK(resized.draw.spheres_of_influence.front().visibility == 1.0);

  const double scale = camera.projection(size).pixels_per_meter;
  camera.position_meters.x = 150.0 / scale;
  const auto panned = view::build_map_view({world, flop::world::CraftId::invalid, camera, size});
  REQUIRE(panned.draw.spheres_of_influence.size() == 1);
  CHECK(panned.draw.spheres_of_influence.front().visibility == 0.5);

  camera.position_meters.x = 1050.0 / scale;
  CHECK(
      view::build_map_view({world, flop::world::CraftId::invalid, camera, size})
          .draw.spheres_of_influence.empty()
  );

  camera.position_meters.x = 0.0;
  camera.lens_span_meters *= 520.0 / 700.0;
  CHECK(
      view::build_map_view({world, flop::world::CraftId::invalid, camera, size})
          .draw.spheres_of_influence.empty()
  );
}

TEST_CASE("Route lines in their own frame ignore zoom in both directions") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 10, 86400, {}}}});
  const auto root = world.origin_id("Root");
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Root", {{10000, 0}, {0, 50}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const std::array paths{
      view::TrajectoryPath{root, {{0, {10000, 0}}, {100, {10000, 200}}}, false},
      view::TrajectoryPath{
          root,
          {{100, {10000, 200}}, {200, {10000, -200}}},
          false,
          {{view::OrbitMarkerKind::periapsis, {150, {10000, 0}}}}
      }
  };
  view::CameraState camera{id};
  const view::Viewport viewport{800, 600};
  // From a fraction of a pixel across to far closer than the orbit's scale.
  for (const double lens : {1e6, 1e3, 0.5}) {
    camera.lens_span_meters = lens;
    const auto map = view::build_map_view({world, id, camera, viewport, paths});
    REQUIRE(map.visible_trajectories.size() == 2);
    for (const auto &placement : map.visible_trajectories) {
      REQUIRE(placement.strip_count == 1);
      CHECK(map.draw.trajectory_strips.at(placement.first_strip).color.a == 1.0f);
    }
    REQUIRE(map.draw.orbit_markers.size() == 1);
    CHECK(map.draw.orbit_markers.front().trajectory_opacity == 1.0f);
  }
}

TEST_CASE("The map and inset show both orbits but only the subject owns the sweep and edits") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const double mu = world.body("Root").gravitational_parameter();
  const auto add = [&](double radius) {
    return world.add_craft(
        {"Test",
         craft::CraftOrbitState{"Root", {{radius, 0}, {0, std::sqrt(mu / radius)}}, 0},
         {},
         {{"Pod", "a", "A", {}, 0, {}, {}}},
         true},
        {{"Pod", "Pod", 1, true, {}}}
    );
  };
  const auto inner = add(5000);
  const auto outer = add(8000);
  view::ViewState views;
  views.map.camera.focus_on(std::string{"Root"});
  views.map.camera.lens_span_meters = 30000;
  const view::Viewport size{1280, 720};
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  app::ManeuverPlanner planner;
  const bool full = GENERATE(true, false);
  views.active = full ? view::ViewMode::map : view::ViewMode::flight;
  views.map.presentation.advance(1, full);
  for (const auto subject : {inner, outer}) {
    views.flight.subject = views.map.subject = subject;
    views.flight.camera.focus_on(subject);
    const auto screen = view::build_screen(
        views, {.active = views.active}, size, size, 0.016, world, visuals, planner
    );
    REQUIRE(screen.map);
    const auto &map = *screen.map;
    const auto &strips = map.draw.trajectory_strips;
    // The active craft can also have a separate, fading lookback strip.
    REQUIRE(strips.size() >= 2);
    REQUIRE(map.visible_trajectories.size() == 1);
    REQUIRE(map.visible_trajectories.front().first_strip == 1);
    const auto &active = strips[1];
    CHECK(strips.front().sweep.empty());
    CHECK(strips.front().color.a < active.color.a);
    CHECK_FALSE(active.sweep.empty());
    const auto radius = [&](const view::MapOrbitStripDraw &strip) {
      return map.projection.unproject((strip.vertices.at(0) + strip.vertices.at(1)) / 2).length();
    };
    CHECK(radius(strips.front()) == Catch::Approx(subject == inner ? 8000 : 5000).margin(1));
    CHECK(radius(active) == Catch::Approx(subject == inner ? 5000 : 8000).margin(1));
    CHECK(map.maneuver_placements.size() == 1);
    REQUIRE(map.maneuver.arcs.size() == 1);
    CHECK(
        map.projection.unproject(map.maneuver.arcs.front().points.at(0).target).length() ==
        Catch::Approx(radius(active))
    );
    for (const auto &marker : map.draw.orbit_markers)
      CHECK(marker.id.craft == subject);
    REQUIRE_FALSE(world.tick(0.1).blocked);
  }
}

TEST_CASE("The active orbit stays opaque when inspecting it away from the craft") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Sun", 2e8, 0, 0, 0, 0}}
       }}
  );
  constexpr double radius = 5000;
  const double mu = world.body("Planet").gravitational_parameter();
  const auto id = world.add_craft(
      {"Local",
       craft::CraftOrbitState{"Planet", {{radius, 0}, {0, std::sqrt(mu / radius)}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );

  view::MapTrajectory trajectory;
  const auto paths = trajectory.update(world, id);
  REQUIRE(paths.size() == 1);
  REQUIRE(paths.front().closed);

  view::CameraState camera{std::string{"Planet"}};
  camera.position_meters = {0, radius};
  const view::Viewport size{800, 600};
  for (const double lens : {500.0, 50.0}) {
    camera.lens_span_meters = lens;
    const auto map = view::build_map_view({world, id, camera, size, paths});
    REQUIRE(map.draw.craft_symbols.size() == 1);
    CHECK(map.draw.craft_symbols.front().center_pixels.x > size.width);
    REQUIRE(map.draw.trajectory_strips.size() == 1);
    CHECK(map.draw.trajectory_strips.front().color.a == 1.0f);
  }
}

TEST_CASE("Celestial orbit opacity fades with its unclipped projected diameter") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1000, 10, 86400, {}},
           {"Moon", 100, 1, 86400, world::BodyOrbitConfig{"Root", 1e4, 0, 0, 0, 0}}
       }}
  );
  const auto paths = view::sample_body_orbits(world.orbital_origins());
  const view::Viewport size{800, 600};
  view::CameraState camera{std::string{"Root"}};
  for (const auto [diameter, opacity] : {std::pair{24.0, 1.0f}, {16.0, 0.5f}}) {
    camera.lens_span_meters = 2e4 * 720 / diameter;
    const auto frame =
        view::build_map_view({world, flop::world::CraftId::invalid, camera, size, {}, paths});
    REQUIRE(frame.draw.body_orbit_strips.size() == 1);
    CHECK(frame.draw.body_orbit_strips.front().color.a == Catch::Approx(opacity));
  }
  camera.lens_span_meters = 2e4 * 720 / 7;
  const auto distant =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, size, {}, paths});
  CHECK(distant.draw.body_orbit_strips.empty());
  CHECK(distant.draw.bodies.size() == 2);
}

TEST_CASE("The map reveals parent orbits at the active primary's SOI boundary") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Sun", 2e8, 0, 0, 0, 0}}
       }}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{5000, 0}, {0, 50}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const auto planet = world.origin_id("Planet");
  const auto sun = world.origin_id("Sun");
  const double soi = world.orbital_origins().origin(planet).sphere_of_influence_radius;
  const auto planet_position = world.body_state("Planet", world.ut_sec()).position;
  const view::TrajectorySample marker{200, planet_position + Vec2d{0, 2 * soi}};
  const std::array paths{view::TrajectoryPath{
      sun,
      {{100, planet_position - Vec2d{0, soi}}, marker, {300, planet_position + Vec2d{0, 3 * soi}}},
      false,
      {{view::OrbitMarkerKind::periapsis, marker}}
  }};
  const auto body_orbits = view::sample_body_orbits(world.orbital_origins());
  view::CameraState camera{std::string{"Planet"}};
  const view::Viewport size{800, 600};
  const auto frame_at_radius = [&](double viewport_radius) {
    camera.lens_span_meters = 720 * viewport_radius / 500;
    return view::build_map_view({world, id, camera, size, paths, body_orbits});
  };

  const auto local = frame_at_radius(0.79 * soi);
  CHECK(local.draw.trajectory_strips.empty());
  CHECK(local.draw.body_orbit_strips.empty());

  const auto fade_start = frame_at_radius(0.8 * soi);
  for (const auto &strip : fade_start.draw.trajectory_strips)
    CHECK(strip.color.a == Catch::Approx(0).margin(1e-6));
  for (const auto &strip : fade_start.draw.body_orbit_strips)
    CHECK(strip.color.a == Catch::Approx(0).margin(1e-6));

  const auto approaching = frame_at_radius(1.15 * soi);
  REQUIRE(approaching.draw.trajectory_strips.size() == 1);
  REQUIRE(approaching.draw.body_orbit_strips.size() == 1);
  CHECK(approaching.draw.trajectory_strips.front().color.a == Catch::Approx(0.5));
  CHECK(approaching.draw.body_orbit_strips.front().color.a == Catch::Approx(0.5));

  const auto boundary = frame_at_radius(1.5 * soi);
  REQUIRE(boundary.draw.trajectory_strips.size() == 1);
  REQUIRE(boundary.draw.body_orbit_strips.size() == 1);
  CHECK(boundary.draw.trajectory_strips.front().color.a == 1.0f);
  CHECK(boundary.draw.body_orbit_strips.front().color.a == 1.0f);

  // Panning toward the boundary brings the space beyond it into view sooner.
  camera.position_meters = {0, 0.5 * soi};
  const auto toward_edge = frame_at_radius(0.5 * soi);
  REQUIRE(toward_edge.draw.trajectory_strips.size() == 1);
  // The planet sits 500 px below the center at 1000 px per SOI radius.
  const double farthest = std::hypot(400.0, 800.0) / 1000.0;
  const double t = (farthest - 0.8) / 0.7;
  CHECK(toward_edge.draw.trajectory_strips.front().color.a == Catch::Approx(t * t * (3 - 2 * t)));

  // Away from the SOI the parent frame is in view at any zoom.
  camera.position_meters = {0, 2.5 * soi};
  const auto outside = frame_at_radius(1.15 * soi);
  CHECK(outside.draw.spheres_of_influence.empty());
  REQUIRE(outside.draw.trajectory_strips.size() == 1);
  REQUIRE(outside.draw.body_orbit_strips.size() == 1);
  CHECK(outside.draw.trajectory_strips.front().color.a == 1.0f);
  CHECK(outside.draw.body_orbit_strips.front().color.a == 1.0f);

  camera.position_meters = {0, 2 * soi};
  const auto remote = frame_at_radius(0.15 * soi);
  REQUIRE(remote.draw.trajectory_strips.size() == 1);
  REQUIRE(remote.draw.body_orbit_strips.size() == 1);
  CHECK(remote.draw.trajectory_strips.front().color.a == 1.0f);
  CHECK(remote.draw.body_orbit_strips.front().color.a == 1.0f);
  REQUIRE(remote.draw.orbit_markers.size() == 1);
  CHECK(remote.draw.orbit_markers.front().trajectory_opacity == 1.0f);
}

TEST_CASE("A solar route stays fully visible past a planet it does not enter") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Sun", 2e8, 0, 0, 0, 0}},
           {"Other", 1000, 100, 86400, world::BodyOrbitConfig{"Sun", 2e8, 0, 0, 1.0, 0}}
       }}
  );
  const auto id = world.add_craft(
      {"Transfer",
       craft::CraftOrbitState{"Sun", {{1e8, 0}, {0, 900}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const auto sun = world.origin_id("Sun");
  const auto body_orbits = view::sample_body_orbits(world.orbital_origins());
  const auto planet = world.body_state("Planet", world.ut_sec()).position;
  const std::array paths{view::TrajectoryPath{
      sun, {{0, {1e8, 0}}, {100, planet}, {200, planet + Vec2d{0, 1e7}}}, false
  }};
  const view::Viewport size{800, 600};
  view::CameraState camera{id};
  camera.position_meters = planet - Vec2d{1e8, 0};
  camera.lens_span_meters = 2e4;
  const auto near = view::build_map_view({world, id, camera, size, paths, body_orbits});
  REQUIRE(near.draw.trajectory_strips.size() == 1);
  CHECK(near.draw.trajectory_strips.front().color.a == 1.0f);
  // Both orbits run through the planet, whose SOI hides the solar frame here.
  CHECK(near.draw.body_orbit_strips.empty());

  const auto &origins = world.orbital_origins();
  const double soi = origins.origin(world.origin_id("Planet")).sphere_of_influence_radius;
  camera.position_meters.y += 1.3 * soi;
  const auto leaving = view::build_map_view({world, id, camera, size, paths, body_orbits});
  CHECK(leaving.draw.spheres_of_influence.empty());
  REQUIRE(leaving.draw.trajectory_strips.size() == 1);
  CHECK(leaving.draw.trajectory_strips.front().color.a == 1.0f);

  camera.position_meters.y += 0.3 * soi;
  const auto panned = view::build_map_view({world, id, camera, size, paths, body_orbits});
  REQUIRE(panned.draw.trajectory_strips.size() == 1);
  REQUIRE(panned.draw.body_orbit_strips.size() == 2);
  CHECK(panned.draw.trajectory_strips.front().color.a == 1.0f);
  for (const auto &strip : panned.draw.body_orbit_strips)
    CHECK(strip.color.a == 1.0f);
}

TEST_CASE("A moon flyby stays readable while parent-frame lines fade inside the moon's SOI") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Sun", 2e8, 0, 0, 0, 0}},
           {"Moon", 50, 4, 86400, world::BodyOrbitConfig{"Planet", 2e5, 0, 0, 0, 0}}
       }}
  );
  const auto &origins = world.orbital_origins();
  const auto planet = world.origin_id("Planet");
  const auto moon = world.origin_id("Moon");
  const double moon_soi = origins.origin(moon).sphere_of_influence_radius;
  REQUIRE(2e5 < 0.5 * origins.origin(planet).sphere_of_influence_radius);
  const double mu = world.body("Planet").gravitational_parameter();
  const auto id = world.add_craft(
      {"Flyby",
       craft::CraftOrbitState{"Planet", {{2000, 0}, {0, std::sqrt(mu / 2000)}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );

  // A quarter lap of the moon later, the encounter is far from where the moon is now.
  const double encounter = 0.5 * std::numbers::pi * std::sqrt(std::pow(2e5, 3) / mu);
  const auto moon_at = [&](double t) { return origins.offset(moon, planet, t).position; };
  const auto moon_now = moon_at(world.ut_sec());
  const Vec2d entry{-0.9 * moon_soi, 0.3 * moon_soi};
  const Vec2d exit{0.9 * moon_soi, 0.3 * moon_soi};
  const view::TrajectorySample periapsis{encounter + 100, {0, 100}};
  const view::TrajectorySample low_return{encounter + 2000, {-2000, 0}};
  // The departure and the return both cross the moon's current position.
  std::vector paths{
      view::TrajectoryPath{
          planet,
          {{0, {2000, 0}}, {encounter / 2, moon_now}, {encounter, moon_at(encounter) + entry}},
          false
      },
      view::TrajectoryPath{
          moon,
          {{encounter, entry}, periapsis, {encounter + 200, exit}},
          false,
          {{view::OrbitMarkerKind::periapsis, periapsis}}
      },
      view::TrajectoryPath{
          planet,
          {{encounter + 200, moon_at(encounter + 200) + exit},
           {encounter + 1000, moon_now + Vec2d{0, 50}},
           low_return},
          false,
          {{view::OrbitMarkerKind::periapsis, low_return}}
      },
  };
  const auto body_orbits = view::sample_body_orbits(origins);
  const view::Viewport size{800, 600};
  const auto map_at = [&](view::CameraState &camera,
                          double viewport_radius,
                          std::span<const view::TrajectoryPath> route) {
    camera.lens_span_meters = 720 * viewport_radius / 500;
    return view::build_map_view({world, id, camera, size, route, body_orbits});
  };
  const auto marker_at = [](const view::MapViewSnapshot &map, double marker_ut) {
    const auto marker =
        std::ranges::find(map.draw.orbit_markers, marker_ut, &view::MapOrbitMarkerDraw::ut_sec);
    REQUIRE(marker != map.draw.orbit_markers.end());
    return marker->trajectory_opacity;
  };
  const auto placement_opacity = [](const view::MapViewSnapshot &map,
                                    const view::VisibleTrajectory &p) {
    return map.draw.trajectory_strips[p.first_strip].color.a;
  };
  view::CameraState at_moon{std::string{"Moon"}};

  // Deep at the moon, only the attached flyby remains.
  const auto close = map_at(at_moon, 0.1 * moon_soi, paths);
  REQUIRE(close.visible_trajectories.size() == 1);
  CHECK(close.visible_trajectories.front().path_index == 1);
  CHECK(close.visible_trajectories.front().attachment == moon);
  CHECK(placement_opacity(close, close.visible_trajectories.front()) == 1.0f);
  CHECK(marker_at(close, periapsis.ut_sec) == 1.0f);
  CHECK(marker_at(close, low_return.ut_sec) == 0.0f);
  CHECK(close.draw.body_orbit_strips.empty());

  // A route that never enters the moon's SOI ignores it.
  const auto passing = map_at(at_moon, 0.1 * moon_soi, std::span{paths}.first(1));
  REQUIRE(passing.visible_trajectories.size() == 1);
  CHECK(passing.visible_trajectories.front().attachment == planet);
  CHECK(placement_opacity(passing, passing.visible_trajectories.front()) == 1.0f);

  // Zooming out reveals the planet frame. The solar frame stays hidden inside the planet's SOI.
  const auto revealing = map_at(at_moon, 1.15 * moon_soi, paths);
  REQUIRE(revealing.visible_trajectories.size() == 3);
  for (const auto &placement : revealing.visible_trajectories) {
    CHECK(
        placement_opacity(revealing, placement) ==
        Catch::Approx(placement.attachment == moon ? 1.0 : 0.5)
    );
  }
  REQUIRE(revealing.draw.body_orbit_strips.size() == 1);
  CHECK(revealing.draw.body_orbit_strips.front().color.a == Catch::Approx(0.5));

  // A shorter verified forecast does not change the fade at a fixed camera.
  auto prefix = paths;
  prefix.back().samples.pop_back();
  prefix.back().markers.clear();
  const auto partial = map_at(at_moon, 1.15 * moon_soi, prefix);
  const auto return_lap = std::ranges::find(
      partial.visible_trajectories, std::size_t{2}, &view::VisibleTrajectory::path_index
  );
  REQUIRE(return_lap != partial.visible_trajectories.end());
  CHECK(placement_opacity(partial, *return_lap) == Catch::Approx(0.5));

  // At the predicted encounter the parent-frame copy of the flyby is fully visible.
  view::CameraState at_encounter{std::string{"Planet"}};
  at_encounter.position_meters = moon_at(periapsis.ut_sec) + periapsis.position_meters;
  const auto encounter_view = map_at(at_encounter, 0.1 * moon_soi, paths);
  REQUIRE(encounter_view.visible_trajectories.size() == 1);
  CHECK(encounter_view.visible_trajectories.front().path_index == 1);
  CHECK(encounter_view.visible_trajectories.front().attachment == planet);
  CHECK(placement_opacity(encounter_view, encounter_view.visible_trajectories.front()) == 1.0f);

  // In low orbit the return lap and its periapsis stay visible; the solar frame does not.
  view::CameraState low_orbit{std::string{"Planet"}};
  low_orbit.position_meters = low_return.position_meters;
  const auto returning = map_at(low_orbit, 3000, paths);
  const auto lap = std::ranges::find(
      returning.visible_trajectories, std::size_t{2}, &view::VisibleTrajectory::path_index
  );
  REQUIRE(lap != returning.visible_trajectories.end());
  CHECK(lap->attachment == planet);
  CHECK(placement_opacity(returning, *lap) == 1.0f);
  CHECK(marker_at(returning, low_return.ut_sec) == 1.0f);
  CHECK(returning.draw.body_orbit_strips.empty());
}

TEST_CASE("The map requests forecast coverage and replaces its trajectory after a burn") {
  using namespace flop;
  const auto scene = app::load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
  const auto &craft = world.craft(id);
  const auto &seed = craft.orbit_state();
  const auto mu = world.orbital_origins().origin(seed.origin_id).gravitational_parameter;
  const double period = orbit::geometry(mu, seed).period;
  REQUIRE(std::isfinite(period));
  const view::Viewport size{800, 600};
  const auto camera = view::make_map_camera(world, id, size);
  view::MapTrajectory trajectory;

  const auto initial_paths = trajectory.update(world, id);
  REQUIRE_FALSE(initial_paths.empty());
  CHECK(trajectory.forecast().segments.searched_through == Catch::Approx(world.ut_sec() + period));
  const auto initial = view::build_map_view({world, id, camera, size, initial_paths});
  REQUIRE_FALSE(initial.draw.trajectory_strips.empty());
  REQUIRE(initial.draw.orbit_markers.size() == 2);
  const auto &strip = initial.draw.trajectory_strips.front().vertices;
  for (const auto &marker : initial.draw.orbit_markers) {
    bool on_path = false;
    for (std::size_t i = 0; i + 1 < strip.size(); i += 2) {
      on_path |= ((strip[i] + strip[i + 1]) * 0.5).approx(marker.anchor_pixels);
    }
    CHECK(on_path);
  }
  const auto initial_revision = trajectory.forecast().forecast_revision;
  const double initial_path_start = initial_paths.front().samples.front().ut_sec;
  REQUIRE_FALSE(world.tick(0.4).blocked);
  const auto coast = trajectory.update(world, id);
  REQUIRE_FALSE(coast.empty());
  CHECK(coast.front().samples.front().ut_sec == initial_path_start);
  CHECK(trajectory.forecast().forecast_revision == initial_revision);
  REQUIRE(coast.front().closed);
  const auto coasting_map = view::build_map_view({world, id, camera, size, coast});
  REQUIRE_FALSE(coasting_map.draw.trajectory_strips.empty());
  const auto &loop = coasting_map.draw.trajectory_strips.front().vertices;
  REQUIRE(loop.size() >= 4);
  CHECK(loop[0] == loop[loop.size() - 2]);
  CHECK(loop[1] == loop.back());

  const auto before_burn = craft.seed_revision();
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(id)->control().set_throttle(1.0);
  REQUIRE_FALSE(world.tick(0.4).blocked);
  REQUIRE(craft.seed_revision() != before_burn);
  const auto updated_paths = trajectory.update(world, id);
  REQUIRE_FALSE(updated_paths.empty());
  CHECK(updated_paths.front().samples.front().ut_sec == world.ut_sec());
  CHECK(trajectory.forecast().source_seed_revision == craft.seed_revision());
  const auto live = world.sample_live_craft(id);
  REQUIRE(live);
  CHECK(updated_paths.front().samples.front().position_meters.approx(live->state.position));
  const auto updated = view::build_map_view({world, id, camera, size, updated_paths});
  REQUIRE_FALSE(updated.draw.trajectory_strips.empty());
  const auto strip_vertices = &view::MapOrbitStripDraw::vertices;
  CHECK_FALSE(
      std::ranges::equal(
          updated.draw.trajectory_strips,
          initial.draw.trajectory_strips,
          {},
          strip_vertices,
          strip_vertices
      )
  );
}

TEST_CASE("An active burn updates the open map trajectory through its draw boundary") {
  using namespace flop;
  const bool solar = GENERATE(false, true);
  CAPTURE(solar);
  world::Universe world(
      {.bodies =
           {{"Sun", 3e6, 9.8, 86400, {}},
            {"Planet", 1000, 5, 86400, world::BodyOrbitConfig{"Sun", 2e9, 0, 0, 0, 0}}},
       .resources = {{"NTO", "N2O4", 1.0, craft::ResourceFlow::stage}}}
  );
  const std::string primary = solar ? "Sun" : "Planet";
  const auto frame = world.origin_id(primary);
  const auto &origins = world.orbital_origins();
  const double radius = solar ? 4e9 : origins.origin(frame).sphere_of_influence_radius;
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{
           primary,
           solar ? orbit::StateVectors{{1e8, 0}, {0, 3000}}
                 : orbit::StateVectors{{5000, 0}, {0, 55}},
           0
       },
       {},
       {{"Pod",
         "a",
         "A",
         {},
         0,
         {},
         {{"EnginePlugin",
           true,
           craft::plugin::EngineConfig{
               .isp_sec = 100,
               .thrust_newtons = 1,
               .thrust_direction = {0, 1},
               .propellant_ratio = {{"NTO", 1}}
           }},
          {"ResourceContainerPlugin",
           true,
           craft::plugin::ResourceConfig{{{"NTO", 1}}, {{"NTO", 1}}, {}}}}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  // This craft has no command pod: set throttle directly for the burn, as a session cannot.
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(id)->control().set_throttle(1);
  const auto &craft = world.craft(id);
  view::MapTrajectory trajectory;
  for (int tick = 0; tick < 3; ++tick) {
    const auto previous_revision = craft.seed_revision();
    REQUIRE_FALSE(world.tick(0.1).blocked);
    REQUIRE(craft.seed_revision() != previous_revision);
    const auto live = world.sample_live_craft(id);
    REQUIRE(live);
    const auto paths = trajectory.update(world, id);
    REQUIRE_FALSE(paths.empty());
    const auto &path = paths.front();
    REQUIRE(path.origin_id == frame);
    CHECK_FALSE(path.closed);
    CHECK(path.samples.front().ut_sec == world.ut_sec());
    CHECK(path.samples.front().position_meters.approx(live->state.position));
    CHECK(path.samples.back().position_meters.length() == Catch::Approx(radius));
    if (!solar) {
      const auto escape = std::ranges::find(
          path.markers, view::OrbitMarkerKind::soi_escape, &view::TrajectoryMarker::kind
      );
      REQUIRE(escape != path.markers.end());
      CHECK(escape->sample.ut_sec == path.samples.back().ut_sec);
    }
  }
}

TEST_CASE("The map draws the verified prefix while its forecast request is incomplete") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Planet", 10, 1e6, 86400, {}},
           {"Moon", 1, 5e4, 86400, world::BodyOrbitConfig{"Planet", 10000, 0, 0, 0, 0}}
       }}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{10075, -600}, {0, 140}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const auto &craft = world.craft(id);
  const double period =
      orbit::geometry(world.body("Planet").gravitational_parameter(), craft.orbit_state()).period;
  view::MapTrajectory trajectory;
  const auto paths = trajectory.update(world, id, 1);
  REQUIRE_FALSE(paths.empty());
  const auto &coverage = trajectory.forecast().segments;
  CHECK(coverage.searched_through < world.ut_sec() + period);
  CHECK(paths.back().samples.back().ut_sec <= coverage.searched_through);
  CHECK(trajectory.coverage().orbit_limited);
  const view::Viewport size{800, 600};
  const auto map =
      view::build_map_view({world, id, view::make_map_camera(world, id, size), size, paths});
  CHECK_FALSE(map.draw.trajectory_strips.empty());

  const double initial_end = coverage.searched_through;
  const auto extended = trajectory.update(world, id);
  REQUIRE_FALSE(extended.empty());
  CHECK(coverage.searched_through > initial_end);

  // The Moon interrupts a finite-period orbit before the craft can return to its start.
  REQUIRE(std::isfinite(period));
  REQUIRE_FALSE(extended.front().closed);
  REQUIRE(extended.front().samples.back().ut_sec < period);
  REQUIRE(extended.size() >= 2);
  REQUIRE(extended[1].origin_id == world.origin_id("Moon"));
  const auto camera = view::make_map_camera(world, id, size);
  const auto crossing_ut = extended.front().samples.back().ut_sec;
  for (int step = 0; step < 2; ++step) {
    REQUIRE_FALSE(world.tick(crossing_ut / 4).blocked);
    const auto coast = trajectory.update(world, id);
    REQUIRE_FALSE(coast.empty());
    CHECK(coast.front().samples.front().ut_sec == 0);
    const auto frame = view::build_map_view({world, id, camera, size, coast});
    REQUIRE(frame.draw.craft_symbols.size() == 1);
    REQUIRE(frame.draw.trajectory_strips.size() >= 2);
    const auto &strip = frame.draw.trajectory_strips.front().vertices;
    REQUIRE(strip.size() >= 4);
    CHECK(((strip[0] + strip[1]) * 0.5).approx(frame.draw.craft_symbols.front().center_pixels));
    const auto &next = frame.draw.trajectory_strips[1].vertices;
    REQUIRE(next.size() >= 4);
    CHECK(((strip[strip.size() - 2] + strip.back()) * 0.5).approx((next[0] + next[1]) * 0.5));

    // The same crossing as a background route still starts at its own live symbol.
    const std::array others{view::CraftRoute{id, coast}};
    const auto background = view::build_map_view(
        {.universe = world,
         .subject = world::CraftId::invalid,
         .camera = camera,
         .viewport = size,
         .other_routes = others}
    );
    REQUIRE(background.draw.trajectory_strips.size() >= 2);
    const auto &vertices = background.draw.trajectory_strips.front().vertices;
    CHECK(((vertices.at(0) + vertices.at(1)) * 0.5)
              .approx(frame.draw.craft_symbols.front().center_pixels));
    CHECK(background.draw.orbit_markers.empty());
    CHECK(background.maneuver.arcs.empty());
    CHECK_FALSE(background.draw.sweep.active);
  }
}

TEST_CASE("The map requests an open forecast through verified escape on its first update") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Sun", 3e6, 9.8, 86400, {}},
           {"Planet", 1000, 5, 86400, world::BodyOrbitConfig{"Sun", 2e9, 0, 0, 0, 0}}
       }}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{5000, 0}, {0, 55}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  auto &craft = world.craft(id);
  const auto &origins = world.orbital_origins();
  const auto planet = world.origin_id("Planet");
  const auto sun = world.origin_id("Sun");
  const auto expected_escape = orbit::first_soi_escape(origins, craft.orbit_state(), 0, 1e6);
  REQUIRE(expected_escape.crossing_ut);
  REQUIRE(*expected_escape.crossing_ut > 3600);

  view::MapTrajectory trajectory;
  auto paths = trajectory.update(world, id);
  REQUIRE_FALSE(paths.empty());
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(*expected_escape.crossing_ut));
  REQUIRE(paths.size() >= 2);
  CHECK(paths.front().origin_id == planet);
  CHECK(paths[1].origin_id == sun);
  CHECK(paths.front().samples.front().ut_sec == 0);
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(*expected_escape.crossing_ut));
  const auto crossing = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::soi_escape, &view::TrajectoryMarker::kind
  );
  REQUIRE(crossing != paths.front().markers.end());
  CHECK(crossing->sample.ut_sec == paths[1].samples.front().ut_sec);

  const auto &arrival = trajectory.forecast().segments.patches[1];
  const double arrival_period =
      orbit::geometry(origins.origin(sun).gravitational_parameter, arrival.orbit).period;
  REQUIRE(std::isfinite(arrival_period));
  const double arrival_end = arrival.begin_ut + arrival_period;
  CHECK(trajectory.forecast().segments.searched_through >= arrival_end);

  const auto revision = trajectory.forecast().forecast_revision;
  REQUIRE_FALSE(paths.empty());
  const auto periapsis = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::periapsis, &view::TrajectoryMarker::kind
  );
  REQUIRE(periapsis != paths.front().markers.end());
  CHECK(periapsis->sample.ut_sec == 0);
  const auto old_periapsis = periapsis->sample.position_meters;
  view::CameraState camera{std::string{"Planet"}};
  camera.lens_span_meters = 2e4;
  auto following = view::make_map_camera(world, id, {800, 600});
  following.lens_span_meters = 4 * origins.origin(planet).sphere_of_influence_radius;
  const auto local = view::build_map_view({world, id, following, {800, 600}, paths});
  REQUIRE(local.visible_trajectories.size() == 3);
  CHECK(local.visible_trajectories[0].attachment == sun);
  CHECK(local.visible_trajectories[0].path_index == 0);
  const auto &native = local.visible_trajectories[1];
  CHECK(native.attachment == planet);
  CHECK(native.path_index == 0);
  CHECK(local.visible_trajectories[2].attachment == sun);
  CHECK(local.visible_trajectories[2].path_index == 1);
  CHECK(local.draw.trajectory_strips[local.visible_trajectories[2].first_strip].color.a == 1.0f);
  const auto &escape = local.draw.trajectory_strips[native.first_strip].vertices;
  REQUIRE(escape.size() >= 4);
  const auto marker = std::ranges::find(
      local.draw.orbit_markers, view::OrbitMarkerKind::soi_escape, &view::MapOrbitMarkerDraw::kind
  );
  REQUIRE(marker != local.draw.orbit_markers.end());
  CHECK(marker->crossing_body == "Planet");
  CHECK(marker->trajectory_opacity == 1.0f);
  CHECK(marker->anchor_pixels.approx((escape[escape.size() - 2] + escape.back()) * 0.5));
  view::CameraState solar{std::string{"Sun"}};
  solar.lens_span_meters = 2e10;
  const auto overview = view::build_map_view({world, id, solar, {800, 600}, paths});
  // Route lines never fade with zoom-out, so the escape is still drawn in the solar frame.
  CHECK(std::ranges::any_of(overview.visible_trajectories, [&](const auto &placement) {
    return placement.path_index == 0 && placement.attachment == sun;
  }));
  const auto arrival_placement = std::ranges::find(
      overview.visible_trajectories, std::size_t{1}, &view::VisibleTrajectory::path_index
  );
  REQUIRE(arrival_placement != overview.visible_trajectories.end());
  const auto &arrival_strip =
      overview.draw.trajectory_strips[arrival_placement->first_strip].vertices;
  REQUIRE(arrival_strip.size() >= 4);
  const auto arrival_start = (arrival_strip[0] + arrival_strip[1]) * 0.5;
  const auto &exit_sample = paths.front().samples.back();
  const auto exit_solar =
      exit_sample.position_meters + origins.offset(planet, sun, exit_sample.ut_sec).position;
  CHECK(arrival_start.approx(overview.projection.project(exit_solar)));
  CHECK(std::ranges::count_if(local.draw.orbit_markers, [](const auto &event) {
          return event.kind == view::OrbitMarkerKind::soi_escape;
        }) == 2);
  CHECK(std::ranges::any_of(overview.draw.orbit_markers, [&](const auto &event) {
    return event.kind == view::OrbitMarkerKind::soi_escape && event.trajectory_opacity == 1.0f &&
           event.anchor_pixels.approx(arrival_start);
  }));
  for (const double step : {5.0, 5.0}) {
    REQUIRE_FALSE(world.tick(step).blocked);
    paths = trajectory.update(world, id);
    REQUIRE_FALSE(paths.empty());
    CHECK(trajectory.forecast().forecast_revision == revision);
    CHECK(paths.front().samples.front().ut_sec == 0);

    const auto live = world.sample_live_craft(id);
    REQUIRE(live);
    const auto map = view::build_map_view({world, id, camera, {800, 600}, paths});
    REQUIRE_FALSE(map.draw.trajectory_strips.empty());
    const auto &strip = map.draw.trajectory_strips.front().vertices;
    REQUIRE(strip.size() >= 4);
    CHECK(((strip[0] + strip[1]) * 0.5).approx(map.projection.project(live->state.position)));
    CHECK(std::ranges::none_of(map.draw.orbit_markers, [&](const auto &marker) {
      return marker.kind == view::OrbitMarkerKind::periapsis &&
             marker.anchor_pixels.approx(map.projection.project(old_periapsis));
    }));
  }
}

TEST_CASE("The live open conic has a short fading lookback independent of forecast coverage") {
  using namespace flop;
  world::Universe world({.bodies = {{"Sun", 1000, 10, 86400, {}}}});
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Sun", {{10000, 0}, {20, 80}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const auto &craft = world.craft(id);
  view::CameraState camera{id};
  const view::Viewport size{800, 600};
  const auto check_tail = [](const view::MapViewSnapshot &map) {
    const auto &tail = map.draw.trajectory_strips.back();
    REQUIRE(tail.vertices.size() >= 4);
    REQUIRE(tail.vertex_opacity.size() == tail.vertices.size());
    CHECK(tail.vertex_opacity[0] == 0);
    CHECK(tail.vertex_opacity[1] == 0);
    CHECK(tail.vertex_opacity.back() == 1);
    CHECK(std::ranges::is_sorted(tail.vertex_opacity));
    const auto midpoint = [&](std::size_t vertex) {
      return (tail.vertices[vertex] + tail.vertices[vertex + 1]) * 0.5;
    };
    CHECK(midpoint(tail.vertices.size() - 2).approx(map.draw.craft_symbols.front().center_pixels));
    double length = 0;
    for (std::size_t i = 2; i < tail.vertices.size(); i += 2)
      length += (midpoint(i) - midpoint(i - 2)).length();
    CHECK(length == Catch::Approx(48).margin(1e-6));
    return midpoint(0);
  };

  REQUIRE(craft.forecast().segments.patches.empty());
  for (const double zoom : {720.0, 14400.0}) {
    camera.lens_span_meters = zoom;
    const auto map = view::build_map_view({world, id, camera, size});
    REQUIRE(map.draw.trajectory_strips.size() == 1);
    CHECK(map.visible_trajectories.empty());
    CHECK_FALSE(map.draw.sweep.active);
    const auto tail_start = check_tail(map);
    CHECK(tail_start.x < map.draw.craft_symbols.front().center_pixels.x);
    CHECK(tail_start.y > map.draw.craft_symbols.front().center_pixels.y);
  }
  CHECK(craft.forecast().segments.patches.empty());

  view::MapTrajectory trajectory;
  const auto paths = trajectory.update(world, id);
  REQUIRE(paths.size() == 1);
  CHECK(paths.front().samples.front().ut_sec == world.ut_sec());
  const auto map = view::build_map_view({world, id, camera, size, paths});
  REQUIRE(map.draw.trajectory_strips.size() == 2);
  REQUIRE(map.visible_trajectories.size() == 1);
  REQUIRE(map.visible_trajectories.front().intervals.size() == 1);
  CHECK(map.visible_trajectories.front().intervals.front().begin_ut == world.ut_sec());
  (void)check_tail(map);
  const auto &future = map.draw.trajectory_strips.front();
  REQUIRE_FALSE(future.sweep.empty());
  const auto &tail = map.draw.trajectory_strips.back();
  REQUIRE(tail.sweep.size() == tail.vertices.size());
  for (const float sweep : tail.sweep)
    CHECK(sweep == future.sweep.front());
}

TEST_CASE("The sweep spans the visible moments and keeps hidden time between them") {
  using flop::view::SweepPatch;
  using flop::view::SweepTimeline;
  constexpr double hour = 3600;
  constexpr double day = 24 * hour;
  constexpr double year = 365 * day;
  // A departure and a return in view, with a hidden year in solar orbit between them.
  const std::vector<SweepPatch> returning{
      {0, hour, false, {{0, hour}}},
      {hour, hour + year, false},
      {hour + year, hour + year + day, true, {{hour + year, hour + year + day}}},
  };
  const auto timeline = SweepTimeline::make(returning);
  REQUIRE(timeline.spans().size() == 3);
  CHECK_FALSE(timeline.periodic());
  const double minimum = 0.2 / 3;
  CHECK(*timeline.position(0, 0) == 0);
  CHECK(*timeline.position(0, hour) == Catch::Approx(minimum));
  CHECK(*timeline.position(2, hour + year) == Catch::Approx(1 - minimum));
  CHECK(*timeline.position(2, hour + year + day) == 1);
  // Halfway through the year is halfway through its share of the pass.
  CHECK(*timeline.position(1, hour + year / 2) == Catch::Approx(0.5));

  // Time before the first and after the last visible moment is not swept.
  const std::vector<SweepPatch> escaping{
      {0, 2 * day, false, {{day / 2, 2 * day}}},
      {2 * day, 2 * day + year, false},
  };
  const auto escape = SweepTimeline::make(escaping);
  REQUIRE(escape.spans().size() == 1);
  CHECK(*escape.position(0, day / 2) == 0);
  CHECK(*escape.position(0, 2 * day) == 1);
  CHECK_FALSE(escape.position(1, 3 * day));

  // Duration sets the share once both patches are above the minimum.
  const std::vector<SweepPatch> even{
      {0, 3 * hour, false, {{0, 3 * hour}}},
      {3 * hour, 4 * hour, false, {{3 * hour, 4 * hour}}},
  };
  CHECK(*SweepTimeline::make(even).position(1, 3 * hour) == Catch::Approx(0.75));

  CHECK(SweepTimeline::make(std::vector<SweepPatch>{{0, hour, false}}).empty());
}

TEST_CASE("A complete visible lap sweeps without a seam") {
  using flop::view::SweepPatch;
  using flop::view::SweepTimeline;
  const std::vector<SweepPatch> lap{{100, 200, true, {{100, 140}, {160, 200}}}};
  const auto whole = SweepTimeline::make(lap);
  CHECK(whole.periodic());
  // Past the seam the loop continues into the next pass.
  CHECK(*whole.position(0, 210) == Catch::Approx(1.1));

  const std::vector<SweepPatch> partial{{100, 200, true, {{120, 180}}}};
  const auto chord = SweepTimeline::make(partial);
  CHECK_FALSE(chord.periodic());
  CHECK(*chord.position(0, 119) == 0);
  CHECK(*chord.position(0, 150) == Catch::Approx(0.5));
  // Stroke padding can extend a little beyond the swept interval.
  CHECK(*chord.position(0, 181) == 1);
}

TEST_CASE("A refreshed orbit keeps its sweep anchored to the same position") {
  using flop::view::SweepPatch;
  using flop::view::SweepTimeline;
  const auto before = SweepTimeline::make(
      std::vector<SweepPatch>{
          {100, 200, true, {{100, 200}}, 20},
      }
  );
  const auto after = SweepTimeline::make(
      std::vector<SweepPatch>{
          {150, 250, true, {{150, 250}}, 20},
      }
  );
  REQUIRE(before.periodic());
  REQUIRE(after.periodic());
  // The shader wraps positions modulo one, even across the refreshed seam.
  CHECK(
      std::fmod(*before.position(0, 175), 1.0) ==
      Catch::Approx(std::fmod(*after.position(0, 175), 1.0))
  );
}

TEST_CASE("A clipped solar arrival spends its sweep time on the visible arcs") {
  using flop::view::SweepPatch;
  using flop::view::SweepTimeline;
  constexpr double day = 86400;
  // The escape and two days of the year-long solar lap are in view.
  // The first day is visible in both placements of the same patch.
  const std::vector<SweepPatch> patches{
      {0, 2 * day, false, {{0, 2 * day}}},
      {2 * day,
       367 * day,
       true,
       {{366 * day, 367 * day}, {2 * day, 3 * day}, {2.5 * day, 3 * day}}},
  };
  const auto timeline = SweepTimeline::make(patches);
  REQUIRE(timeline.spans().size() == 2);
  CHECK_FALSE(timeline.periodic());
  CHECK(*timeline.position(0, 2 * day) == Catch::Approx(0.5));
  CHECK(*timeline.position(1, 2 * day) == Catch::Approx(0.5));
  CHECK(*timeline.position(1, 2.5 * day) == Catch::Approx(0.625));
  CHECK(*timeline.position(1, 3 * day) == Catch::Approx(0.75));
  CHECK(*timeline.position(1, 366 * day) == Catch::Approx(0.75));
  CHECK(*timeline.position(1, 366.5 * day) == Catch::Approx(0.875));
  CHECK(*timeline.position(1, 367 * day) == 1);
}

TEST_CASE("A clipped return ellipse never interpolates the sweep backward at its seam") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 10, 86400, {}}}});
  const auto root = world.origin_id("Root");
  std::array paths{
      view::TrajectoryPath{root, {{0, {80, -25}}, {20, {100, 0}}}, false},
      view::TrajectoryPath{
          root,
          {{20, {100, 0}},
           {30, {70, 35}},
           {40, {0, 50}},
           {60, {-100, 0}},
           {80, {0, -50}},
           {90, {70, -35}},
           {100, {100, 0}}},
          true
      }
  };
  paths.back().fade_out_begin_ut = 85;
  view::CameraState camera{std::string{"Root"}};
  camera.position_meters = {100, 0};
  camera.lens_span_meters = 720;

  const auto map =
      view::build_map_view({world, flop::world::CraftId::invalid, camera, {100, 120}, paths});
  REQUIRE(map.draw.sweep.active);
  REQUIRE(map.draw.trajectory_strips.size() == 2);
  const auto &loop = map.draw.trajectory_strips.back();
  REQUIRE(loop.sweep.size() == loop.vertices.size());
  REQUIRE(loop.vertex_opacity.size() == loop.vertices.size());
  bool found_seam = false;
  for (std::size_t i = 2; i < loop.vertices.size(); ++i) {
    const auto a = loop.vertices[i - 2];
    const auto b = loop.vertices[i - 1];
    const auto c = loop.vertices[i];
    if ((b - a).cross(c - a) == 0) {
      if (loop.sweep[i] < loop.sweep[i - 1]) {
        found_seam = true;
        CHECK(loop.vertex_opacity[i - 1] == 0);
        CHECK(loop.vertex_opacity[i] == 1);
      }
      continue;
    }
    CHECK(loop.sweep[i - 2] <= loop.sweep[i - 1]);
    CHECK(loop.sweep[i - 1] <= loop.sweep[i]);
  }
  CHECK(found_seam);

  const auto wide = view::build_map_view(
      {world, flop::world::CraftId::invalid, camera, {500, 120}, std::span{paths}.last(1)}
  );
  REQUIRE(wide.draw.trajectory_strips.size() == 1);
  const auto &whole = wide.draw.trajectory_strips.front();
  REQUIRE(whole.sweep.size() == whole.vertices.size());
  REQUIRE(whole.sweep.size() >= 4);
  CHECK(whole.vertices.front() == whole.vertices[whole.vertices.size() - 2]);
  CHECK(whole.sweep.back() - whole.sweep.front() == Catch::Approx(1));
  CHECK(std::ranges::is_sorted(whole.sweep));
}

TEST_CASE("Flight picking follows pan, zoom, resize, and pixel scaling") {
  using namespace flop;
  view::CameraState camera;
  const auto check_pick = [&](platform::CameraInput input,
                              view::Viewport logical,
                              view::Viewport drawable,
                              Vec2d pixels) {
    camera.update(input, logical.width, logical.height, drawable.width, drawable.height);
    const auto picked = camera.pick(pixels, logical, drawable);
    REQUIRE(picked);
    CHECK(picked->approx({1, 2}));
  };
  check_pick({25, -10, 0}, {800, 600}, {800, 600}, {475, 190});
  check_pick({0, 0, std::log(2.0) / 0.15}, {800, 600}, {800, 600}, {550, 80});
  check_pick({}, {901, 701}, {901, 701}, {600.5, 130.5});
  check_pick({}, {901, 701}, {1802, 2103}, {525.5, 831.5 / 3});
  camera.orientation_rad = std::numbers::pi / 2;
  check_pick({20, -10, 0}, {800, 600}, {800, 600}, {640, 440});
}

TEST_CASE("Map viewport maps a cropped display rectangle in both directions") {
  using namespace flop;
  const view::MapViewport layout{
      {2000, 1200}, {1000, 600}, {200, 120, 1600, 960}, {100, 60, 800, 480}
  };
  const view::Viewport logical{1000, 400};
  const auto pixel = layout.to_target({250, 100}, logical);
  REQUIRE(pixel);
  CHECK(pixel->approx({250, 150}));
  const auto drawable = layout.to_drawable(*pixel);
  REQUIRE(drawable);
  CHECK(drawable->approx({500, 300}));
  CHECK_FALSE(layout.to_target({99, 100}, logical));
  CHECK_FALSE(layout.to_target({900, 100}, logical));
  CHECK_FALSE(layout.to_target({250, 360}, logical));
  CHECK_FALSE(layout.to_drawable({900, 150}));
}

TEST_CASE("Map picking uses the presented camera across pan zoom resize and pixel scaling") {
  using namespace flop;
  const view::Viewport logical{401, 301};
  const view::Viewport drawable{802, 903};
  const view::Viewport target{799, 601};
  const auto layout = view::MapViewport::full(drawable, target);
  view::CameraState camera;
  camera.update({20, -10, 2}, logical.width, logical.height, drawable.width, drawable.height);
  camera.orientation_rad = 0.25;
  const view::PresentedMap shown{
      layout, logical, camera.projection(target), camera.position_meters
  };
  const Vec2d position{2, -1};
  const auto pixels = shown.projection.project(position - shown.camera_position_meters);
  const auto display = layout.to_drawable(pixels);
  REQUIRE(display);
  const Vec2d pointer{display->x / 2, display->y / 3};
  REQUIRE(shown.pick(pointer));
  CHECK(shown.pick(pointer)->approx(position));
  camera.update({19, 5, -1}, 951, 581, 951, 581);
  CHECK(shown.pick(pointer)->approx(position));
  const view::PresentedMap empty{
      view::MapViewport::full({}, target), logical, shown.projection, shown.camera_position_meters
  };
  CHECK_FALSE(empty.pick(pointer));
  CHECK(shown.pick(pointer)->approx(position));
}

TEST_CASE("Flight projection and picking stay aligned when the anchor frame changes") {
  using namespace flop;
  const std::vector<world::BodyConfig> bodies{
      {"Root", 3e6, 9.8, 86400, {}},
      {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}
  };
  world::Universe before({.bodies = bodies}), after({.bodies = bodies});
  const auto offset = before.orbital_origins().offset(
      before.origin_id("Child"), before.origin_id("Root"), before.ut_sec()
  );
  craft::CraftConfig config{
      "Test",
      craft::CraftOrbitState{
          "Root", {offset.position + Vec2d{4, 2}, offset.velocity + Vec2d{0, 1}}, 0
      },
      {},
      {{"Pod", "a", "A", {}, 0, {}, {}}},
      true
  };
  const std::vector<craft::PartTypeConfig> parts{{"Pod", "Pod", 1, true, {}}};
  const auto id = before.add_craft(config, parts);
  config.orbit = craft::CraftOrbitState{"Child", {{4, 2}, {0, 1}}, 0};
  REQUIRE(after.add_craft(config, parts) == id);
  REQUIRE(before.craft(id).origin_id() != after.craft(id).origin_id());
  constexpr double local_offset_meters = 1e-6;
  config.orbit = craft::CraftOrbitState{"Child", {{local_offset_meters, 5}, {0, 1}}, 0};
  craft::plugin::SpriteConfig sprite;
  sprite.size_meters = {1, 1};
  config.parts.front().plugins.push_back({"Sprite", true, sprite});
  before.add_craft(config, parts);
  after.add_craft(config, parts);
  view::CameraState camera{id};
  camera.position_meters = {1, -1};
  const std::vector<config::BodyVisualConfig> visuals{
      {"Root", "white", {}, {}, {}}, {"Child", "white", {}, {}, {}}
  };
  for (const auto *world : {&before, &after}) {
    const auto frame =
        flop::view::build_flight(camera, {*world, flop::world::CraftId::invalid, visuals});
    const auto pixels = frame.planets.back().center_pixels;
    CHECK(pixels.x == 390);
    CHECK(pixels.y == 410);
    const auto picked = camera.pick({pixels.x, pixels.y}, frame.viewport, frame.viewport);
    REQUIRE(picked);
    CHECK(picked->approx({-4, -2}));
    REQUIRE(frame.sprites.size() == 1);
    CHECK(frame.sprites.front().camera_relative_meters.approx({-5 + local_offset_meters, 4}));
  }
}

TEST_CASE("Parent body shadow yields sun disk visibility") {
  using flop::view::sun_visibility;
  CHECK(sun_visibility({1000, 0}, {10, 0}, 10, 2) == 1.0f);
  CHECK(sun_visibility({1000, 0}, {-10, 0}, 10, 2) == 0.0f);
  CHECK(sun_visibility({1000, 0}, {-10, 2}, 10, 2) == Catch::Approx(0.5));
  CHECK(sun_visibility({1000, 0}, {-10, 2.05}, 10, 2) > 0.5f);
  CHECK(sun_visibility({1000, 0}, {-10, 1.95}, 10, 2) < 0.5f);
  CHECK(sun_visibility({}, {-10, 0}, 10, 2) == 1.0f);
}

TEST_CASE("World sunlight is shared across sprite rotations") {
  const auto sun = flop::view::compute_sunlight({9.2e10, 0});
  const auto local = flop::view::to_sprite_local(sun, 1.5707963267948966);
  CHECK(sun.direction[0] == Catch::Approx(1));
  CHECK(sun.color[0] == Catch::Approx(8.5e21 / (9.2e10 * 9.2e10)).epsilon(1e-5));
  CHECK(local.direction[0] == Catch::Approx(0).margin(1e-6));
  CHECK(local.direction[1] == Catch::Approx(-1));
  CHECK(local.color == sun.color);
  const auto absent = flop::view::compute_sunlight({});
  CHECK(absent.color[0] == 0);
  CHECK(flop::view::to_sprite_local(absent, 1).direction[2] == 1);
}

TEST_CASE("Solar exposure compensates partially and adapts only with committed time") {
  using namespace flop;
  const Vec2d reference{9.219544e10f, 0};
  view::SolarExposure flight, map;
  CHECK(flight.update(reference, 20) == Catch::Approx(0));
  CHECK(map.update(reference * 4, 20) == Catch::Approx(2.8));
  CHECK(flight.update(reference * 4, 20) == Catch::Approx(0));
  CHECK(flight.update(reference * 4, 22) == Catch::Approx(2.8 * -std::expm1(-1.0)));
  CHECK(map.update(reference * 4, 22) == Catch::Approx(2.8));
  CHECK(flight.update(reference * 4, 220) == Catch::Approx(2.8));
  CHECK(flight.update(reference / 2, 0) == Catch::Approx(-1.4));
  CHECK(map.update(reference * 8, 220) == Catch::Approx(3));
  CHECK(map.update(reference / 128, 0) == Catch::Approx(-8));
}

TEST_CASE("Map discs carry the inverse square sunlight intensity of their bodies") {
  using namespace flop;
  world::Universe universe(
      {.bodies = {
           {"Sun", 1e8, 100, 86400, {}},
           {"Near", 1e6, 9.8, 86400, world::BodyOrbitConfig{"Sun", 9.2e10, 0, 0, 0, 0}},
           {"Far", 1e6, 9.8, 86400, world::BodyOrbitConfig{"Sun", 18.4e10, 0, 0, 0, 0}}
       }}
  );
  const view::CameraState camera{std::string{"Near"}};
  const auto frame =
      view::build_map_view({universe, flop::world::CraftId::invalid, camera, {1280, 720}});
  const auto near = std::ranges::find(frame.draw.bodies, "Near", &view::MapDiscDraw::name);
  const auto far = std::ranges::find(frame.draw.bodies, "Far", &view::MapDiscDraw::name);
  REQUIRE(near != frame.draw.bodies.end());
  REQUIRE(far != frame.draw.bodies.end());
  const auto sunlight = view::compute_sunlight(camera.offset_to_sun(universe));
  CHECK(near->sun_intensity == Catch::Approx(sunlight.color[0]));
  CHECK(far->sun_intensity == Catch::Approx(near->sun_intensity / 4.0));
}

TEST_CASE("Planet shine follows illuminated body geometry") {
  using flop::view::compute_planet_shine;
  const auto day = compute_planet_shine({9.2e10f, 0}, {4e6f, 0}, 3e6f, 1.0f);
  const auto night = compute_planet_shine({9.2e10f, 0}, {-4e6f, 0}, 3e6f, 1.0f);
  const auto far = compute_planet_shine({9.2e10f, 0}, {12e6f, 0}, 3e6f, 1.0f);
  CHECK(day.intensity > 0);
  CHECK(day.direction[0] == Catch::Approx(-1));
  CHECK(day.direction[1] == Catch::Approx(0).margin(1e-6));
  CHECK(day.spread > 0);
  CHECK(night.intensity == 0);
  CHECK(far.intensity < day.intensity);

  // Equal apparent radius, phase, and reflectance give equal relative fill.
  const auto giant = compute_planet_shine({9.2e10f, 0}, {8e7f, 0}, 6e7f, 1.0f);
  CHECK(giant.intensity == Catch::Approx(day.intensity));
  const auto dim = compute_planet_shine({18.4e10f, 0}, {8e7f, 0}, 6e7f, 0.2f);
  CHECK(dim.intensity == Catch::Approx(day.intensity * 0.25f * 0.2f));
  CHECK(compute_planet_shine({0, 0}, {4e6f, 0}, 3e6f, 1).intensity == 0);
  CHECK(compute_planet_shine({9.2e10f, 0}, {0, 0}, 3e6f, 1).intensity == 0);
  CHECK(compute_planet_shine({9.2e10f, 0}, {4e6f, 0}, 3e6f, 0).intensity == 0);
}

TEST_CASE("Flight HUD follows the view subject and omits apoapsis for an open orbit") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const auto add = [&](const char *name, double speed) {
    return world.add_craft(
        {name,
         craft::CraftOrbitState{"Root", {{9000, 0}, {0, speed}}, 0},
         {},
         {{"Pod", "a", "A", {}, 0, {}, {}}},
         true},
        {{"Pod", "Pod", 1, true, {}}}
    );
  };
  const auto bound = add("Orbiter", 105.0);
  const auto escape = add("Escape", 200.0);
  auto crafts = world.crafts();
  (*crafts.begin()).control().set_steering(-0.5);
  // No command pod on these HUD-fixture craft: set throttle directly.
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(bound)->control().set_throttle(0.4);
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  const view::CameraState camera{bound};
  const auto flight = flop::view::build_flight(camera, {world, bound, visuals});
  REQUIRE(flight.hud.text.size() == 7);
  CHECK(flight.hud.text.back().text == "AUTO\nOFF");
  using view::HudAnchor;
  CHECK(flight.hud.text[0].text.starts_with("Ap "));
  CHECK(flight.hud.text[0].anchor == HudAnchor::top_left);
  CHECK(flight.hud.text[1].text.starts_with("Pe "));
  CHECK(flight.hud.text[1].anchor == HudAnchor::top_left);
  CHECK(flight.hud.text[2].text == "STEER:[------+===---]");
  CHECK(flight.hud.text[2].anchor == HudAnchor::bottom_center);
  CHECK(flight.hud.text[3].text == "THROTTLE:[====      ]");
  CHECK(flight.hud.text[3].anchor == HudAnchor::bottom_center);
  CHECK(flight.hud.text[4].text == "ALT 8.00km");
  CHECK(flight.hud.text[4].anchor == HudAnchor::bottom_right);
  CHECK(flight.hud.text[5].text == "ORB 105.0 m/s");
  CHECK(flight.hud.text[5].anchor == HudAnchor::bottom_right);

  const auto open_orbit = flop::view::build_flight(camera, {world, escape, visuals});
  REQUIRE(open_orbit.hud.text.size() == 6);
  CHECK(open_orbit.hud.text.front().text.starts_with("Pe "));
  CHECK(open_orbit.hud.text[4].text == "ORB 200.0 m/s");
  CHECK(std::ranges::none_of(open_orbit.hud.text, [](const auto &draw) {
    return draw.text.starts_with("Ap ");
  }));
}

TEST_CASE("Frame extraction tracks camera and enabled visual plugins without advancing the world") {
  auto scene = flop::app::load_game_scene(
      flop::config::AssetResolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT))
  );
  auto &world = *scene.universe;
  flop::view::CameraState camera{scene.craft.front()};
  const auto first =
      flop::view::build_flight(camera, {world, flop::world::CraftId::invalid, scene.body_visuals});
  REQUIRE(first.sprites.size() == 3);
  for (const auto &sprite : first.sprites) {
    CHECK(std::isfinite(sprite.planet_shine.color[0]));
    CHECK(sprite.planet_shine.color[0] >= 0);
    CHECK(sprite.planet_shine.direction_and_spread[3] >= 0);
  }
  CHECK(first.sprites[0].visual->size_meters.y == 2.0);
  CHECK(first.sprites[1].visual->size_meters.y == 2.0);
  CHECK(first.sprites[2].visual->size_meters.y == 1.5);
  CHECK(first.sprites[2].visual->pivot.x == 0.5);
  const auto &craft = world.craft(scene.craft.front());
  const auto &part = craft.parts().front();
  const auto expected = (part.position_meters - craft.mass_properties().center_of_mass_meters)
                            .rotate(craft.newtonian().angle_rad());
  CHECK(first.sprites.front().camera_relative_meters.approx(expected));
  camera.update({10, 0, 0}, 1280, 720, 2560, 1440);
  const auto panned = flop::view::build_flight(
      camera, {world, flop::world::CraftId::invalid, scene.body_visuals, nullptr, {2560, 1440}}
  );
  CHECK(
      panned.sprites.front().center_pixels.x ==
      Catch::Approx(first.sprites.front().center_pixels.x + 640 + 20)
  );
  CHECK(world.ut_sec() == first.ut_sec);
  const auto &sprite = first.sprites.front();
  static_cast<flop::world::CraftAccess &>(world)
      .mutable_craft(sprite.craft)
      ->find_part(sprite.part)
      ->find_plugin(sprite.plugin)
      ->set_enabled(false);
  (void)world.controls().apply_commands();
  CHECK(
      flop::view::build_flight(camera, {world, flop::world::CraftId::invalid, scene.body_visuals})
          .sprites.size() == 2
  );
}

TEST_CASE("Flight resource table matches the Unity heading, resource order, and live amounts") {
  using namespace flop;
  auto scene =
      app::load_game_scene(config::AssetResolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT)));
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const view::CameraState camera{id};

  const auto first = flop::view::build_flight(camera, {world, id, scene.body_visuals});
  REQUIRE(first.resource_table);
  CHECK(first.resource_table->heading == "===RESOURCES===");
  const auto &rows = first.resource_table->rows;
  REQUIRE(rows.size() == 2);
  CHECK(rows[0].name == "N2O4");
  CHECK(rows[0].amount == "1800/3600");
  CHECK(rows[1].name == "Hydrazine");
  CHECK(rows[1].amount == "1200/2400");

  auto &craft = *world.crafts().begin();
  REQUIRE(craft.resources().drain(craft, 1, "NTO", 10.5) == 10.5);
  const auto next = flop::view::build_flight(camera, {world, id, scene.body_visuals});
  REQUIRE(next.resource_table);
  REQUIRE(next.resource_table->rows.size() == 2);
  CHECK(next.resource_table->rows[0].amount == "1790/3600");

  const craft::plugin::PartPluginConfig tank{
      "ResourceContainerPlugin",
      false,
      craft::plugin::ResourceConfig{{{"NTO", 0.375}}, {{"NTO", 0.0625}}, {}}
  };
  const auto small_tanks = world.add_craft(
      {"Small tanks",
       craft::CraftOrbitState{"Hamswell", {{900000, 0}, {0, 1000}}, 0},
       {},
       {{"Tank", "a", "A", {}, 0, {}, {tank}}, {"Tank", "b", "B", {}, 0, {}, {tank}}},
       true},
      {{"Tank", "Tank", 1, true, {}}}
  );
  const auto small = flop::view::build_flight(camera, {world, small_tanks, scene.body_visuals});
  REQUIRE(small.resource_table);
  REQUIRE(small.resource_table->rows.size() == 1);
  CHECK(small.resource_table->rows.front().amount == "0.125/0.750");
}

TEST_CASE("Focus relative projection preserves metre offsets at 1e11 metres") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  craft::plugin::SpriteConfig sprite;
  sprite.size_meters = {2, 4};
  sprite.pivot = {0, 0};
  craft::plugin::LightConfig light{{1, 0}, {1, 1, 1}, 1, 1, 2, 1};
  craft::CraftConfig config{
      "Test",
      craft::CraftOrbitState{"Root", {{1e11, 0}, {0, 1}}, 0},
      {0, 0},
      {{"Pod", "a", "A", {0, 0}, 0, {}, {{"Sprite", true, sprite}, {"Light", true, light}}},
       {"Pod", "b", "B", {2, 0}, 1.5707963267948966, {}, {{"Sprite", true, sprite}}}},
      true
  };
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::CameraState camera{id};
  const auto frame = flop::view::build_flight(
      camera, {world, flop::world::CraftId::invalid, {{"Root", "white", {}, {}, {}}}}
  );
  REQUIRE(frame.sprites.size() == 2);
  REQUIRE(frame.lights.size() == 1);
  CHECK(frame.sprites[0].sun.color[0] == 0.0f); // no body named Sun
  CHECK(frame.sprites[0].sun.direction[2] == 1.0f);
  CHECK(frame.sprites[0].planet_shine.color[0] == 0.0f);
  CHECK(frame.sprites[1].center_pixels.x - frame.sprites[0].center_pixels.x == Catch::Approx(100));
  const auto &corners = frame.sprites[0].corners_pixels;
  CHECK(corners[0].x == Catch::Approx(frame.sprites[0].center_pixels.x));
  CHECK(corners[0].y == Catch::Approx(frame.sprites[0].center_pixels.y));
  CHECK(corners[1].x - corners[0].x == Catch::Approx(100));
  CHECK(corners[3].y - corners[0].y == Catch::Approx(-200));
  const auto &rotated = frame.sprites[1].corners_pixels;
  CHECK(rotated[1].x - rotated[0].x == Catch::Approx(0).margin(0.001));
  CHECK(rotated[1].y - rotated[0].y == Catch::Approx(-100));
  CHECK(frame.lights[0].camera_relative_meters.x == Catch::Approx(0));

  camera.orientation_rad = std::numbers::pi / 2;
  const auto turned = flop::view::build_flight(
      camera, {world, flop::world::CraftId::invalid, {{"Root", "white", {}, {}, {}}}}
  );
  REQUIRE(turned.sprites.size() == 2);
  const auto &turned_sprite = turned.sprites.front();
  CHECK(turned_sprite.angle_rad == Catch::Approx(-std::numbers::pi / 2));
  CHECK(turned_sprite.corners_pixels[1].x == Catch::Approx(turned_sprite.corners_pixels[0].x));
  CHECK(
      turned_sprite.corners_pixels[1].y - turned_sprite.corners_pixels[0].y == Catch::Approx(100)
  );
}

TEST_CASE("Point lights use part and craft transforms and resolve linear color") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  craft::plugin::LightConfig light{{2, 0}, {0.5f, 1.0f, 0.0f}, 2, 0.5, 2, 0.75, 0.5};
  light.z_offset_meters = 1.5;
  craft::CraftConfig config{
      "Test",
      craft::CraftOrbitState{"Root", {{1e11, 0}, {0, 1}}, 0},
      {std::numbers::pi / 2, 0},
      {{"Pod", "a", "A", {0, 0}, std::numbers::pi / 2, {}, {{"Light", true, light}}}},
      true
  };
  auto zero = light;
  zero.inner_radius_meters = 0;
  zero.outer_radius_meters = 0;
  config.parts[0].plugins.push_back({"ZeroLight", true, zero});
  craft::plugin::SpriteConfig sprite;
  sprite.size_meters = {2, 2};
  sprite.pivot = {0.5, 0.5};
  config.parts[0].plugins.push_back({"Sprite", true, sprite});
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::CameraState camera{id};
  camera.lens_span_meters = 72;
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  view::FlightBuildInputs context{
      world, flop::world::CraftId::invalid, visuals, nullptr, {100, 80}
  };
  const auto frame = flop::view::build_flight(camera, context);
  REQUIRE(frame.lights.size() == 1);
  const auto &draw = frame.lights[0];
  CHECK(draw.camera_relative_meters.x == Catch::Approx(-2));
  CHECK(draw.camera_relative_meters.y == Catch::Approx(0).margin(1e-9));
  CHECK(draw.center_pixels.x == Catch::Approx(30));
  CHECK(draw.center_pixels.y == Catch::Approx(40));
  CHECK(draw.inner_radius_pixels == Catch::Approx(5));
  CHECK(draw.outer_radius_pixels == Catch::Approx(20));
  CHECK(draw.z_offset_pixels == Catch::Approx(15));
  CHECK(draw.falloff == Catch::Approx(0.75));
  CHECK(draw.color[0] == Catch::Approx(0.214041).margin(1e-5));
  CHECK(draw.color[1] == Catch::Approx(1));
  CHECK(draw.color[2] == 0);

  camera.orientation_rad = std::numbers::pi / 2;
  const auto turned = flop::view::build_flight(camera, context);
  REQUIRE(turned.lights.size() == 1);
  CHECK(turned.lights[0].center_pixels.x == Catch::Approx(50));
  CHECK(turned.lights[0].center_pixels.y == Catch::Approx(20));
  camera.orientation_rad = 0;

  camera.lens_span_meters = 36;
  const auto zoomed = flop::view::build_flight(camera, context);
  REQUIRE(zoomed.lights.size() == 1);
  CHECK(zoomed.lights[0].outer_radius_pixels == Catch::Approx(40));
  CHECK(zoomed.lights[0].z_offset_pixels == Catch::Approx(30));
  CHECK(zoomed.lights[0].color == draw.color);
  camera.lens_span_meters = 72;

  // The part center is outside the right edge. First the sprite overlaps, then only its light.
  camera.position_meters.x = -5.5;
  CHECK(view::build_flight(camera, context).sprites.size() == 1);
  camera.position_meters.x = -6.5;
  const auto edge = view::build_flight(camera, context);
  CHECK(edge.sprites.empty());
  CHECK(edge.lights.size() == 1);

  camera.position_meters.x = -9;
  CHECK(flop::view::build_flight(camera, context).lights.size() == 1); // tangent to right edge
  camera.position_meters.x = -9.01;
  CHECK(flop::view::build_flight(camera, context).lights.empty());
  camera.position_meters = {5.01, 0};
  CHECK(flop::view::build_flight(camera, context).lights.empty()); // left
  camera.position_meters = {0, 6.01};
  CHECK(flop::view::build_flight(camera, context).lights.empty()); // bottom
  camera.position_meters = {0, -6.01};
  CHECK(flop::view::build_flight(camera, context).lights.empty()); // top
  camera.position_meters = {-8.5, 5.5}; // center is 15 pixels beyond each edge
  CHECK(flop::view::build_flight(camera, context).lights.empty());
  camera.position_meters = {};
  context.viewport.width = 0;
  CHECK(flop::view::build_flight(camera, context).lights.empty());
  context.viewport.width = 100;
  static_cast<flop::world::CraftAccess &>(world)
      .mutable_craft(id)
      ->find_part(draw.part)
      ->find_plugin(draw.plugin)
      ->set_enabled(false);
  (void)world.controls().apply_commands();
  CHECK(flop::view::build_flight(camera, context).lights.empty());
}

TEST_CASE("Point light falloff respects its authored boundaries") {
  using flop::view::point_light_falloff;
  CHECK(point_light_falloff(0, 1, 3, 0.5) == 1);
  CHECK(point_light_falloff(1, 1, 3, 0.5) == 1);
  CHECK(point_light_falloff(2, 1, 3, 0.5) == Catch::Approx(0.31640625));
  CHECK(point_light_falloff(3, 1, 3, 0.5) == 0);
  CHECK(point_light_falloff(4, 1, 3, 0.5) == 0);
  CHECK(point_light_falloff(0, 0, 0, 0.5) == 0);
  CHECK(point_light_falloff(0.99, 1, 1, 0.5) == 1);
  CHECK(point_light_falloff(1, 1, 1, 0.5) == 0);
  const double epsilon = 1e-5;
  CHECK((1 - point_light_falloff(1 + epsilon, 1, 3, 0.5)) / epsilon < 1e-4);
  CHECK(point_light_falloff(3 - epsilon, 1, 3, 0.5) / epsilon < 1e-4);
}

TEST_CASE("Sprite sunlight is local to each part and independent of the camera") {
  using namespace flop;
  world::Universe world({.bodies = {{"Sun", 3e6, 9.8, 86400, {}}}});
  craft::plugin::SpriteConfig sprite;
  sprite.size_meters = {2, 2};
  sprite.pivot = {0.5, 0.5};
  craft::CraftConfig config{
      "Test",
      craft::CraftOrbitState{"Sun", {{9.2e10, 0}, {0, 1}}, 0},
      {0, 0},
      {{"Pod", "a", "A", {0, 0}, 0, {}, {{"Sprite", true, sprite}}},
       {"Pod", "b", "B", {2, 0}, 1.5707963267948966, {}, {{"Sprite", true, sprite}}}},
      true
  };
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::CameraState camera{id};
  const auto frame = flop::view::build_flight(
      camera, {world, flop::world::CraftId::invalid, {{"Sun", "white", {}, {}, {}}}}
  );
  REQUIRE(frame.sprites.size() == 2);
  const auto &a = frame.sprites[0].sun;
  const auto &b = frame.sprites[1].sun;
  CHECK(a.color[0] == Catch::Approx(8.5e21 / (9.2e10 * 9.2e10)).epsilon(1e-5));
  CHECK(a.color[1] == a.color[0]);
  CHECK(a.color[2] == a.color[0]);
  CHECK(a.color[3] == 0.0f);
  CHECK(a.direction[0] == Catch::Approx(-1.0).epsilon(1e-5));
  CHECK(a.direction[1] == Catch::Approx(0).margin(1e-6));
  CHECK(b.direction[0] == Catch::Approx(0).margin(1e-6));
  CHECK(b.direction[1] == Catch::Approx(-a.direction[0]).epsilon(1e-5));
  CHECK(b.direction[2] == Catch::Approx(a.direction[2]));
  camera.position_meters = {123, -67};
  camera.lens_span_meters = 360;
  camera.orientation_rad = 0.75;
  const auto moved = flop::view::build_flight(
      camera, {world, flop::world::CraftId::invalid, {{"Sun", "white", {}, {}, {}}}}
  );
  REQUIRE(moved.sprites.size() == 2);
  CHECK(moved.sprites[0].sun.direction == a.direction);
  CHECK(moved.sprites[0].sun.color == a.color);
  CHECK(moved.sprites[0].planet_shine.color == frame.sprites[0].planet_shine.color);
}

TEST_CASE("Map closest approaches project a verified minimum for the selected moon") {
  using namespace flop;
  world::Universe world(
      {.bodies =
           {{"Root", 1000, 100, 86400, {}},
            {"Moon", 50, 1, 86400, world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}},
       .resources = {{"NTO", "N2O4", 1.0, craft::ResourceFlow::stage}}}
  );
  constexpr double radius = 9000;
  constexpr double phase = -0.2;
  const double speed = std::sqrt(world.body("Root").gravitational_parameter() / radius);
  using craft::plugin::EngineConfig;
  using craft::plugin::ResourceConfig;
  const auto craft = world.add_craft(
      {"Probe",
       craft::CraftOrbitState{
           "Root", {Vec2d{radius, 0}.rotate(phase), Vec2d{0, speed}.rotate(phase)}, 0
       },
       {},
       {{"Pod",
         "a",
         "A",
         {},
         0,
         {},
         {{"EnginePlugin", true, EngineConfig{100.0, 30.0, {0, 1}, {{"NTO", 1.0}}}},
          {"ResourceContainerPlugin", true, ResourceConfig{{{"NTO", 1.0}}, {{"NTO", 1.0}}, {}}}}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const view::Viewport viewport{800, 600};
  const auto camera = view::make_map_camera(world, craft, viewport);
  view::MapTrajectory prediction;
  const auto paths = prediction.update(world, craft);
  REQUIRE_FALSE(paths.empty());
  const auto events = prediction.encounters(world, view::Focus{std::string("Moon")});
  REQUIRE(events.size() == 1);
  CHECK(events.front().separation_meters == Catch::Approx(1000));
  CHECK(events.front().ut_sec > world.ut_sec());
  CHECK(events.front().ut_sec < paths.front().samples.back().ut_sec);
  auto frame = view::build_map_view({world, craft, camera, viewport, paths, {}, {}, events});
  view::MapMarkerTracker tracker;
  const view::Focus target{std::string("Moon")};
  CHECK(tracker
            .update(frame.draw.orbit_markers, world.ut_sec(), craft, target, prediction.coverage())
            .empty());
  const auto marker = std::ranges::find(
      frame.draw.orbit_markers, view::OrbitMarkerKind::encounter, &view::MapOrbitMarkerDraw::kind
  );
  REQUIRE(marker != frame.draw.orbit_markers.end());
  CHECK(marker->encounter_number == 1);
  CHECK(marker->distance_meters == Catch::Approx(1000));
  const auto endpoint = marker + 1;
  REQUIRE(endpoint != frame.draw.orbit_markers.end());
  CHECK(endpoint->id.target_endpoint);
  CHECK(endpoint->encounter_number == marker->encounter_number);
  CHECK(endpoint->ut_sec == marker->ut_sec);
  CHECK(endpoint->anchor_pixels != marker->anchor_pixels);
  CHECK(view::pin_id(endpoint->id) == view::pin_id(marker->id));

  const auto previous = events.front();
  const auto previous_pin = view::pin_id(marker->id);
  const auto seed_revision = world.craft(craft).seed_revision();
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(craft)->control().set_throttle(1);
  REQUIRE_FALSE(world.tick(0.1).blocked);
  REQUIRE(world.craft(craft).seed_revision() != seed_revision);
  const auto updated_paths = prediction.update(world, craft, 4096);
  const auto after_burn = prediction.encounters(world, view::Focus{std::string("Moon")});
  REQUIRE_FALSE(after_burn.empty());
  auto updated =
      view::build_map_view({world, craft, camera, viewport, updated_paths, {}, {}, after_burn});
  (void)tracker.update(
      updated.draw.orbit_markers, world.ut_sec(), craft, target, prediction.coverage()
  );
  const auto updated_marker = std::ranges::find(
      updated.draw.orbit_markers, view::OrbitMarkerKind::encounter, &view::MapOrbitMarkerDraw::kind
  );
  REQUIRE(updated_marker != updated.draw.orbit_markers.end());
  CHECK(view::pin_id(updated_marker->id) == previous_pin);
  CHECK(after_burn.front().ut_sec != previous.ut_sec);
  CHECK(prediction.encounters(world, view::Focus{craft}).empty());
}

TEST_CASE("The map shows only the next two approaches across live and planned paths") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const auto root = world.origin_id("Root");
  const view::CameraState camera{std::string{"Root"}};
  const view::Viewport viewport{800, 600};
  const auto approach = [&](double ut) {
    return view::MapEncounter{
        {{}, root, view::OrbitMarkerKind::encounter, ut},
        {9000, 0},
        {9000, 10000 / (1 + ut)},
        10000 / (1 + ut),
        ut,
        {0, ut + 60}
    };
  };
  const std::array live{approach(5), approach(20), approach(40), approach(60)};
  const std::array planned{approach(15), approach(30)};
  const auto check = [&](const view::MapViewSnapshot &frame,
                         std::array<double, 2> times,
                         std::array<bool, 2> preview) {
    REQUIRE(frame.draw.approach_connectors.size() == 2);
    REQUIRE(frame.draw.orbit_markers.size() == 4);
    for (std::size_t i = 0; i < times.size(); ++i) {
      const auto &craft = frame.draw.orbit_markers[2 * i];
      const auto &target = frame.draw.orbit_markers[2 * i + 1];
      CHECK(craft.ut_sec == times[i]);
      CHECK(target.ut_sec == times[i]);
      CHECK(craft.approach_eta == "in " + std::to_string(int(times[i] - frame.ut_sec)) + "s");
      CHECK(target.approach_eta == craft.approach_eta);
      CHECK(craft.encounter_number == i + 1);
      CHECK(target.encounter_number == i + 1);
      CHECK(craft.id.preview == preview[i]);
      CHECK(target.id.preview == preview[i]);
      CHECK_FALSE(craft.id.target_endpoint);
      CHECK(target.id.target_endpoint);
    }
  };
  check(
      view::build_map_view(
          {world, flop::world::CraftId::invalid, camera, viewport, {}, {}, {}, live}
      ),
      {5, 20},
      {false, false}
  );
  check(
      view::build_map_view(
          {world,
           flop::world::CraftId::invalid,
           camera,
           viewport,
           {},
           {},
           {},
           live,
           nullptr,
           {},
           planned}
      ),
      {5, 15},
      {false, true}
  );
  REQUIRE_FALSE(world.tick(6).blocked);
  check(
      view::build_map_view(
          {world,
           flop::world::CraftId::invalid,
           camera,
           viewport,
           {},
           {},
           {},
           live,
           nullptr,
           {},
           planned}
      ),
      {15, 20},
      {true, false}
  );

  const std::array distant{approach(3726), approach(183606)};
  const auto distant_frame = view::build_map_view(
      {world, flop::world::CraftId::invalid, camera, viewport, {}, {}, {}, distant}
  );
  REQUIRE(distant_frame.draw.orbit_markers.size() == 4);
  CHECK(distant_frame.draw.orbit_markers[0].approach_eta == "in 1h 2m");
  CHECK(distant_frame.draw.orbit_markers[2].approach_eta == "in 2d 3h");
}

TEST_CASE("Approach grouping checks each native orbit and the miss distance") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const auto root = world.origin_id("Root");
  const view::CameraState camera{std::string{"Root"}};
  constexpr view::Viewport size{800, 600};
  const view::MapEncounter first{
      {{}, root, view::OrbitMarkerKind::encounter, 0},
      {1000, 0},
      {1400, 0},
      400,
      10,
      {0, 500},
      view::MapEncounter::TargetOrbitPoint{root, 0, {1400, 0}},
      200
  };
  auto second = first;
  second.ut_sec = 90;
  second.position_meters.y = 10;
  second.target_position_meters.y = 12;
  second.target_orbit_point->position_meters = second.target_position_meters;
  second.separation_meters = (second.target_position_meters - second.position_meters).length();
  const auto frame_with = [&](const view::MapEncounter &later) {
    const std::array events{first, later};
    return view::build_map_view(
        {world, flop::world::CraftId::invalid, camera, size, {}, {}, {}, events}
    );
  };

  const auto group = frame_with(second);
  REQUIRE(group.draw.approach_connectors.size() == 1);
  REQUIRE(group.draw.orbit_markers.size() == 2);
  for (const auto &marker : group.draw.orbit_markers) {
    CHECK(marker.ut_sec == 10);
    CHECK(marker.approach_eta == "in 10s");
    CHECK(marker.repeated_approach_eta == "in 1m 30s");
  }

  auto distinct = second;
  distinct.position_meters.y = 30;
  CHECK(frame_with(distinct).draw.approach_connectors.size() == 2);

  distinct = second;
  distinct.target_orbit_point->position_meters.y = 40;
  CHECK(frame_with(distinct).draw.approach_connectors.size() == 2);

  distinct = second;
  distinct.position_meters = {1015, 0};
  distinct.target_position_meters = {1385, 0};
  distinct.target_orbit_point->position_meters = distinct.target_position_meters;
  distinct.separation_meters = 370;
  CHECK(frame_with(distinct).draw.approach_connectors.size() == 2);

  distinct = second;
  distinct.target_orbit_point->epoch = 1;
  CHECK(frame_with(distinct).draw.approach_connectors.size() == 2);

  auto next_lap = second;
  next_lap.ut_sec = first.ut_sec + *first.craft_period;
  next_lap.position_meters.y = 30;
  const auto hidden = frame_with(next_lap);
  REQUIRE(hidden.draw.approach_connectors.size() == 1);
  CHECK(hidden.draw.orbit_markers.front().repeated_approach_eta.empty());

  auto farther = second;
  farther.ut_sec = first.ut_sec + 1.6 * *first.craft_period;
  CHECK(frame_with(farther).draw.approach_connectors.size() == 2);

  std::array open{first, second};
  for (auto &event : open)
    event.craft_period.reset();
  CHECK(
      view::build_map_view({world, flop::world::CraftId::invalid, camera, size, {}, {}, {}, open})
          .draw.approach_connectors.size() == 2
  );

  const auto alternatives = view::build_map_view(
      {world,
       flop::world::CraftId::invalid,
       camera,
       size,
       {},
       {},
       {},
       std::span{&first, 1},
       nullptr,
       {},
       std::span{&second, 1}}
  );
  CHECK(alternatives.draw.approach_connectors.size() == 2);
}

TEST_CASE("The starting Mozza view shows only the approach on the current pass") {
  using namespace flop;
  const auto scene = app::load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  REQUIRE_FALSE(world.tick(0).blocked);
  view::MapTrajectory forecast;
  const auto paths = forecast.update(world, scene.craft.front());
  const auto encounters = forecast.encounters(world, view::Focus{std::string{"Mozza"}});
  REQUIRE(encounters.size() == 1);
  REQUIRE_FALSE(paths.empty());
  CHECK(encounters.front().ut_sec < paths.back().verified_end_ut);
}

TEST_CASE("The map finds approaches within the current pass") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1000, 100, 86400, {}},
           {"Moon", 50, 1, 86400, world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}
       }}
  );
  const double mu = world.body("Root").gravitational_parameter();
  constexpr double ship_radius = 9000;
  constexpr double target_radius = 10000;
  const auto mean_motion = [mu](double radius) { return std::sqrt(mu / radius) / radius; };
  const double ship_motion = mean_motion(ship_radius);
  const double period = 2 * std::numbers::pi / ship_motion;
  const double conjunction = 0.65 * period;
  const auto add_probe = [&](double radius, double phase) {
    return world.add_craft(
        {"Probe",
         craft::CraftOrbitState{
             "Root",
             {Vec2d{radius, 0}.rotate(phase), Vec2d{0, mean_motion(radius) * radius}.rotate(phase)},
             0
         },
         {},
         {{"Pod", "a", "A", {}, 0, {}, {}}},
         true},
        {{"Pod", "Pod", 1, true, {}}}
    );
  };

  view::Focus target{std::string{"Moon"}};
  double target_phase = 0;
  SECTION("Celestial target") {}
  SECTION("Inactive craft without precomputed coverage") {
    target_phase = 0.75;
    target = add_probe(target_radius, target_phase);
  }
  const auto ship = add_probe(
      ship_radius, target_phase - conjunction * (ship_motion - mean_motion(target_radius))
  );
  REQUIRE_FALSE(world.tick(0).blocked);
  if (const auto *other = std::get_if<world::CraftId>(&target))
    CHECK_FALSE(world.craft(*other).forecast().source_seed_revision);

  view::MapTrajectory forecast;
  auto paths = forecast.update(world, ship);
  REQUIRE(paths.size() == 1);
  REQUIRE(paths.front().closed);
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(period));
  const auto approaches = forecast.encounters(world, target);
  REQUIRE(approaches.size() == 1);
  CHECK(approaches.front().ut_sec == Catch::Approx(conjunction));

  view::MapEncounterForecast incremental;
  const double end = forecast.coverage().orbit_through;
  CHECK(incremental.update(world, ship, target, paths, end, 16).empty());
  REQUIRE(incremental.searched_through() < end);
  std::span<const view::MapEncounter> resumed;
  for (int frame = 0; frame < 100 && incremental.searched_through() < end; ++frame)
    resumed = incremental.update(world, ship, target, paths, end, 16);
  CHECK(incremental.searched_through() == end);
  REQUIRE(resumed.size() == 1);
  CHECK(resumed.front().ut_sec == Catch::Approx(conjunction));
  CHECK(approaches.front().separation_meters == Catch::Approx(target_radius - ship_radius));
  CHECK(forecast.coverage().encounter_through >= period * (1 - 1e-12));

  const view::Viewport viewport{800, 600};
  const auto camera = view::make_map_camera(world, ship, viewport);
  auto map = view::build_map_view({world, ship, camera, viewport, paths, {}, {}, approaches});
  REQUIRE(map.draw.approach_connectors.size() == 1);
  view::MapMarkerTracker tracker;
  (void)tracker.update(map.draw.orbit_markers, 0, ship, target, forecast.coverage());
  const auto encounter_pin = [](const auto &markers) {
    const auto marker = std::ranges::find(
        markers, view::OrbitMarkerKind::encounter, &view::MapOrbitMarkerDraw::kind
    );
    REQUIRE(marker != markers.end());
    return view::pin_id(marker->id);
  };
  const auto pin = encounter_pin(map.draw.orbit_markers);

  REQUIRE_FALSE(world.tick(0.25 * period).blocked);
  paths = forecast.update(world, ship);
  const auto remaining = forecast.encounters(world, target);
  REQUIRE(remaining.size() == 1);
  CHECK(remaining.front().ut_sec == Catch::Approx(conjunction));
  map = view::build_map_view({world, ship, camera, viewport, paths, {}, {}, remaining});
  (void)tracker.update(map.draw.orbit_markers, world.ut_sec(), ship, target, forecast.coverage());
  CHECK(encounter_pin(map.draw.orbit_markers) == pin);
}

TEST_CASE("A later lunar capture appears when it reaches the current pass") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1000, 100, 86400, {}},
           {"Moon", 50, 1, 86400, world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}
       }}
  );
  constexpr double radius = 9900;
  constexpr double phase = -0.255;
  const double mu = world.body("Root").gravitational_parameter();
  const double speed = std::sqrt(mu / radius);
  const double period = 2 * std::numbers::pi * radius / speed;
  const auto ship = world.add_craft(
      {"Probe",
       craft::CraftOrbitState{
           "Root", {Vec2d{radius, 0}.rotate(phase), Vec2d{0, speed}.rotate(phase)}, 0
       },
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  REQUIRE_FALSE(world.tick(0).blocked);
  const auto moon = world.origin_id("Moon");
  const auto &origins = world.orbital_origins();
  const auto expected =
      orbit::first_soi_entry(origins, world.craft(ship).orbit_state(), moon, 0, 4 * period);
  REQUIRE(expected.crossing_ut);
  REQUIRE(*expected.crossing_ut > 2 * period);

  view::MapTrajectory forecast;
  const auto early = forecast.update(world, ship);
  REQUIRE(early.size() == 1);
  CHECK(early.front().closed);
  REQUIRE_FALSE(world.tick(2 * period).blocked);
  const auto paths = forecast.update(world, ship);
  REQUIRE(paths.size() >= 2);
  REQUIRE(paths[1].origin_id == moon);
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(*expected.crossing_ut));
  CHECK(paths[1].samples.front().ut_sec == paths.front().samples.back().ut_sec);
  CHECK(paths[1].samples.back().ut_sec > paths[1].samples.front().ut_sec);
  const auto marker = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::soi_capture, &view::TrajectoryMarker::kind
  );
  REQUIRE(marker != paths.front().markers.end());
  CHECK(marker->sample.ut_sec == paths[1].samples.front().ut_sec);
  const auto offset = origins.offset(moon, paths.front().origin_id, marker->sample.ut_sec);
  CHECK((paths[1].samples.front().position_meters + offset.position)
            .approx(marker->sample.position_meters));
}

TEST_CASE("Flight autosteer directions use the committed native orbit and camera orientation") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const auto id = world.add_craft(
      {"Orbiter",
       craft::CraftOrbitState{"Root", {{9000, 0}, {0, -105.0}}, 0},
       {},
       {{"Pod",
         "pod",
         "Pod",
         {},
         0,
         {},
         {{"CommandPlugin", true, craft::plugin::CommandConfig{true}}}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  view::CameraState camera{id};
  CHECK_FALSE(
      flop::view::build_flight(camera, {world, flop::world::CraftId::invalid, visuals})
          .hud.auto_steer
  );

  auto crafts = world.crafts();
  auto *command = (*crafts.begin()).part("pod").get_plugin<craft::plugin::CommandPlugin>();
  REQUIRE(command);
  command->set_auto_steer_enabled(true, 0.0);
  command->set_auto_steer_mode(craft::AutoSteerMode::radial_out);
  camera.orientation_rad = std::numbers::pi / 2.0;

  const auto frame = flop::view::build_flight(camera, {world, id, visuals});
  REQUIRE(frame.hud.auto_steer);
  const auto &hud = *frame.hud.auto_steer;
  CHECK(hud.enabled);
  CHECK(frame.hud.text.back().text == "AUTO\nON");
  CHECK(frame.hud.text.back().tint == std::array{0.0f, 1.0f, 0.0f, 1.0f});
  CHECK(hud.mode == craft::AutoSteerMode::radial_out);
  CHECK(hud.center_pixels.x == 640.0f);
  CHECK(hud.center_pixels.y == 360.0f);
  CHECK(hud.target.approx({1, 0}));
  CHECK(hud.prograde.approx({-1, 0}));
  CHECK(hud.radial_out.approx({0, 1}));

  const auto map_hud = view::build_map_hud(world, id, camera.orientation_rad);
  REQUIRE(map_hud.auto_steer);
  REQUIRE(map_hud.text.size() == 1);
  CHECK(map_hud.text.front().anchor == view::HudAnchor::bottom_right);
  CHECK(map_hud.text.front().text == "AUTO\nON");
  CHECK(map_hud.auto_steer->craft == id);
  CHECK(map_hud.auto_steer->target.approx(hud.target));
  CHECK(map_hud.auto_steer->prograde.approx(hud.prograde));
  CHECK(map_hud.auto_steer->radial_out.approx(hud.radial_out));

  const view::Viewport drawable{1280, 720};
  const auto grid = view::UiGrid::make(drawable).value();
  const auto layout = view::layout_auto_steer(*map_hud.auto_steer, {1.0}, drawable, grid);
  REQUIRE(layout);
  CHECK(layout->center == Vec2d{552, 244});
  CHECK(layout->buttons.back().size == 0);
  CHECK_FALSE(hud.maneuver);
  const auto burn_frame =
      flop::view::build_flight(camera, {world, id, visuals, nullptr, drawable, Vec2d{1, 0}});
  REQUIRE(burn_frame.hud.auto_steer);
  REQUIRE(burn_frame.hud.auto_steer->maneuver);
  CHECK(burn_frame.hud.auto_steer->maneuver->approx({0, 1}));

  const view::Viewport larger{1480, 840};
  const auto larger_grid = view::UiGrid::make(larger).value();
  const auto larger_layout =
      view::layout_auto_steer(*map_hud.auto_steer, {1.0}, larger, larger_grid);
  REQUIRE(larger_layout);
  CHECK(larger_layout->center - layout->center == Vec2d{100, 60});
}

TEST_CASE("Autosteer widget scales in and out in real time") {
  using namespace flop;
  view::AutoSteerPresentation presentation;
  CHECK(presentation.advance(false, {}, false, 0.25).scale == 0.0);
  CHECK(presentation.advance(true, {}, false, 0.125).scale > 1.0);
  const auto shown = presentation.advance(true, craft::AutoSteerMode::manual, true, 0.25);
  CHECK(shown.scale == 1.0);
  CHECK(shown.dragging);
  CHECK(shown.hovered == craft::AutoSteerMode::manual);
  CHECK(presentation.advance(false, {}, false, 0.125).scale == Catch::Approx(0.875));
  CHECK(presentation.advance(false, {}, false, 0.125).scale == 0.0);
}

TEST_CASE("Hover marks the button without changing its size or hit bounds") {
  using namespace flop;
  const view::Viewport drawable{1280, 720};
  const auto grid = view::UiGrid::make(drawable).value();
  const view::AutoSteerDraw draw{
      static_cast<world::CraftId>(1),
      {640, 360},
      0.0,
      true,
      craft::AutoSteerMode::manual,
      {1, 0},
      {0, -1},
      {1, 0},
  };
  view::AutoSteerPresentation presentation;
  const auto idle =
      view::layout_auto_steer(draw, presentation.advance(true, {}, false, 0.25), drawable, grid);
  const auto hover = view::layout_auto_steer(
      draw, presentation.advance(true, craft::AutoSteerMode::manual, false, 0.25), drawable, grid
  );
  REQUIRE(idle);
  REQUIRE(hover);
  const auto &button = hover->buttons.front();
  CHECK_FALSE(idle->buttons.front().hovered);
  CHECK(button.hovered);
  CHECK(button.center == idle->buttons.front().center);
  CHECK(button.size == idle->buttons.front().size);
  const auto outside = button.center + Vec2d{button.size / 2.0, 0.0};
  CHECK(hover->button_at(outside) == idle->button_at(outside));
}

TEST_CASE("Map encounter forecasts continue beyond their first bounded search") {
  using namespace flop;
  world::Universe world(
      {.bodies = {
           {"Root", 1, 1, 86400, {}},
           {"Target", 0.01, 0.01, 86400, world::BodyOrbitConfig{"Root", 1, 0, 0, 0, 0}},
       }}
  );
  const auto root = world.origin_id("Root");
  const orbit::OrbitState subject{0, {{100, 0}, {0, 0.1}}, root};
  const view::TrajectoryPath path{root, {{0, {100, 0}}, {200, {100, 0}}}, false, {}, 0, 0, subject};
  const view::Focus target{std::string("Target")};
  view::MapEncounterForecast forecast;

  const auto first = forecast.update(world, flop::world::CraftId::invalid, target, {&path, 1}, 200);
  REQUIRE_FALSE(first.empty());
  const double first_frontier = forecast.searched_through();
  CHECK(first_frontier < 70);
  REQUIRE_FALSE(world.tick(70).blocked);

  const auto continued =
      forecast.update(world, flop::world::CraftId::invalid, target, {&path, 1}, 200);
  REQUIRE_FALSE(continued.empty());
  CHECK(continued.front().ut_sec > world.ut_sec());
  CHECK(forecast.searched_through() > world.ut_sec());
  const auto first_future_ut = continued.front().ut_sec;

  const auto extended =
      forecast.update(world, flop::world::CraftId::invalid, target, {&path, 1}, 200);
  REQUIRE_FALSE(extended.empty());
  CHECK(extended.front().ut_sec == first_future_ut);
  CHECK(forecast.searched_through() > 2 * first_frontier);
  for (std::size_t i = 1; i < extended.size(); ++i) {
    CHECK(extended[i - 1].ut_sec < extended[i].ut_sec);
  }
}

TEST_CASE("Map forecasts show encounters with a body outside the path frame") {
  using namespace flop;
  world::Universe world(
      {.bodies =
           {{"Root", 1, 1, 86400, {}},
            {"Primary", 1, 1, 86400, world::BodyOrbitConfig{"Root", 4, 0, 0, 0, 0}},
            {"Target", 0.01, 0.01, 86400, world::BodyOrbitConfig{"Root", 5, 0, 0, 0, 0}}},
       .initial_ut_sec = -0.125}
  );
  const auto primary = world.origin_id("Primary");
  const orbit::OrbitState subject{0, {{1, 0}, {0, 1}}, primary};
  const view::TrajectoryPath path{
      primary, {{-0.125, {1, 0}}, {0.125, {1, 0}}}, false, {}, 0, 0, subject
  };
  view::MapEncounterForecast forecast;
  const auto events = forecast.update(
      world, flop::world::CraftId::invalid, view::Focus{std::string("Target")}, {&path, 1}, 0.125
  );
  REQUIRE(events.size() == 1);
  CHECK(events.front().ut_sec == Catch::Approx(0).margin(1e-12));
  CHECK(events.front().id.origin_id == primary);
  CHECK(events.front().position_meters.approx({1, 0}));
  CHECK(events.front().target_position_meters.approx({1, 0}));
  CHECK(forecast.searched_through() == 0.125);
}

TEST_CASE("A selected target craft gets an encounter forecast from its committed seed") {
  using namespace flop;
  world::Universe world(
      {.bodies =
           {{"Root", 1, 1, 86400, {}},
            {"Primary", 1, 0.0001, 86400, world::BodyOrbitConfig{"Root", 4, 0, 0, 0, 0}}},
       .initial_ut_sec = -0.125}
  );
  const auto target = world.add_craft(
      {"Target",
       craft::CraftOrbitState{"Root", {{5, 0}, {0, std::sqrt(1. / 5)}}, 0},
       {},
       {{"Pod", "pod", "Pod", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const auto primary = world.origin_id("Primary");
  const orbit::OrbitState subject{0, {{1, 0}, {0, 0.01}}, primary};
  const view::TrajectoryPath path{
      primary, {{-0.125, {1, 0}}, {0.125, {1, 0}}}, false, {}, 0, 0, subject
  };
  const auto &live = world.craft(target);
  REQUIRE(live.forecast().segments.patches.empty());
  view::MapEncounterForecast forecast;

  auto prefix = path;
  prefix.samples.back().ut_sec = -0.01;
  CHECK(forecast
            .update(world, flop::world::CraftId::invalid, view::Focus{target}, {&prefix, 1}, -0.01)
            .empty());
  CHECK(forecast.searched_through() == -0.01);
  const auto events =
      forecast.update(world, flop::world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125);
  REQUIRE(events.size() == 1);
  const auto ut = events.front().ut_sec;
  CHECK(ut == Catch::Approx(0).margin(1e-12));
  CHECK(events.front().id.origin_id == primary);
  CHECK(events.front().target_position_meters.approx({1, 0}));
  CHECK(forecast.searched_through() == 0.125);
  CHECK(live.forecast().segments.patches.empty());
  CHECK(world.ut_sec() == -0.125);

  REQUIRE_FALSE(world.tick(0.01).blocked);
  const auto reused =
      forecast.update(world, flop::world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125);
  REQUIRE(reused.size() == 1);
  CHECK(reused.front().ut_sec == ut);
}

TEST_CASE("Map forecasts find closest approach to the root from another frame") {
  using namespace flop;
  world::Universe world(
      {.bodies =
           {{"Root", 0.1, 100, 86400, {}},
            {"Primary", 0.1, 100, 86400, world::BodyOrbitConfig{"Root", 4, 0, 0, 0, 0}}},
       .initial_ut_sec = -0.125}
  );
  const auto primary = world.origin_id("Primary");
  const orbit::OrbitState subject{0, {{-1, 0}, {0, -1}}, primary};
  const view::TrajectoryPath path{
      primary, {{-0.125, {-1, 0}}, {0.125, {-1, 0}}}, false, {}, 0, 0, subject
  };
  view::MapEncounterForecast forecast;
  const auto events = forecast.update(
      world, flop::world::CraftId::invalid, view::Focus{std::string("Root")}, {&path, 1}, 0.125
  );
  REQUIRE(events.size() == 1);
  const auto &event = events.front();
  CHECK(event.ut_sec == Catch::Approx(0).margin(1e-12));
  CHECK(event.id.origin_id == primary);
  CHECK(event.position_meters.approx({-1, 0}));
  CHECK(event.target_position_meters.approx({-4, 0}));
  CHECK(event.separation_meters == Catch::Approx(3));
  CHECK(forecast.searched_through() == 0.125);

  const auto primary_events = forecast.update(
      world, flop::world::CraftId::invalid, view::Focus{std::string("Primary")}, {&path, 1}, 0.125
  );
  CHECK(primary_events.empty());
}

TEST_CASE("Engine shake combines source amplitudes and caps the resulting motion") {
  using namespace flop;
  using namespace flop::view;
  const Viewport viewport{100, 100};
  const ScreenShakeSource one{{0, 0}, 1, 1, 1, 123};
  const std::array one_source{one};
  const auto sample = screen_shake_offset(one_source, viewport, 10, 0.31, 100);
  REQUIRE(sample.length() > 0);
  auto half_output = one;
  half_output.output_fraction = 0.5;
  CHECK(screen_shake_offset(std::array{half_output}, viewport, 10, 0.31, 100)
            .approx(sample * 0.5, 1e-12, 1e-12));
  auto faster = one;
  faster.frequency_hz = 2;
  CHECK_FALSE(
      screen_shake_offset(std::array{faster}, viewport, 10, 0.31, 100).approx(sample, 1e-12, 1e-12)
  );
  const std::array two_sources{one, one};
  const auto added = screen_shake_offset(two_sources, viewport, 10, 0.31, 100);
  CHECK(added.approx(sample * 2, 1e-12, 1e-12));
  // One source's uncapped amplitude at this viewport and zoom.
  const double cap = SCREEN_SHAKE_REFERENCE_METERS * SCREEN_SHAKE_REFERENCE_METERS / 50.0;
  const auto capped = screen_shake_offset(two_sources, viewport, 10, 0.31, cap);
  CHECK(capped.approx(sample, 1e-12, 1e-12));
  for (int i = 0; i < 100; ++i)
    CHECK(screen_shake_offset(two_sources, viewport, 10, i * 0.037, cap).length() <= cap + 1e-12);
  auto muted = one;
  muted.output_fraction = 0;
  CHECK(screen_shake_offset(std::array{muted}, viewport, 10, 0.31) == Vec2d{});
  auto distant = one;
  distant.position_meters = {100, 0};
  const auto far = screen_shake_offset(std::array{distant}, viewport, 10, 0.31, 100);
  CHECK(far.length() < sample.length());
  const auto zoomed_out = screen_shake_offset(one_source, viewport, 5, 0.31, 100);
  CHECK(zoomed_out.length() == Catch::Approx(sample.length() / 4));
  const Viewport tiny{1, 1};
  auto near = one;
  near.position_meters = {0.4, 0};
  const auto close = screen_shake_offset(std::array{near}, tiny, 1e6, 0.31, 1000);
  near.position_meters = {};
  const auto center = screen_shake_offset(std::array{near}, tiny, 1e6, 0.31, 1000);
  CHECK(close.approx(center, 1e-12, 1e-12));
}

TEST_CASE("Flight engine shake shifts scene projection and picking without moving the camera") {
  auto scene = flop::app::load_game_scene(
      flop::config::AssetResolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT))
  );
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const flop::view::Viewport viewport{1280, 720};
  flop::view::CameraState camera{id};
  camera.advance_shake(world, viewport, 0.03);
  CHECK(camera.shake_offset_pixels() == flop::Vec2d{});
  auto &control = static_cast<flop::world::CraftAccess &>(world).mutable_craft(id)->control();
  control.set_throttle(1.0);
  REQUIRE_FALSE(world.tick(0.02).blocked);
  const auto before = flop::view::build_flight(
      camera, {world, id, scene.body_visuals, &world.particles(), viewport}
  );
  const auto position = camera.position_meters;
  camera.advance_shake(world, viewport, 0.037);
  const auto offset = camera.shake_offset_pixels();
  REQUIRE(offset.length() > 0);
  CHECK(offset.length() <= flop::view::SCREEN_SHAKE_CAP_PIXELS);
  CHECK(camera.position_meters == position);
  const auto after = flop::view::build_flight(
      camera, {world, id, scene.body_visuals, &world.particles(), viewport}
  );
  REQUIRE_FALSE(before.sprites.empty());
  REQUIRE(after.sprites.size() == before.sprites.size());
  CHECK(
      after.sprites[0].center_pixels.x ==
      Catch::Approx(before.sprites[0].center_pixels.x + offset.x).margin(1e-4)
  );
  CHECK(
      after.sprites[0].center_pixels.y ==
      Catch::Approx(before.sprites[0].center_pixels.y + offset.y).margin(1e-4)
  );
  const auto picked = camera.pick(
      {after.sprites[0].center_pixels.x, after.sprites[0].center_pixels.y}, viewport, viewport
  );
  REQUIRE(picked);
  CHECK(picked->approx(after.sprites[0].camera_relative_meters + position, 0, 1e-4));
  CHECK(after.hud.text.size() == before.hud.text.size());
  control.set_throttle(0.0);
  REQUIRE_FALSE(world.tick(0.02).blocked);
  camera.advance_shake(world, viewport, 0.02);
  CHECK(camera.shake_offset_pixels() == flop::Vec2d{});
}
