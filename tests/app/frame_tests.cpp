#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/frame.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/ui_grid.hpp"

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

TEST_CASE("Orthographic projection round trips at multiple zooms") {
  const flop::Vec2d position{3.123456789, -7.987654321};
  for (const double pixels_per_meter : {0.125, 5.0, 256.0}) {
    const flop::view::OrthographicProjection projection{{1279, 721}, pixels_per_meter, 0.35};
    CHECK(projection.unproject(projection.project(position)).approx(position));
  }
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
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Child", {{4, 2}, {0, 1}}, 0},
       {std::numbers::pi / 2},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  world.controls().submit(world::ControlManager::SelectCraft{id});
  (void)world.controls().apply_commands();
  const view::Viewport viewport{800, 600};
  view::CameraState flight{id};
  auto map = view::make_map_camera(world, viewport);
  REQUIRE(map.anchor() == view::Focus{id});
  const auto initial = view::build_map_frame(world, map, viewport);
  REQUIRE(initial.draw.bodies.size() == 2);
  CHECK(initial.draw.bodies[1].radius_pixels < viewport.height * 0.5);
  map.lens_span_meters = 14.4;
  map.position_meters = {1, -1};
  const auto frame = view::build_map_frame(world, map, viewport);
  const auto flight_frame =
      flight.build_frame({world, {{"Root", "white", {}, {}, {}}, {"Child", "white", {}, {}, {}}}});
  CHECK(frame.ut_sec == flight_frame.ut_sec);
  CHECK(flight.position_meters == Vec2d{});
  REQUIRE(frame.samples.size() == 3);
  const auto &root = frame.samples.front();
  CHECK(root.id == view::Focus{std::string("Root")});
  CHECK_FALSE(root.primary);
  const auto &craft = frame.samples.back();
  CHECK(craft.ut_sec == frame.ut_sec);
  CHECK(craft.frame == world.frame_id("Child"));
  CHECK(craft.primary == craft.frame);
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
  view::CameraState rotated{id};
  rotated.orientation_rad = std::numbers::pi / 4;
  const auto turned = view::build_map_frame(world, rotated, viewport);
  REQUIRE(turned.draw.craft_symbols.size() == 1);
  CHECK(turned.draw.craft_symbols[0].heading_rad == Catch::Approx(std::numbers::pi / 4));

  world.tick(0.02);
  const auto updated = view::build_map_frame(world, map, viewport);
  const auto live = world.sample_live_craft(id);
  REQUIRE(live);
  REQUIRE(live->craft);
  CHECK(updated.ut_sec == live->ut_sec);
  CHECK(updated.samples.back().ut_sec == live->ut_sec);
  CHECK(updated.samples.back().frame == live->output_frame_id);
  CHECK(updated.samples.back().primary == live->craft->primary_frame_id);
  CHECK(updated.samples.back().state == live->state);
}

TEST_CASE("Map trajectory patches meet at their timed crossing through camera changes") {
  using namespace flop;
  world::Universe world(
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}},
       {"Sibling", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 2e11, 0, 0, 0, 0}}}
  );
  const auto root = world.frame_id("Root");
  const auto child = world.frame_id("Child");
  constexpr double crossing_ut = 4500;
  const Vec2d child_position{1e4, 2e4};
  const auto origin = world.reference_frames().offset(child, root, crossing_ut).position;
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
          {{crossing_ut, child_position}, {5200, {2e4, 18e4}}},
          false,
          {{view::OrbitMarkerKind::periapsis, {5200, {2e4, 18e4}}}}
      },
  };
  view::CameraState camera{std::string{"Root"}};
  camera.position_meters = origin;
  camera.lens_span_meters = 3e6;

  const auto check_crossing = [&](const view::CameraState &view_camera, view::Viewport size) {
    const auto frame = view::build_map_frame(world, view_camera, size, paths);
    const auto &strips = frame.draw.trajectory_strips;
    REQUIRE(strips.size() == 3);
    REQUIRE(strips[0].size() == 4);
    REQUIRE(strips[1].size() == 4);
    REQUIRE(strips[2].size() == 4);
    const auto first_end = (strips[0][2] + strips[0][3]) * 0.5;
    const auto next_start = (strips[1][0] + strips[1][1]) * 0.5;
    CHECK(first_end.approx(next_start));
    const auto root_center = frame.draw.bodies[0].center_pixels;
    const auto child_center = frame.draw.bodies[1].center_pixels;
    const auto scale = frame.projection.pixels_per_meter;
    CHECK(next_start.approx(root_center + Vec2d{crossing.x, -crossing.y} * scale));
    const auto entry = (strips[2][0] + strips[2][1]) * 0.5;
    CHECK(entry.approx(child_center + Vec2d{child_position.x, -child_position.y} * scale));
    CHECK_FALSE(entry.approx(next_start));
    REQUIRE(frame.draw.orbit_markers.size() == 3);
    CHECK(frame.draw.orbit_markers.front().kind == view::OrbitMarkerKind::soi_capture);
    CHECK(frame.draw.orbit_markers.front().anchor_pixels.approx(next_start));
    CHECK(frame.draw.orbit_markers[1].kind == view::OrbitMarkerKind::soi_capture);
    CHECK(frame.draw.orbit_markers[1].anchor_pixels.approx(entry));
    CHECK(frame.draw.orbit_markers[2].kind == view::OrbitMarkerKind::periapsis);
    CHECK(frame.draw.orbit_markers[2].anchor_pixels.approx((strips[2][2] + strips[2][3]) * 0.5));
    for (const auto &strip : strips)
      CHECK((strip[0] - strip[1]).length() == Catch::Approx(3.0));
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
  camera.lens_span_meters = 1e4;
  camera.position_meters = crossing;
  const auto at_crossing = view::build_map_frame(world, camera, {800, 600}, paths);
  REQUIRE(at_crossing.visible_trajectories.size() == 2);
  CHECK(at_crossing.visible_trajectories[1].path_index == 1);
  CHECK(at_crossing.visible_trajectories[1].attachment == root);
  camera.position_meters = world.body_state("Child", world.ut_sec()).position + child_position;
  const auto at_child = view::build_map_frame(world, camera, {800, 600}, paths);
  REQUIRE(at_child.visible_trajectories.size() == 1);
  CHECK(at_child.visible_trajectories.front().path_index == 1);
  CHECK(at_child.visible_trajectories.front().attachment == child);
}

TEST_CASE("Map trajectories preserve separate endpoints for a loop in a moving frame") {
  using namespace flop;
  world::Universe world(
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Planet", 1e6, 2, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}},
       {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Planet", 1e8, 0, 0, 0, 0}}}
  );
  const auto root = world.frame_id("Root");
  const auto planet = world.frame_id("Planet");
  const auto child = world.frame_id("Child");
  const std::array paths{
      view::TrajectoryPath{root, {{-2, {1e11, 0}}, {-1, {1e11, 1e6}}}, false},
      view::TrajectoryPath{planet, {{-1, {1e8, 1e6}}, {0, {1e8, 0}}}, false},
      view::TrajectoryPath{
          child,
          {{0, {2e5, 0}}, {200, {0, 2e5}}, {400, {-3e5, 0}}, {800, {2e5, 0}}},
          true,
          {{view::OrbitMarkerKind::soi_capture, {0, {2e5, 0}}},
           {view::OrbitMarkerKind::periapsis, {0, {2e5, 0}}},
           {view::OrbitMarkerKind::apoapsis, {400, {-3e5, 0}}}}
      }
  };
  const view::Viewport size{800, 600};
  view::CameraState inertial{std::string{"Root"}};
  inertial.lens_span_meters = 1e9;
  inertial.position_meters = world.body_state("Planet", world.ut_sec()).position;
  const auto moving = view::build_map_frame(world, inertial, size, paths);
  // Root, planet (two placements), child (three placements).
  REQUIRE(moving.draw.trajectory_strips.size() == 6);
  const auto &planet_strip = moving.draw.trajectory_strips[3];
  REQUIRE(planet_strip.size() == 8);
  const auto planet_end = world.body_state("Planet", world.ut_sec()).position +
                          world.reference_frames().offset(child, planet, 800).position;
  CHECK(
      ((planet_strip[6] + planet_strip[7]) * 0.5)
          .approx(moving.projection.project(planet_end - inertial.position_meters + Vec2d{2e5, 0}))
  );
  const auto &open_strip = moving.draw.trajectory_strips[4];
  REQUIRE(open_strip.size() == 8);
  const auto end = world.reference_frames().offset(child, root, 800).position;
  CHECK(((open_strip[6] + open_strip[7]) * 0.5)
            .approx(moving.projection.project(end - inertial.position_meters + Vec2d{2e5, 0})));
  CHECK_FALSE(
      ((open_strip[0] + open_strip[1]) * 0.5).approx((open_strip[6] + open_strip[7]) * 0.5)
  );
  REQUIRE(moving.draw.orbit_markers.size() == 3);
  CHECK(moving.draw.orbit_markers.front().kind == view::OrbitMarkerKind::soi_capture);

  const auto child_only = std::span{paths}.last(1);
  const auto stationary = view::build_map_frame(world, inertial, size, child_only);
  REQUIRE(stationary.draw.trajectory_strips.size() == 1);
  const auto &closed_strip = stationary.draw.trajectory_strips.front();
  CHECK(closed_strip == moving.draw.trajectory_strips.back());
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
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Child", 1e5, 1, 86400, world::BodyOrbitConfig{"Root", 1e11, 0, 0, 0, 0}}}
  );
  const auto child = world.frame_id("Child");
  const double soi = world.reference_frames().frame(child).sphere_of_influence_radius;
  const view::TrajectorySample periapsis{0, {5e4, 0}};
  const view::TrajectorySample apoapsis{100, {-2 * soi, 0}};
  const std::array paths{view::TrajectoryPath{
      child,
      {periapsis, apoapsis},
      false,
      {{view::OrbitMarkerKind::periapsis, periapsis}, {view::OrbitMarkerKind::apoapsis, apoapsis}}
  }};
  const view::CameraState camera{std::string{"Child"}};
  const auto frame = view::build_map_frame(world, camera, {800, 600}, paths);
  REQUIRE(frame.draw.trajectory_strips.size() == 1);
  CHECK(frame.draw.orbit_markers.empty());
}

TEST_CASE("The complete body catalog supplies one closed parent-relative orbit per non-root body") {
  using namespace flop;
  const auto scene = app::load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  const auto &world = *scene.universe;
  const auto &frames = world.reference_frames();
  const auto paths = view::sample_body_orbits(frames);
  REQUIRE(paths.size() + 1 == world.bodies().size());
  std::size_t index = 0;
  for (const auto &body : frames.frames()) {
    if (!body.parent) continue;
    const auto &body_path = paths.at(index++);
    CHECK(body_path.body == body.id);
    const auto &path = body_path.path;
    CHECK(path.frame == body.parent);
    CHECK(path.closed);
    CHECK(path.samples.front().position_meters.approx(body.orbit_about_parent->state.position));
    CHECK(path.samples.back().position_meters == path.samples.front().position_meters);
  }
  view::CameraState camera{std::string{"Sun"}};
  camera.lens_span_meters = 5e12;
  const auto map = view::build_map_frame(world, camera, {1280, 720}, {}, paths, scene.body_visuals);
  CHECK(map.draw.bodies.size() == world.bodies().size());
  CHECK(map.draw.body_orbit_strips.size() == paths.size());
  REQUIRE(map.draw.body_orbit_colors.size() == paths.size());
  for (std::size_t i = 0; i < paths.size(); ++i) {
    const auto &name = frames.frame(paths[i].body).name;
    const auto visual =
        std::ranges::find(scene.body_visuals, name, &config::BodyVisualConfig::name);
    REQUIRE(visual != scene.body_visuals.end());
    const auto tint = parse_hex_color(visual->color);
    REQUIRE(tint);
    const auto expected = tint->srgb_to_linear();
    const auto color = map.draw.body_orbit_colors[i];
    CHECK(color.r == expected.r);
    CHECK(color.g == expected.g);
    CHECK(color.b == expected.b);
  }
  CHECK(map.draw.trajectory_strips.empty());
}

TEST_CASE("A moon's orbit follows its moving parent and its SOI follows the moon") {
  using namespace flop;
  world::Universe world(
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}},
       {"Moon", 20, 10, 86400, world::BodyOrbitConfig{"Planet", 2e4, 0, 0, 0, 0}}}
  );
  const auto paths = view::sample_body_orbits(world.reference_frames());
  REQUIRE(paths.size() == 2);
  view::CameraState camera{std::string{"Root"}};
  camera.position_meters = world.body_state("Planet", world.ut_sec()).position;
  camera.lens_span_meters = 1e5;
  const auto check_geometry = [&](view::Viewport size) {
    const auto map = view::build_map_frame(world, camera, size, {}, paths);
    REQUIRE(map.draw.body_orbit_strips.size() == 2);
    const auto &clipped = map.draw.body_orbit_strips.front();
    REQUIRE(clipped.size() >= 4);
    CHECK((clipped[0] - clipped[1]).length() == Catch::Approx(2.0));
    const auto &orbit = map.draw.body_orbit_strips.back();
    const auto planet = world.body_state("Planet", world.ut_sec()).position;
    const auto expected = map.projection.project(
        (planet - camera.position_meters) + paths.back().path.samples.front().position_meters
    );
    CHECK(((orbit[0] + orbit[1]) * 0.5).approx(expected));
    REQUIRE(map.draw.spheres_of_influence.size() == 1);
    const auto moon = map.draw.bodies.back().center_pixels;
    const double radius =
        world.reference_frames().frame(world.frame_id("Moon")).sphere_of_influence_radius *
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
  camera.lens_span_meters = 500;
  const auto close = view::build_map_frame(world, camera, {800, 600}, {}, paths);
  const auto &orbit = close.draw.body_orbit_strips.back();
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
      {{"Root", 3e6, 9.8, 86400, {}},
       {"Planet", 1000, 100, 86400, world::BodyOrbitConfig{"Root", 2e8, 0, 0, 0, 0}}}
  );
  const double radius =
      world.reference_frames().frame(world.frame_id("Planet")).sphere_of_influence_radius;
  const view::Viewport size{800, 600};
  view::CameraState camera{std::string{"Planet"}};
  camera.lens_span_meters *= radius * camera.projection(size).pixels_per_meter / 520.0;

  const auto covered = view::build_map_frame(world, camera, size);
  REQUIRE(covered.draw.spheres_of_influence.size() == 1);
  CHECK(
      covered.draw.spheres_of_influence.front().visibility ==
      Catch::Approx((500.0 / 520.0 - 0.8) / 0.4)
  );

  const auto resized = view::build_map_frame(world, camera, {1280, 960});
  REQUIRE(resized.draw.spheres_of_influence.size() == 1);
  CHECK(resized.draw.spheres_of_influence.front().visibility == 1.0);

  const double scale = camera.projection(size).pixels_per_meter;
  camera.position_meters.x = 150.0 / scale;
  const auto panned = view::build_map_frame(world, camera, size);
  REQUIRE(panned.draw.spheres_of_influence.size() == 1);
  CHECK(panned.draw.spheres_of_influence.front().visibility == 0.5);

  camera.position_meters.x = 1050.0 / scale;
  CHECK(view::build_map_frame(world, camera, size).draw.spheres_of_influence.empty());

  camera.position_meters.x = 0.0;
  camera.lens_span_meters *= 520.0 / 700.0;
  CHECK(view::build_map_frame(world, camera, size).draw.spheres_of_influence.empty());
}

TEST_CASE("The map requests forecast coverage and replaces its trajectory after a burn") {
  using namespace flop;
  const auto scene = app::load_game_scene(config::AssetResolver(FLOP_TEST_ASSET_ROOT));
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
  world.controls().submit(world::ControlManager::SelectCraft{id});
  world.tick(0);
  const auto &craft = world.craft(id);
  const auto &seed = craft.orbit_state();
  const auto mu = world.reference_frames().frame(seed.frame_id).gravitational_parameter;
  const double period = orbit::geometry(mu, seed).period;
  REQUIRE(std::isfinite(period));
  const view::Viewport size{800, 600};
  const auto camera = view::make_map_camera(world, size);
  view::MapTrajectory trajectory;

  const auto initial_paths = trajectory.update(world);
  REQUIRE_FALSE(initial_paths.empty());
  CHECK(craft.forecast().segments.searched_through == Catch::Approx(world.ut_sec() + period));
  const auto initial = view::build_map_frame(world, camera, size, initial_paths);
  REQUIRE_FALSE(initial.draw.trajectory_strips.empty());
  REQUIRE(initial.draw.orbit_markers.size() == 2);
  const auto &strip = initial.draw.trajectory_strips.front();
  for (const auto &marker : initial.draw.orbit_markers) {
    bool on_path = false;
    for (std::size_t i = 0; i + 1 < strip.size(); i += 2) {
      on_path |= ((strip[i] + strip[i + 1]) * 0.5).approx(marker.anchor_pixels);
    }
    CHECK(on_path);
  }
  const auto initial_revision = craft.forecast().forecast_revision;
  const double initial_path_start = initial_paths.front().samples.front().ut_sec;
  REQUIRE_FALSE(world.tick(0.4).blocked);
  const auto coast = trajectory.update(world);
  REQUIRE_FALSE(coast.empty());
  CHECK(coast.front().samples.front().ut_sec == initial_path_start);
  CHECK(craft.forecast().forecast_revision == initial_revision);
  REQUIRE(coast.front().closed);
  const auto coasting_map = view::build_map_frame(world, camera, size, coast);
  REQUIRE_FALSE(coasting_map.draw.trajectory_strips.empty());
  const auto &loop = coasting_map.draw.trajectory_strips.front();
  REQUIRE(loop.size() >= 4);
  CHECK(loop[0] == loop[loop.size() - 2]);
  CHECK(loop[1] == loop.back());

  const auto before_burn = craft.seed_revision();
  world.controls().submit(world::ControlManager::SetThrottle{1.0});
  REQUIRE_FALSE(world.tick(0.4).blocked);
  REQUIRE(craft.seed_revision() != before_burn);
  const auto updated_paths = trajectory.update(world);
  REQUIRE_FALSE(updated_paths.empty());
  CHECK(updated_paths.front().samples.front().ut_sec == world.ut_sec());
  CHECK(craft.forecast().source_seed_revision == craft.seed_revision());
  const auto live = world.sample_live_craft(id);
  REQUIRE(live);
  CHECK(updated_paths.front().samples.front().position_meters.approx(live->state.position));
  const auto updated = view::build_map_frame(world, camera, size, updated_paths);
  REQUIRE_FALSE(updated.draw.trajectory_strips.empty());
  CHECK(updated.draw.trajectory_strips != initial.draw.trajectory_strips);
}

TEST_CASE("The map draws the verified prefix while its forecast request is incomplete") {
  using namespace flop;
  world::Universe world(
      {{"Planet", 10, 1e6, 86400, {}},
       {"Moon", 1, 5e4, 86400, world::BodyOrbitConfig{"Planet", 10000, 0, 0, 0, 0}}}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{10075, -600}, {0, 140}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  world.controls().submit(world::ControlManager::SelectCraft{id});
  world.tick(0);
  const auto &craft = world.craft(id);
  const double period =
      orbit::geometry(world.body("Planet").gravitational_parameter(), craft.orbit_state()).period;
  view::MapTrajectory trajectory;
  const auto paths = trajectory.update(world, 1);
  REQUIRE_FALSE(paths.empty());
  const auto &coverage = craft.forecast().segments;
  CHECK(coverage.searched_through < world.ut_sec() + period);
  CHECK(paths.back().samples.back().ut_sec <= coverage.searched_through);
  const view::Viewport size{800, 600};
  const auto map = view::build_map_frame(world, view::make_map_camera(world, size), size, paths);
  CHECK_FALSE(map.draw.trajectory_strips.empty());

  const double initial_end = coverage.searched_through;
  const auto extended = trajectory.update(world);
  REQUIRE_FALSE(extended.empty());
  CHECK(coverage.searched_through > initial_end);

  // The Moon interrupts a finite-period orbit before the craft can return to its start.
  REQUIRE(std::isfinite(period));
  REQUIRE_FALSE(extended.front().closed);
  REQUIRE(extended.front().samples.back().ut_sec < period);
  REQUIRE(extended.size() >= 2);
  REQUIRE(extended[1].frame == world.frame_id("Moon"));
  const auto camera = view::make_map_camera(world, size);
  const auto crossing_ut = extended.front().samples.back().ut_sec;
  for (int step = 0; step < 2; ++step) {
    REQUIRE_FALSE(world.tick(crossing_ut / 4).blocked);
    const auto coast = trajectory.update(world);
    REQUIRE_FALSE(coast.empty());
    CHECK(coast.front().samples.front().ut_sec == 0);
    const auto frame = view::build_map_frame(world, camera, size, coast);
    REQUIRE(frame.draw.craft_symbols.size() == 1);
    REQUIRE(frame.draw.trajectory_strips.size() >= 2);
    const auto &strip = frame.draw.trajectory_strips.front();
    REQUIRE(strip.size() >= 4);
    CHECK(((strip[0] + strip[1]) * 0.5).approx(frame.draw.craft_symbols.front().center_pixels));
    const auto &next = frame.draw.trajectory_strips[1];
    REQUIRE(next.size() >= 4);
    CHECK(((strip[strip.size() - 2] + strip.back()) * 0.5).approx((next[0] + next[1]) * 0.5));
  }
}

TEST_CASE("The map extends an open forecast beyond one hour through verified escape") {
  using namespace flop;
  world::Universe world(
      {{"Sun", 3e6, 9.8, 86400, {}},
       {"Planet", 1000, 5, 86400, world::BodyOrbitConfig{"Sun", 2e9, 0, 0, 0, 0}}}
  );
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Planet", {{5000, 0}, {0, 55}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  world.controls().submit(world::ControlManager::SelectCraft{id});
  world.tick(0);
  auto &craft = world.craft(id);
  const auto &frames = world.reference_frames();
  const auto planet = world.frame_id("Planet");
  const auto sun = world.frame_id("Sun");
  const auto expected_escape = orbit::first_soi_escape(frames, craft.orbit_state(), 0, 1e6);
  REQUIRE(expected_escape.crossing_ut);
  REQUIRE(*expected_escape.crossing_ut > 3600);

  view::MapTrajectory trajectory;
  auto paths = trajectory.update(world);
  REQUIRE(paths.size() == 1);
  const double initial_end = paths.front().samples.back().ut_sec;
  CHECK(initial_end < *expected_escape.crossing_ut);
  for (int frame = 0; frame < 24 && paths.size() < 2; ++frame) {
    paths = trajectory.update(world);
  }
  REQUIRE(paths.size() >= 2);
  CHECK(paths.front().frame == planet);
  CHECK(paths[1].frame == sun);
  CHECK(paths.front().samples.front().ut_sec == 0);
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(*expected_escape.crossing_ut));
  const auto crossing = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::soi_escape, &view::TrajectoryMarker::kind
  );
  REQUIRE(crossing != paths.front().markers.end());
  CHECK(crossing->sample.ut_sec == paths[1].samples.front().ut_sec);

  const auto &arrival = craft.forecast().segments.patches[1];
  const double arrival_period =
      orbit::geometry(frames.frame(sun).gravitational_parameter, arrival.orbit).period;
  REQUIRE(std::isfinite(arrival_period));
  const double arrival_end = arrival.begin_ut + arrival_period;
  for (int frame = 0; frame < 40 && craft.forecast().segments.searched_through < arrival_end;
       ++frame) {
    paths = trajectory.update(world);
  }
  CHECK(craft.forecast().segments.searched_through >= arrival_end);

  const auto revision = craft.forecast().forecast_revision;
  REQUIRE_FALSE(paths.empty());
  const auto periapsis = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::periapsis, &view::TrajectoryMarker::kind
  );
  REQUIRE(periapsis != paths.front().markers.end());
  CHECK(periapsis->sample.ut_sec == 0);
  const auto old_periapsis = periapsis->sample.position_meters;
  view::CameraState camera{std::string{"Planet"}};
  camera.lens_span_meters = 2e4;
  auto following = view::make_map_camera(world, {800, 600});
  following.lens_span_meters = 2e10;
  const auto local = view::build_map_frame(world, following, {800, 600}, paths);
  REQUIRE(local.draw.trajectory_strips.size() == 3);
  const auto &escape = local.draw.trajectory_strips[1];
  REQUIRE(escape.size() >= 4);
  const auto marker = std::ranges::find(
      local.draw.orbit_markers, view::OrbitMarkerKind::soi_escape, &view::MapOrbitMarkerDraw::kind
  );
  REQUIRE(marker != local.draw.orbit_markers.end());
  CHECK(marker->anchor_pixels.approx((escape[escape.size() - 2] + escape.back()) * 0.5));
  view::CameraState solar{std::string{"Sun"}};
  solar.lens_span_meters = following.lens_span_meters;
  const auto overview = view::build_map_frame(world, solar, {800, 600}, paths);
  CHECK(overview.draw.trajectory_strips.size() == local.draw.trajectory_strips.size());
  const auto &arrival_strip = local.draw.trajectory_strips[2];
  REQUIRE(arrival_strip.size() >= 4);
  const auto arrival_start = (arrival_strip[0] + arrival_strip[1]) * 0.5;
  const auto &displaced = local.draw.trajectory_strips[0];
  REQUIRE(displaced.size() >= 4);
  CHECK(arrival_start.approx((displaced[displaced.size() - 2] + displaced.back()) * 0.5));
  CHECK(std::ranges::count_if(local.draw.orbit_markers, [](const auto &event) {
          return event.kind == view::OrbitMarkerKind::soi_escape;
        }) == 2);
  CHECK(std::ranges::any_of(local.draw.orbit_markers, [&](const auto &event) {
    return event.kind == view::OrbitMarkerKind::soi_escape &&
           event.anchor_pixels.approx(arrival_start);
  }));
  for (const double step : {5.0, 5.0}) {
    REQUIRE_FALSE(world.tick(step).blocked);
    paths = trajectory.update(world);
    REQUIRE_FALSE(paths.empty());
    CHECK(craft.forecast().forecast_revision == revision);
    CHECK(paths.front().samples.front().ut_sec == 0);

    const auto live = world.sample_live_craft(id);
    REQUIRE(live);
    const auto map = view::build_map_frame(world, camera, {800, 600}, paths);
    REQUIRE_FALSE(map.draw.trajectory_strips.empty());
    const auto &strip = map.draw.trajectory_strips.front();
    REQUIRE(strip.size() >= 4);
    CHECK(((strip[0] + strip[1]) * 0.5).approx(map.projection.project(live->state.position)));
    CHECK(std::ranges::none_of(map.draw.orbit_markers, [&](const auto &marker) {
      return marker.kind == view::OrbitMarkerKind::periapsis &&
             marker.anchor_pixels.approx(map.projection.project(old_periapsis));
    }));
  }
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
  world::Universe before(bodies), after(bodies);
  const auto offset = before.reference_frames().offset(
      before.frame_id("Child"), before.frame_id("Root"), before.ut_sec()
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
  REQUIRE(before.craft(id).frame_id() != after.craft(id).frame_id());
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
    const auto frame = camera.build_frame({*world, visuals});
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
  CHECK(compute_planet_shine({0, 0}, {4e6f, 0}, 3e6f, 1).intensity == 0);
  CHECK(compute_planet_shine({9.2e10f, 0}, {0, 0}, 3e6f, 1).intensity == 0);
  CHECK(compute_planet_shine({9.2e10f, 0}, {4e6f, 0}, 3e6f, 0).intensity == 0);
}

TEST_CASE("Flight HUD follows the active craft and omits apoapsis for an open orbit") {
  using namespace flop;
  world::Universe world({{"Root", 1000, 100, 86400, {}}});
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
  world.controls().submit(world::ControlManager::SelectCraft{bound});
  world.controls().submit(world::ControlManager::SetThrottle{0.4});
  (void)world.controls().apply_commands();
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  const view::CameraState camera{bound};
  const auto flight = camera.build_frame({world, visuals});
  REQUIRE(flight.text.size() == 6);
  using view::HudAnchor;
  CHECK(flight.text[0].text.starts_with("Ap "));
  CHECK(flight.text[0].anchor == HudAnchor::top_left);
  CHECK(flight.text[1].text.starts_with("Pe "));
  CHECK(flight.text[1].anchor == HudAnchor::top_left);
  CHECK(flight.text[2].text == "STEER:[------+===---]");
  CHECK(flight.text[2].anchor == HudAnchor::bottom_center);
  CHECK(flight.text[3].text == "THROTTLE:[====      ]");
  CHECK(flight.text[3].anchor == HudAnchor::bottom_center);
  CHECK(flight.text[4].text == "ALT 8.00km");
  CHECK(flight.text[4].anchor == HudAnchor::bottom_right);
  CHECK(flight.text[5].text == "ORB 105.0 m/s");
  CHECK(flight.text[5].anchor == HudAnchor::bottom_right);

  world.controls().submit(world::ControlManager::SelectCraft{escape});
  (void)world.controls().apply_commands();
  const auto open_orbit = camera.build_frame({world, visuals});
  REQUIRE(open_orbit.text.size() == 5);
  CHECK(open_orbit.text.front().text.starts_with("Pe "));
  CHECK(open_orbit.text.back().text == "ORB 200.0 m/s");
  CHECK(std::ranges::none_of(open_orbit.text, [](const auto &draw) {
    return draw.text.starts_with("Ap ");
  }));
}

TEST_CASE("Frame extraction tracks camera and enabled visual plugins without advancing the world") {
  auto scene = flop::app::load_game_scene(
      flop::config::AssetResolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT))
  );
  auto &world = *scene.universe;
  flop::view::CameraState camera{scene.craft.front()};
  const auto first = camera.build_frame({world, scene.body_visuals});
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
  const auto panned = camera.build_frame({world, scene.body_visuals, nullptr, {2560, 1440}});
  CHECK(
      panned.sprites.front().center_pixels.x ==
      Catch::Approx(first.sprites.front().center_pixels.x + 640 + 20)
  );
  CHECK(world.ut_sec() == first.ut_sec);
  const auto &sprite = first.sprites.front();
  world.controls().submit(
      flop::world::ControlManager::SetPluginEnabled{
          {sprite.craft, sprite.part, sprite.plugin}, false
      }
  );
  (void)world.controls().apply_commands();
  CHECK(camera.build_frame({world, scene.body_visuals}).sprites.size() == 2);
}

TEST_CASE("Focus relative projection preserves metre offsets at 1e11 metres") {
  using namespace flop;
  world::Universe world({{"Root", 3e6, 9.8, 86400, {}}});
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
  const auto frame = camera.build_frame({world, {{"Root", "white", {}, {}, {}}}});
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
  const auto turned = camera.build_frame({world, {{"Root", "white", {}, {}, {}}}});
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
  world::Universe world({{"Root", 3e6, 9.8, 86400, {}}});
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
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::CameraState camera{id};
  camera.lens_span_meters = 72;
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  view::FrameBuildContext context{world, visuals, nullptr, {100, 80}};
  const auto frame = camera.build_frame(context);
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
  const auto turned = camera.build_frame(context);
  REQUIRE(turned.lights.size() == 1);
  CHECK(turned.lights[0].center_pixels.x == Catch::Approx(50));
  CHECK(turned.lights[0].center_pixels.y == Catch::Approx(20));
  camera.orientation_rad = 0;

  camera.lens_span_meters = 36;
  const auto zoomed = camera.build_frame(context);
  REQUIRE(zoomed.lights.size() == 1);
  CHECK(zoomed.lights[0].outer_radius_pixels == Catch::Approx(40));
  CHECK(zoomed.lights[0].z_offset_pixels == Catch::Approx(30));
  CHECK(zoomed.lights[0].color == draw.color);
  camera.lens_span_meters = 72;

  camera.position_meters.x = -9;
  CHECK(camera.build_frame(context).lights.size() == 1); // tangent to right edge
  camera.position_meters.x = -9.01;
  CHECK(camera.build_frame(context).lights.empty());
  camera.position_meters = {5.01, 0};
  CHECK(camera.build_frame(context).lights.empty()); // left
  camera.position_meters = {0, 6.01};
  CHECK(camera.build_frame(context).lights.empty()); // bottom
  camera.position_meters = {0, -6.01};
  CHECK(camera.build_frame(context).lights.empty()); // top
  camera.position_meters = {-8.5, 5.5};              // center is 15 pixels beyond each edge
  CHECK(camera.build_frame(context).lights.empty());
  camera.position_meters = {};
  context.viewport.width = 0;
  CHECK(camera.build_frame(context).lights.empty());
  context.viewport.width = 100;
  world.controls().submit(
      world::ControlManager::SetPluginEnabled{{id, draw.part, draw.plugin}, false}
  );
  (void)world.controls().apply_commands();
  CHECK(camera.build_frame(context).lights.empty());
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
  world::Universe world({{"Sun", 3e6, 9.8, 86400, {}}});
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
  const auto frame = camera.build_frame({world, {{"Sun", "white", {}, {}, {}}}});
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
  camera.position_meters = {12345, -6789};
  camera.lens_span_meters = 360;
  camera.orientation_rad = 0.75;
  const auto moved = camera.build_frame({world, {{"Sun", "white", {}, {}, {}}}});
  CHECK(moved.sprites[0].sun.direction == a.direction);
  CHECK(moved.sprites[0].sun.color == a.color);
  CHECK(moved.sprites[0].planet_shine.color == frame.sprites[0].planet_shine.color);
}

TEST_CASE("Map closest approaches project a verified minimum for the selected moon") {
  using namespace flop;
  world::Universe world(
      {{"Root", 1000, 100, 86400, {}},
       {"Moon", 50, 1, 86400, world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}},
      {{"NTO", "N2O4", 1.0, craft::ResourceFlow::stage}}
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
  world.controls().submit(world::ControlManager::SelectCraft{craft});
  (void)world.controls().apply_commands();
  const view::Viewport viewport{800, 600};
  const auto camera = view::make_map_camera(world, viewport);
  view::MapTrajectory prediction;
  (void)prediction.update(world, 4096);
  const auto paths = prediction.update(world, 4096);
  REQUIRE_FALSE(paths.empty());
  const auto events = prediction.encounters(world, view::Focus{std::string("Moon")});
  REQUIRE(events.size() == 1);
  CHECK(events.front().separation_meters == Catch::Approx(1000));
  CHECK(events.front().ut_sec > world.ut_sec());
  CHECK(events.front().ut_sec < paths.front().samples.back().ut_sec);
  auto frame = view::build_map_frame(world, camera, viewport, paths, {}, {}, events);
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
  world.controls().submit(world::ControlManager::SetThrottle{1});
  REQUIRE_FALSE(world.tick(0.1).blocked);
  REQUIRE(world.craft(craft).seed_revision() != seed_revision);
  const auto updated_paths = prediction.update(world, 4096);
  const auto after_burn = prediction.encounters(world, view::Focus{std::string("Moon")});
  REQUIRE_FALSE(after_burn.empty());
  auto updated = view::build_map_frame(world, camera, viewport, updated_paths, {}, {}, after_burn);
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
