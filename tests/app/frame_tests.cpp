#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/math/utils.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/view/announcement.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/input_router.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/map_sweep.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/orthographic_projection.hpp"
#include "flop/view/planet_grid.hpp"
#include "flop/view/screen.hpp"
#include "flop/view/screen_shake.hpp"
#include "flop/view/ui_grid.hpp"
#include "flop/world/control_session.hpp"

#include "support/orbital_scene.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniverseTickAccess;

TEST_CASE("Queued crossing announcements display once in order") {
  flop::view::Announcement announcement;
  announcement.show("Time Warp: x1000");
  announcement.enqueue("Entered Mozza's SOI");
  announcement.enqueue("Entered Hamswell's SOI");
  announcement.show("Focus: Hamswell");

  CHECK(announcement.draw().text == "Entered Mozza's SOI");
  announcement.advance(2.5);
  CHECK(announcement.draw().text == "Entered Mozza's SOI");

  announcement.advance(5.0);
  CHECK(announcement.draw().text == "Entered Hamswell's SOI");
  announcement.advance(3.0);
  CHECK(announcement.draw().text.empty());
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
  const view::TrajectorySample buried{0, {5e4, 0}};
  const view::TrajectorySample radial_apsis{25, {0, 0}};
  const view::TrajectorySample valid{50, {2e5, 0}};
  const view::TrajectorySample outside{100, {-2 * soi, 0}};
  const std::array paths{view::TrajectoryPath{
      child,
      {buried, valid, outside},
      false,
      {{view::OrbitMarkerKind::periapsis, buried},
       {view::OrbitMarkerKind::periapsis, radial_apsis},
       {view::OrbitMarkerKind::periapsis, valid},
       {view::OrbitMarkerKind::apoapsis, outside}}
  }};
  view::camera::State camera{std::string{"Child"}};
  camera.lens_span_meters = 6 * soi;
  const auto frame = view::build_map_view(
      {world, flop::world::CraftId::invalid, camera, {800, 600}, paths}
  );
  // Both invalid points are within the displayed projection, so clipping cannot hide them.
  for (const auto &sample : {buried, outside}) {
    const auto point = frame.projection.project(sample.position_meters);
    CHECK(point.x >= 0);
    CHECK(point.x <= 800);
    CHECK(point.y >= 0);
    CHECK(point.y <= 600);
  }
  REQUIRE(frame.draw.orbit_markers.size() == 2);
  CHECK(frame.draw.orbit_markers.front().kind == view::OrbitMarkerKind::periapsis);
  CHECK(frame.draw.orbit_markers.front().ut_sec == radial_apsis.ut_sec);
  CHECK(frame.draw.orbit_markers.back().ut_sec == valid.ut_sec);
}

TEST_CASE("The map and inset show both orbits but only the subject owns the sweep and edits") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const double mu = world.body("Root").gravitational_parameter();
  const auto add = [&](double radius) {
    return world.add_craft(
        {"Test",
         craft::CraftOrbitState{"Root", {{radius, 0}, {0, 0.95 * std::sqrt(mu / radius)}}, 0},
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
    REQUIRE_FALSE(map.draw.orbit_markers.empty());
    for (const auto &marker : map.draw.orbit_markers)
      CHECK(marker.id.craft == subject);
    REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.1).blocked);
  }
}

TEST_CASE("The map requests forecast coverage and replaces its trajectory after a burn") {
  using namespace flop;
  const auto scene = flop::test::orbital_scene();
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
  const auto &craft = world.craft(id);
  const auto &seed = craft.orbit_state();
  const auto mu = world.orbital_origins().origin(seed.origin_id).gravitational_parameter;
  const double period = orbit::geometry(mu, seed).period;
  REQUIRE(std::isfinite(period));
  const view::Viewport size{800, 600};
  const auto camera = view::make_map_camera(world, id);
  view::MapTrajectory trajectory;

  const auto initial_paths = trajectory.update(world, id);
  REQUIRE_FALSE(initial_paths.empty());
  CHECK(trajectory.forecast().segments.searched_through == Catch::Approx(world.ut_sec() + period));
  const auto initial = view::build_map_view({world, id, camera, size, initial_paths});
  const auto committed = world.sample_live_craft(id);
  REQUIRE(committed);
  const auto frame_sample = std::ranges::find(initial.samples, view::Focus{id}, &view::MapSample::id);
  REQUIRE(frame_sample != initial.samples.end());
  CHECK(frame_sample->ut_sec == committed->ut_sec);
  CHECK(frame_sample->origin_id == committed->output_origin_id);
  CHECK(frame_sample->state == committed->state);
  CHECK(trajectory.forecast().source_seed_revision == craft.seed_revision());
  const auto initial_revision = trajectory.forecast().forecast_revision;
  const double initial_path_start = initial_paths.front().samples.front().ut_sec;
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.4).blocked);
  const auto coast = trajectory.update(world, id);
  REQUIRE_FALSE(coast.empty());
  CHECK(coast.front().samples.front().ut_sec == initial_path_start);
  CHECK(trajectory.forecast().forecast_revision == initial_revision);
  CHECK(trajectory.forecast().source_seed_revision == craft.seed_revision());

  const auto before_burn = craft.seed_revision();
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(id)->control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.4).blocked);
  REQUIRE(craft.seed_revision() != before_burn);
  const auto updated_paths = trajectory.update(world, id);
  REQUIRE_FALSE(updated_paths.empty());
  CHECK(updated_paths.front().samples.front().ut_sec == world.ut_sec());
  CHECK(trajectory.forecast().source_seed_revision == craft.seed_revision());
  const auto live = world.sample_live_craft(id);
  REQUIRE(live);
  CHECK(updated_paths.front().samples.front().position_meters.approx(live->state.position));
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
  const auto map = view::build_map_view({world, id, view::make_map_camera(world, id), size, paths});
  CHECK_FALSE(map.draw.trajectory_strips.empty());
  for (const auto &placement : map.visible_trajectories)
    for (const auto &interval : placement.intervals)
      CHECK(interval.end_ut <= coverage.searched_through);
  for (const auto &path : paths)
    for (const auto &sample : path.samples)
      CHECK(sample.ut_sec <= coverage.searched_through);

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
  const auto camera = view::make_map_camera(world, id);
  const auto crossing_ut = extended.front().samples.back().ut_sec;
  REQUIRE(extended[1].samples.front().ut_sec == crossing_ut);
  const auto incoming = std::ranges::find(
      extended.front().markers, view::OrbitMarkerKind::soi_capture, &view::TrajectoryMarker::kind
  );
  REQUIRE(incoming != extended.front().markers.end());
  REQUIRE(incoming->crossing);
  const auto crossing = *incoming->crossing;
  CHECK(incoming->crossing->from == extended.front().origin_id);
  CHECK(incoming->crossing->to == extended[1].origin_id);
  CHECK(incoming->sample.ut_sec == crossing_ut);
  const auto offset = world.orbital_origins().offset(
      extended[1].origin_id, extended.front().origin_id, crossing_ut
  );
  CHECK(incoming->sample.position_meters.approx(extended[1].samples.front().position_meters + offset.position));
  for (int step = 0; step < 2; ++step) {
    REQUIRE_FALSE(UniverseTickAccess::tick(world, crossing_ut / 4).blocked);
    const auto coast = trajectory.update(world, id);
    REQUIRE_FALSE(coast.empty());
    CHECK(coast.front().samples.front().ut_sec == 0);
    const auto frame = view::build_map_view({world, id, camera, size, coast});
    std::vector<view::OrbitMarkerId> crossing_ids;
    for (const auto &marker : frame.draw.orbit_markers)
      if (marker.kind == view::OrbitMarkerKind::soi_capture && marker.ut_sec == crossing_ut)
        crossing_ids.push_back(marker.id);
    REQUIRE(crossing_ids.size() >= 2);
    CHECK(crossing_ids[0].crossing == crossing);
    CHECK(crossing_ids[1].crossing == crossing);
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

  CHECK(paths[1].samples.front().ut_sec == Catch::Approx(*expected_escape.crossing_ut));
  CHECK(paths[1].samples.back().ut_sec <= trajectory.forecast().segments.searched_through);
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
  sprite.quad.size_meters = {1, 1};
  config.parts.front().plugins.push_back({"Sprite", true, sprite});
  before.add_craft(config, parts);
  after.add_craft(config, parts);
  view::camera::State camera{id};
  camera.offset = {1, -1};
  const std::vector<config::BodyVisualConfig> visuals{
      {"Root", "white", {}, {}, {}}, {"Child", "white", {}, {}, {}}
  };
  for (const auto *world : {&before, &after}) {
    const auto frame =
        flop::view::build_flight(camera, {*world, flop::world::CraftId::invalid, visuals});
    const auto pixels = frame.planets.back().center_pixels;
    CHECK(pixels.x == 390);
    CHECK(pixels.y == 410);
    const auto picked = camera.pick({pixels.x, pixels.y}, frame.viewport, frame.viewport, *world);
    REQUIRE(picked);
    CHECK(picked->approx({-4, -2}));
    REQUIRE(frame.sprites.size() == 1);
    CHECK(frame.sprites.front().camera_relative_meters.approx({-5 + local_offset_meters, 4}));
  }
}

TEST_CASE("Flight readouts follow the viewed craft and its committed resources") {
  using namespace flop;
  auto scene = flop::test::orbital_scene();
  auto &world = *scene.universe;
  const auto pilot = scene.craft.front();
  auto config = flop::test::powered_stack("viewed-");
  config.orbit = craft::CraftOrbitState{"Hamswell", {{3.6e6, 0}, {0, 10000}}, 0};
  const auto viewed = world.add_craft(config, flop::test::stack_types());
  const auto session = world.open_control(pilot);
  REQUIRE(session);

  auto &viewed_craft = *static_cast<world::CraftAccess &>(world).mutable_craft(viewed);
  REQUIRE(viewed_craft.resources().drain(viewed_craft, 1, "NTO", 100) == 100);
  const auto fuel = [&](world::CraftId id) {
    for (const auto &part : world.craft(id).parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        const auto *container = dynamic_cast<const craft::plugin::ResourcePlugin *>(plugin.get());
        if (container) {
          const auto *slot = container->find_slot("NTO");
          if (slot) return slot->amount_units;
        }
      }
    }
    FAIL("NTO container not found");
    return 0.0;
  };
  const auto shown_fuel = [](const view::FlightDrawData &frame) {
    REQUIRE(frame.resource_table);
    const auto row = std::ranges::find(frame.resource_table->rows, "Oxidizer", &view::ResourceRowDraw::name);
    REQUIRE(row != frame.resource_table->rows.end());
    return std::stod(row->amount);
  };
  view::camera::State camera{pilot};
  const auto pilot_frame = view::build_flight(camera, {world, pilot, scene.body_visuals});
  CHECK(shown_fuel(pilot_frame) == Catch::Approx(fuel(pilot)).margin(0.51));
  camera.focus_on(viewed);
  const auto before = view::build_flight(camera, {world, viewed, scene.body_visuals});
  const double viewed_before = fuel(viewed);
  const double pilot_before = fuel(pilot);
  CHECK(shown_fuel(before) == Catch::Approx(viewed_before).margin(0.51));
  CHECK(shown_fuel(before) != shown_fuel(pilot_frame));
  CHECK(std::ranges::none_of(before.hud.text, [](const auto &draw) {
    return draw.text.starts_with("Ap ");
  }));
  CHECK(std::ranges::any_of(pilot_frame.hud.text, [](const auto &draw) {
    return draw.text.starts_with("Ap ");
  }));
  const auto displayed_speed = [](const view::FlightDrawData &frame) {
    const auto row = std::ranges::find_if(frame.hud.text, [](const auto &draw) {
      return draw.text.ends_with(" m/s");
    });
    REQUIRE(row != frame.hud.text.end());
    return std::stod(row->text);
  };
  const auto pilot_sample = world.sample_live_craft(pilot);
  const auto viewed_sample = world.sample_live_craft(viewed);
  REQUIRE(pilot_sample);
  REQUIRE(viewed_sample);
  CHECK(displayed_speed(pilot_frame) == Catch::Approx(pilot_sample->state.velocity.length()).margin(0.051));
  CHECK(displayed_speed(before) == Catch::Approx(viewed_sample->state.velocity.length()).margin(0.051));
  CHECK(displayed_speed(before) != displayed_speed(pilot_frame));

  viewed_craft.control().set_throttle(1);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 1).blocked);
  CHECK(world.session_for_craft(pilot) == *session);
  CHECK(fuel(pilot) == Catch::Approx(pilot_before));
  REQUIRE(fuel(viewed) < viewed_before);
  const auto after = view::build_flight(camera, {world, viewed, scene.body_visuals});
  CHECK(shown_fuel(after) == Catch::Approx(fuel(viewed)).margin(0.51));
  CHECK(shown_fuel(before) - shown_fuel(after) ==
        Catch::Approx(viewed_before - fuel(viewed)).margin(1.01));
}

TEST_CASE("Flight lighting follows a stationary camera across pilot changes") {
  using namespace flop;
  auto scene = flop::test::orbital_scene();
  auto &world = *scene.universe;
  const auto anchor = scene.craft.front();
  auto config = flop::test::powered_stack("distant-");
  config.orbit = craft::CraftOrbitState{"Hamswell", {{3.6e6, 0}, {0, 3000}}, 0};
  const auto offscreen = world.add_craft(config, flop::test::stack_types());
  view::camera::State camera{anchor};
  camera.orientation_rad = 0.4;

  const auto anchored = view::build_flight(camera, {world, anchor, scene.body_visuals});
  REQUIRE_FALSE(anchored.sprites.empty());
  REQUIRE(anchored.lighting.sun_radius > 0.0);
  REQUIRE(anchored.lighting.environment.radius_meters > 0.0);
  for (const auto pilot : {offscreen, world::CraftId::invalid}) {
    const auto frame = view::build_flight(camera, {world, pilot, scene.body_visuals});
    CHECK(std::ranges::none_of(frame.sprites, [offscreen](const auto &sprite) {
      return sprite.craft == offscreen;
    }));
    CHECK(frame.lighting.sun_radius == anchored.lighting.sun_radius);
    CHECK(frame.lighting.sun_center.approx(anchored.lighting.sun_center));
    CHECK(frame.lighting.body_center.approx(anchored.lighting.body_center));
    CHECK(frame.lighting.environment.radius_meters == anchored.lighting.environment.radius_meters);
    CHECK(frame.lighting.shine.center.approx(anchored.lighting.shine.center));
    CHECK(frame.lighting.shine.color == anchored.lighting.shine.color);
  }
}

TEST_CASE("Frame extraction tracks camera and enabled visual plugins without advancing the world") {
  auto scene = flop::test::orbital_scene();
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const double ut = world.ut_sec();
  const auto revision = world.craft(id).seed_revision();
  flop::view::camera::State camera{id};
  const auto first = flop::view::build_flight(camera, {world, id, scene.body_visuals});
  REQUIRE_FALSE(first.sprites.empty());
  const auto sprite = first.sprites.front();
  REQUIRE(sprite.craft == id);
  auto *craft = static_cast<flop::world::CraftAccess &>(world).mutable_craft(id);
  REQUIRE(craft);
  auto *part = craft->find_part(sprite.part);
  REQUIRE(part);
  auto *plugin = part->find_plugin(sprite.plugin);
  REQUIRE(plugin);
  REQUIRE(plugin->enabled());
  camera.update({10, 0, 0}, {1280, 720}, {2560, 1440}, flop::view::ViewMode::flight, world);
  const auto panned = flop::view::build_flight(camera, {world, id, scene.body_visuals});
  REQUIRE(panned.sprites.size() == first.sprites.size());
  CHECK(panned.sprites.front().craft == id);
  CHECK(panned.sprites.front().part == sprite.part);
  CHECK(panned.sprites.front().center_pixels.x != sprite.center_pixels.x);
  CHECK(plugin->enabled());
  CHECK(world.ut_sec() == ut);
  CHECK(world.craft(id).seed_revision() == revision);
  plugin->set_enabled(false);
  CHECK(flop::view::build_flight(camera, {world, id, scene.body_visuals}).sprites.size() ==
        first.sprites.size() - 1);
  CHECK(world.ut_sec() == ut);
  CHECK(world.craft(id).seed_revision() == revision);
}

TEST_CASE("Focus relative projection preserves metre offsets at 1e11 metres") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  craft::plugin::SpriteConfig sprite;
  sprite.quad.size_meters = {2, 4};
  const craft::CraftConfig config{
      "Test", craft::CraftOrbitState{"Root", {{1e11, 0}, {0, 1}}, 0}, {0, 0},
      {{"Pod", "a", "A", {0, 0}, 0, {}, {{"Sprite", true, sprite}}},
       {"Pod", "b", "B", {2, 0}, 0, {}, {{"Sprite", true, sprite}}}}, true
  };
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::camera::State camera{id};
  const auto frame = view::build_flight(
      camera, {world, id, {{"Root", "white", {}, {}, {}}}}
  );
  REQUIRE(frame.sprites.size() == 2);
  CHECK((frame.sprites[1].camera_relative_meters - frame.sprites[0].camera_relative_meters)
            .approx({2, 0}));
  CHECK(frame.sprites[1].center_pixels.x > frame.sprites[0].center_pixels.x);
}

TEST_CASE("Flight sprites draw in descending z-layer order, larger layers behind") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 3e6, 9.8, 86400, {}}}});
  craft::plugin::SpriteConfig front;
  front.quad.size_meters = {1, 1};
  front.quad.z_layer = 0;
  craft::plugin::SpriteConfig back;
  back.quad.size_meters = {1, 1};
  back.quad.z_layer = 2;
  // one part carries two sprites: the front sprite is installed first, but the
  // back sprite must sort ahead of it so it draws first and sits behind
  const craft::CraftConfig config{
      "Layered", craft::CraftOrbitState{"Root", {{4e6, 0}, {0, 1}}, 0}, {0, 0},
      {{"Pod",
        "a",
        "A",
        {0, 0},
        0,
        {},
        {{"Sprite", true, front, "front"}, {"Sprite", true, back, "back"}}}},
      true
  };
  const auto id = world.add_craft(config, {{"Pod", "Pod", 1, true, {}}});
  view::camera::State camera{id};
  const auto frame = view::build_flight(camera, {world, id, {{"Root", "white", {}, {}, {}}}});
  REQUIRE(frame.sprites.size() == 2);
  CHECK(frame.sprites[0].z_layer == 2);
  CHECK(frame.sprites[0].plugin == craft::PluginId("back"));
  CHECK(frame.sprites[1].z_layer == 0);
  CHECK(frame.sprites[1].plugin == craft::PluginId("front"));
}

TEST_CASE("Map approaches use the selected body's state in the forecast path frame") {
  using namespace flop;
  world::Universe world(
      {.bodies = {{"Root", 0.1, 100, 86400, {}},
                  {"Primary", 0.1, 100, 86400, world::BodyOrbitConfig{"Root", 4, 0, 0, 0, 0}},
                  {"Target", 0.01, 0.01, 86400, world::BodyOrbitConfig{"Root", 5, 0, 0, 0, 0}}},
       .initial_ut_sec = -0.125}
  );
  const auto primary = world.origin_id("Primary");
  const auto &origins = world.orbital_origins();
  const auto check = [&](const orbit::OrbitState &seed, const std::string &target) {
    const view::TrajectoryPath path{
        primary, {{-0.125, seed.state.position}, {0.125, seed.state.position}}, false, {}, 0, 0, seed
    };
    view::MapEncounterForecast forecast;
    const auto events = forecast.update(
        world, world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125
    );
    REQUIRE(events.size() == 1);
    const auto event = events.front();
    CHECK(event.ut_sec == Catch::Approx(0).margin(1e-12));
    CHECK(event.ut_sec <= forecast.searched_through());
    CHECK(event.id.origin_id == primary);
    const auto craft_local = orbit::UniversalPropagator(
        origins.origin(primary).gravitational_parameter, seed
    ).position_at(event.ut_sec);
    const auto primary_world = world.body_state("Primary", event.ut_sec).position;
    const auto target_world = world.body_state(target, event.ut_sec).position;
    CHECK(event.position_meters.approx(craft_local));
    CHECK((event.target_position_meters + primary_world).approx(target_world));
    CHECK(event.separation_meters == Catch::Approx((craft_local + primary_world - target_world).length()));
    if (target == "Root") CHECK(event.separation_meters > 0);
    const view::camera::State camera{std::string{"Root"}};
    const auto frame = view::build_map_view(
        {world, world::CraftId::invalid, camera, {800, 600}, {}, {}, {}, events}
    );
    REQUIRE(frame.draw.orbit_markers.size() == 2);
    const auto &a = frame.draw.orbit_markers[0];
    const auto &b = frame.draw.orbit_markers[1];
    CHECK_FALSE(a.id.target_endpoint);
    CHECK(b.id.target_endpoint);
    CHECK(view::pin_id(a.id) == view::pin_id(b.id));
    CHECK(a.ut_sec == event.ut_sec);
    CHECK(b.ut_sec == event.ut_sec);
    CHECK(a.distance_meters == Catch::Approx(event.separation_meters));
    CHECK(b.distance_meters == Catch::Approx(event.separation_meters));
  };
  check({0, {{1, 0}, {0, 1}}, primary}, "Target");
  check({0, {{-1, 0}, {0, -1}}, primary}, "Root");
  const orbit::OrbitState local{0, {{1, 0}, {0, 1}}, primary};
  const view::TrajectoryPath path{primary, {{-0.125, {1, 0}}, {0.125, {1, 0}}}, false, {}, 0, 0, local};
  view::MapEncounterForecast local_forecast;
  CHECK(local_forecast.update(world, world::CraftId::invalid, view::Focus{std::string{"Primary"}}, {&path, 1}, 0.125).empty());
}

TEST_CASE("Map approach groups preserve event identity, time order and miss distance") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 86400, {}}}});
  const auto root = world.origin_id("Root");
  const view::camera::State camera{std::string{"Root"}};
  constexpr view::Viewport viewport{800, 600};
  const auto event = [&](double time, double miss) {
    return view::MapEncounter{
        {{}, root, view::OrbitMarkerKind::encounter, time},
        {9000, 0}, {9000, miss}, miss, time, {0, 100}
    };
  };
  const std::array live{event(5, 500), event(20, 300)};
  const std::array planned{event(15, 400)};
  const auto ordered = view::build_map_view(
      {world, world::CraftId::invalid, camera, viewport, {}, {}, {}, live, nullptr, {}, planned}
  );
  REQUIRE(ordered.draw.orbit_markers.size() == 4);
  for (std::size_t i = 0; i < 2; ++i) {
    const auto &craft = ordered.draw.orbit_markers[2 * i];
    const auto &target = ordered.draw.orbit_markers[2 * i + 1];
    CHECK(craft.ut_sec == (i == 0 ? live[0].ut_sec : planned[0].ut_sec));
    CHECK(target.ut_sec == craft.ut_sec);
    CHECK(craft.id.preview == (i == 1));
    CHECK(target.id.preview == craft.id.preview);
    CHECK_FALSE(craft.id.target_endpoint);
    CHECK(target.id.target_endpoint);
    CHECK(view::pin_id(craft.id) == view::pin_id(target.id));
    CHECK(craft.distance_meters == (i == 0 ? live[0].separation_meters : planned[0].separation_meters));
    CHECK(target.distance_meters == craft.distance_meters);
  }
  auto first = event(10, 400);
  first.position_meters = {1000, 0};
  first.target_position_meters = {1400, 0};
  first.target_orbit_point = view::MapEncounter::TargetOrbitPoint{root, 0, first.target_position_meters};
  first.craft_period = 200;
  auto repeat = first;
  repeat.ut_sec = 90;
  const auto render = [&](const view::MapEncounter &later) {
    const std::array events{first, later};
    return view::build_map_view({world, world::CraftId::invalid, camera, viewport, {}, {}, {}, events});
  };
  const auto grouped = render(repeat);
  REQUIRE(grouped.draw.orbit_markers.size() == 2);
  CHECK_FALSE(grouped.draw.orbit_markers.front().repeated_approach_eta.empty());
  auto other_orbit = repeat;
  other_orbit.target_orbit_point->epoch += 1;
  CHECK(render(other_orbit).draw.orbit_markers.size() == 4);
  auto other_miss = repeat;
  other_miss.position_meters.x += first.separation_meters * 0.0375;
  other_miss.target_position_meters.x -= first.separation_meters * 0.0375;
  other_miss.target_orbit_point->position_meters = other_miss.target_position_meters;
  other_miss.separation_meters = (other_miss.target_position_meters - other_miss.position_meters).length();
  CHECK(render(other_miss).draw.orbit_markers.size() == 4);

  world::Universe system({.bodies = {
      {"Root", 1, 1, 86400, {}},
      {"Target", 0.01, 0.01, 86400, world::BodyOrbitConfig{"Root", 1, 0, 0, 0, 0}}
  }});
  const auto origin = system.origin_id("Root");
  const orbit::OrbitState seed{0, {{100, 0}, {0, 0.1}}, origin};
  view::TrajectoryPath path{origin, {{0, {100, 0}}, {200, {100, 0}}}, false, {}, 0, 0, seed};
  const view::Focus selected{std::string{"Target"}};
  view::MapEncounterForecast full;
  std::span<const view::MapEncounter> extended;
  for (int i = 0; i < 10; ++i) {
    extended = full.update(system, world::CraftId::invalid, selected, {&path, 1}, 200);
    if (extended.size() >= 2) break;
  }
  REQUIRE(extended.size() >= 2);
  const auto a = extended[0];
  const auto b = extended[1];
  const double prefix_end = std::midpoint(a.ut_sec, b.ut_sec);
  path.samples.back().ut_sec = prefix_end;
  view::MapEncounterForecast prefix;
  const auto events = prefix.update(system, world::CraftId::invalid, selected, {&path, 1}, prefix_end, 4096);
  REQUIRE(prefix.searched_through() >= prefix_end);
  REQUIRE(events.size() == 1);
  CHECK(events.front().ut_sec == Catch::Approx(a.ut_sec));
  CHECK(b.ut_sec > prefix.searched_through());
  const view::camera::State overview{std::string{"Root"}};
  const auto prefix_frame = view::build_map_view(
      {system, world::CraftId::invalid, overview, viewport, {}, {}, {}, events}
  );
  REQUIRE(prefix_frame.draw.orbit_markers.size() == 2);
  CHECK(prefix_frame.draw.orbit_markers.front().repeated_approach_eta.empty());
  const auto full_frame = view::build_map_view(
      {system, world::CraftId::invalid, overview, viewport, {}, {}, {}, extended}
  );
  REQUIRE(full_frame.draw.orbit_markers.size() == 2);
  CHECK_FALSE(full_frame.draw.orbit_markers.front().repeated_approach_eta.empty());
}

TEST_CASE("A verified lunar capture enters the forecast when its pass becomes current") {
  using namespace flop;
  world::Universe world({.bodies = {
      {"Root", 1000, 100, 86400, {}},
      {"Moon", 50, 1, 86400, world::BodyOrbitConfig{"Root", 10000, 0, 0, 0, 0}}
  }});
  constexpr double radius = 9900;
  constexpr double phase = -0.255;
  constexpr double target_radius = 7000;
  const double mu = world.body("Root").gravitational_parameter();
  const double speed = std::sqrt(mu / radius);
  const double period = 2 * std::numbers::pi * radius / speed;
  const auto mean_motion = [mu](double r) { return std::sqrt(mu / r) / r; };
  const double target_phase = phase + (mean_motion(radius) - mean_motion(target_radius)) * period / 4;
  const auto add = [&](double r, double angle) {
    return world.add_craft(
        {"Probe", craft::CraftOrbitState{"Root",
          {Vec2d{r, 0}.rotate(angle), Vec2d{0, std::sqrt(mu / r)}.rotate(angle)}, 0}, {},
         {{"Pod", "a", "A", {}, 0, {}, {}}}, true}, {{"Pod", "Pod", 1, true, {}}}
    );
  };
  const auto ship = add(radius, phase);
  const auto target = add(target_radius, target_phase);
  const auto root = world.origin_id("Root");
  const auto moon = world.origin_id("Moon");
  const auto &origins = world.orbital_origins();
  const auto expected = orbit::first_soi_entry(origins, world.craft(ship).orbit_state(), moon, 0, 4 * period);
  REQUIRE(expected.crossing_ut);
  REQUIRE(*expected.crossing_ut > 2 * period);
  view::MapTrajectory trajectory;
  const auto early = trajectory.update(world, ship);
  REQUIRE(early.size() == 1);
  REQUIRE(early.front().closed);
  CHECK(early.front().samples.back().ut_sec == Catch::Approx(period));
  const auto eligible = trajectory.encounters(world, view::Focus{target});
  REQUIRE(eligible.size() == 1);
  CHECK(eligible.front().ut_sec == Catch::Approx(period / 4));
  const view::camera::State camera{std::string{"Root"}};
  const auto early_frame = view::build_map_view({world, ship, camera, {800, 600}, early, {}, {}, eligible});
  CHECK(std::ranges::none_of(early_frame.draw.orbit_markers, [](const auto &m) {
    return m.kind == view::OrbitMarkerKind::soi_capture;
  }));
  auto extended_path = early.front();
  extended_path.verified_end_ut = *expected.crossing_ut;
  view::MapEncounterForecast longer;
  const auto later = longer.update(world, ship, view::Focus{target}, {&extended_path, 1}, *expected.crossing_ut, 16384);
  REQUIRE(later.size() >= 2);
  CHECK(later.front().ut_sec == Catch::Approx(eligible.front().ut_sec));
  CHECK(later[1].ut_sec > period);
  CHECK(later[1].ut_sec < *expected.crossing_ut);
  CHECK(eligible.back().ut_sec < period);

  REQUIRE_FALSE(UniverseTickAccess::tick(world, 2 * period).blocked);
  const auto paths = trajectory.update(world, ship);
  REQUIRE(paths.size() >= 2);
  CHECK(paths.front().origin_id == root);
  CHECK(paths[1].origin_id == moon);
  const double crossing_ut = *expected.crossing_ut;
  CHECK(paths.front().samples.back().ut_sec == Catch::Approx(crossing_ut));
  CHECK(paths[1].samples.front().ut_sec == Catch::Approx(crossing_ut));
  const auto marker = std::ranges::find(
      paths.front().markers, view::OrbitMarkerKind::soi_capture, &view::TrajectoryMarker::kind
  );
  REQUIRE(marker != paths.front().markers.end());
  REQUIRE(marker->crossing);
  CHECK(marker->crossing->from == root);
  CHECK(marker->crossing->to == moon);
  CHECK(marker->sample.ut_sec == Catch::Approx(crossing_ut));
  const auto offset = origins.offset(moon, root, crossing_ut);
  CHECK((paths[1].samples.front().position_meters + offset.position).approx(marker->sample.position_meters));
  const auto frame = view::build_map_view({world, ship, camera, {800, 600}, paths});
  const auto visible = std::ranges::find_if(frame.draw.orbit_markers, [&](const auto &m) {
    return m.kind == view::OrbitMarkerKind::soi_capture && m.id.crossing == marker->crossing;
  });
  REQUIRE(visible != frame.draw.orbit_markers.end());
  CHECK(visible->id.craft == ship);
  CHECK(visible->ut_sec == Catch::Approx(crossing_ut));
}

TEST_CASE("Autosteer target marker follows dragging and stays put on release") {
  using flop::craft::AutoSteerMode;
  flop::view::AutoSteerMarker marker;
  CHECK(marker.advance(0.0, AutoSteerMode::manual, false, 0.0) == 0.0);
  CHECK(marker.advance(1.0, AutoSteerMode::prograde, false, 0.05) != 1.0);
  CHECK(marker.advance(-1.0, AutoSteerMode::manual, true, 0.0) == 2.0 * std::numbers::pi - 1.0);
  CHECK(marker.advance(0.75, AutoSteerMode::manual, true, 0.0) == 0.75);
  CHECK(marker.advance(0.75, AutoSteerMode::manual, false, 0.0) == 0.75);
}

TEST_CASE("Autosteer marker completes a hold sweep while the target moves") {
  using flop::craft::AutoSteerMode;
  flop::view::AutoSteerMarker marker;
  CHECK(marker.advance(0.0, AutoSteerMode::manual, false, 0.0) == 0.0);
  CHECK(marker.advance(1.0, AutoSteerMode::prograde, false, 0.05) == Catch::Approx(0.5));
  CHECK(marker.advance(1.1, AutoSteerMode::prograde, false, 0.05) == Catch::Approx(1.1));
  CHECK(marker.advance(1.2, AutoSteerMode::prograde, false, 0.01) == Catch::Approx(1.2));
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
         {{"CommandPlugin", true, craft::plugin::CommandConfig{true}},
          {"ReactionWheelPlugin", true, craft::plugin::ReactionWheelConfig{40}}}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  const std::vector<config::BodyVisualConfig> visuals{{"Root", "white", {}, {}, {}}};
  view::camera::State camera{id};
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
  CHECK(hud.mode == craft::AutoSteerMode::radial_out);
  CHECK(hud.target.approx({1, 0}));
  CHECK(hud.prograde.approx({-1, 0}));
  CHECK(hud.radial_out.approx({0, 1}));

  const auto map_hud = view::build_map_hud(world, id, camera.orientation_rad);
  REQUIRE(map_hud.auto_steer);
  CHECK(map_hud.auto_steer->craft == id);
  CHECK(map_hud.auto_steer->target.approx(hud.target));
  CHECK(map_hud.auto_steer->prograde.approx(hud.prograde));
  CHECK(map_hud.auto_steer->radial_out.approx(hud.radial_out));

  CHECK_FALSE(hud.maneuver);
  const auto burn_frame = flop::view::build_flight(
      camera, {world, id, visuals, nullptr, {1280, 720}, Vec2d{1, 0}}
  );
  REQUIRE(burn_frame.hud.auto_steer);
  REQUIRE(burn_frame.hud.auto_steer->maneuver);
  CHECK(burn_frame.hud.auto_steer->maneuver->approx({0, 1}));

  const view::Viewport viewport{1280, 720};
  const auto grid = view::UiGrid::make(viewport).value();
  REQUIRE(view::layout_auto_steer(*map_hud.auto_steer, {1.0}, viewport, grid));
  view::AutoSteerPresentation presentation;
  const auto open = presentation.advance(true, {}, false, 0.25);
  REQUIRE(open.scale == Catch::Approx(1.0));
  world.submit(world::StepWarp{5});
  REQUIRE_FALSE(world.step(world::StepRequest::service).blocked);
  REQUIRE(world.warp().rails_only);
  const auto suspended = view::build_map_hud(world, id, camera.orientation_rad);
  REQUIRE(suspended.auto_steer);
  CHECK(suspended.auto_steer->enabled);
  CHECK_FALSE(suspended.auto_steer->actuation_permitted);
  const auto closing = presentation.advance(false, craft::AutoSteerMode::manual, true, 0.1);
  REQUIRE(closing.scale > 0.0);
  CHECK(closing.scale < open.scale);
  const auto closing_layout = view::layout_auto_steer(*suspended.auto_steer, closing, viewport, grid);
  REQUIRE(closing_layout);
  CHECK_FALSE(closing_layout->interactive);
  CHECK_FALSE(closing_layout->buttons.front().hovered);
  CHECK_FALSE(closing_layout->buttons.front().active);
  const auto closed = presentation.advance(false, {}, false, 0.25);
  CHECK_FALSE(view::layout_auto_steer(*suspended.auto_steer, closed, viewport, grid));
  CHECK(std::ranges::any_of(suspended.text, [](const auto &item) {
    return item.text == "AUTO\nSUSP";
  }));
  const auto suspended_target = command->auto_steer_target_rad();
  REQUIRE(world.step().advanced);
  CHECK(command->auto_steer_mode() == craft::AutoSteerMode::radial_out);
  CHECK(command->auto_steer_target_rad() == suspended_target);
  const auto suspended_flight = view::build_flight(camera, {world, id, visuals});
  REQUIRE(suspended_flight.hud.auto_steer);
  CHECK_FALSE(suspended_flight.hud.auto_steer->actuation_permitted);
  world.submit(world::CancelWarp{});
  REQUIRE_FALSE(world.step(world::StepRequest::service).blocked);
  const auto resumed = view::build_map_hud(world, id, camera.orientation_rad);
  REQUIRE(resumed.auto_steer);
  CHECK(resumed.auto_steer->enabled);
  CHECK(resumed.auto_steer->actuation_permitted);
  const auto opening = presentation.advance(true, {}, false, 0.1);
  const auto opening_layout = view::layout_auto_steer(*resumed.auto_steer, opening, viewport, grid);
  REQUIRE(opening_layout);
  CHECK(opening_layout->interactive);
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
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 70).blocked);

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
  for (const auto &event : extended)
    CHECK(event.ut_sec <= forecast.searched_through());
  for (std::size_t i = 1; i < extended.size(); ++i) {
    CHECK(extended[i - 1].ut_sec < extended[i].ut_sec);
  }
}

TEST_CASE("A craft encounter uses the target's committed seed without borrowing its forecast") {
  using namespace flop;
  world::Universe world(
      {.bodies = {{"Root", 1, 1, 86400, {}},
                  {"Primary", 1, 0.0001, 86400, world::BodyOrbitConfig{"Root", 4, 0, 0, 0, 0}}},
       .resources = {{"NTO", "Oxidizer", 1, craft::ResourceFlow::stage}},
       .initial_ut_sec = -0.125}
  );
  const auto target = world.add_craft(
      {"Target", craft::CraftOrbitState{"Root", {{5, 0}, {0, std::sqrt(1. / 5)}}, 0}, {},
       {{"Pod", "pod", "Pod", {}, 0, {},
         {{"EnginePlugin", true, craft::plugin::EngineConfig{.isp_sec = 100, .thrust_newtons = 0.01, .propellant_ratio = {{"NTO", 1}}, .nozzle_angle_rad = std::numbers::pi}},
          {"ResourceContainerPlugin", true, craft::plugin::ResourceConfig{{{"NTO", 10}}, {{"NTO", 10}}, {}}}}}},
       true}, {{"Pod", "Pod", 1, true, {}}}
  );
  const auto primary = world.origin_id("Primary");
  const orbit::OrbitState subject{0, {{1, 0}, {0, 0.01}}, primary};
  view::TrajectoryPath path{primary, {{-0.125, {1, 0}}, {0.125, {1, 0}}}, false, {}, 0, 0, subject};
  const auto &craft = world.craft(target);
  REQUIRE(craft.forecast().segments.patches.empty());
  const auto initial_forecast = craft.forecast();
  const double initial_ut = world.ut_sec();
  view::MapEncounterForecast forecast;
  auto prefix = path;
  prefix.samples.back().ut_sec = -0.01;
  CHECK(forecast.update(world, world::CraftId::invalid, view::Focus{target}, {&prefix, 1}, -0.01).empty());
  CHECK(forecast.searched_through() == -0.01);
  const auto events = forecast.update(world, world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125);
  REQUIRE(events.size() == 1);
  const auto previous = events.front();
  CHECK(previous.ut_sec == Catch::Approx(0).margin(1e-12));
  CHECK(previous.ut_sec <= forecast.searched_through());
  CHECK(previous.target_position_meters.approx({1, 0}));
  CHECK(craft.forecast().segments == initial_forecast.segments);
  CHECK(craft.forecast().source_seed_revision == initial_forecast.source_seed_revision);
  CHECK(craft.forecast().forecast_revision == initial_forecast.forecast_revision);
  CHECK(world.ut_sec() == initial_ut);
  const auto revision = craft.seed_revision();
  static_cast<world::CraftAccess &>(world).mutable_craft(target)->control().set_throttle(1);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.01).blocked);
  REQUIRE(craft.seed_revision() != revision);
  const auto committed_seed = craft.orbit_state();
  const auto live_forecast = craft.forecast();
  const auto committed_ut = world.ut_sec();
  const auto updated = forecast.update(world, world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125);
  REQUIRE(updated.size() == 1);
  const auto changed = updated.front();
  CHECK(changed.ut_sec <= forecast.searched_through());
  const auto target_local = orbit::UniversalPropagator(
      world.orbital_origins().origin(committed_seed.origin_id).gravitational_parameter, committed_seed
  ).position_at(changed.ut_sec);
  const auto offset = world.orbital_origins().offset(committed_seed.origin_id, primary, changed.ut_sec);
  CHECK(changed.target_position_meters.approx(target_local + offset.position));
  CHECK_FALSE(changed.target_position_meters.approx(previous.target_position_meters));
  CHECK(craft.forecast().segments == live_forecast.segments);
  CHECK(craft.forecast().source_seed_revision == live_forecast.source_seed_revision);
  CHECK(craft.forecast().forecast_revision == live_forecast.forecast_revision);
  CHECK(world.ut_sec() == committed_ut);
  const auto repeated = forecast.update(world, world::CraftId::invalid, view::Focus{target}, {&path, 1}, 0.125);
  REQUIRE(repeated.size() == 1);
  CHECK(repeated.front().ut_sec == changed.ut_sec);
  CHECK(repeated.front().target_position_meters == changed.target_position_meters);
}


TEST_CASE(
    "Aim presentation uses each view's projected pilot position and previews without changing the "
    "target"
) {
  using namespace flop;
  auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  auto other_config = test::powered_stack("reference-");
  other_config.orbit->state.position += Vec2d{4, 8};
  const auto other = world.add_craft(std::move(other_config), test::stack_types());
  auto &craft = *static_cast<world::CraftAccess &>(world).mutable_craft(id);
  auto *command = craft.find_auto_steer_command();
  REQUIRE(command);
  command->set_auto_steer_enabled(false, 0.0);
  command->set_auto_steer_target(0.8);
  const auto mode = GENERATE(view::ViewMode::flight, view::ViewMode::map);
  const bool focus_other = GENERATE(false, true);
  const auto anchor = focus_other ? other : id;
  const auto pilot_sample = world.sample_live_craft(id);
  const auto anchor_sample = world.sample_live_craft(anchor);
  REQUIRE(pilot_sample);
  REQUIRE(anchor_sample);
  REQUIRE(pilot_sample->output_origin_id == anchor_sample->output_origin_id);
  const Vec2d relative = pilot_sample->state.position - anchor_sample->state.position;
  view::ViewState views;
  views.active = mode;
  views.flight.subject = views.map.subject = id;
  views.flight.camera.focus_on(anchor);
  views.map.camera.focus_on(anchor);
  views.flight.camera.offset = {2, -3};
  views.map.camera.offset = {2, -3};
  views.flight.camera.orientation_rad = views.map.camera.orientation_rad = 0.4;
  views.map.presentation.advance(1, mode == view::ViewMode::map);
  view::RoutedInput input;
  input.active = mode;
  input.auto_steer_aim.emplace_back(view::ShowAutoSteerAim{});
  app::ManeuverPlanner planner;
  const view::Viewport size{1280, 720};
  const auto pressed =
      view::build_screen(views, input, size, size, 0.1, world, scene.body_visuals, planner);
  if (mode == view::ViewMode::flight) {
    REQUIRE(pressed.flight);
    CHECK(pressed.flight->hud.auto_steer_appearance.scale > 0);
  } else CHECK(pressed.map_hud.auto_steer_appearance.scale > 0);
  const auto &pressed_hud = mode == view::ViewMode::flight ? pressed.flight->hud : pressed.map_hud;
  REQUIRE(pressed_hud.auto_steer);
  const Vec2d held_direction = Vec2d{0, 1}.rotate(0.8 - 0.4);
  CHECK(pressed_hud.auto_steer->target.approx({held_direction.x, -held_direction.y}));
  CHECK_FALSE(command->auto_steer_enabled());
  input.auto_steer_aim = {view::BeginAutoSteerAim{1.2}};
  const auto screen =
      view::build_screen(views, input, size, size, 0.25, world, scene.body_visuals, planner);
  const view::AutoSteerDraw *hud = nullptr;
  if (mode == view::ViewMode::flight) {
    REQUIRE(screen.flight);
    const auto &positions = screen.flight->craft_pixels;
    const auto entry = std::ranges::find(positions, id, &std::pair<world::CraftId, Vec2d>::first);
    REQUIRE(entry != positions.end());
    CHECK(entry->second.approx(
        views.flight.camera.projection(size).project(relative - views.flight.camera.offset)
    ));
    REQUIRE(screen.flight->hud.auto_steer);
    CHECK(screen.flight->hud.auto_steer_appearance.scale > 0);
    hud = &*screen.flight->hud.auto_steer;
  } else {
    REQUIRE(screen.map);
    const auto &positions = screen.map->craft_pixels;
    const auto entry = std::ranges::find(positions, id, &std::pair<world::CraftId, Vec2d>::first);
    REQUIRE(entry != positions.end());
    CHECK(entry->second.approx(screen.map->projection.project(relative - views.map.camera.offset)));
    REQUIRE(screen.map_hud.auto_steer);
    CHECK(screen.map_hud.auto_steer_appearance.scale > 0);
    hud = &*screen.map_hud.auto_steer;
  }
  const Vec2d direction = Vec2d{0, 1}.rotate(1.2 - 0.4);
  CHECK(hud->target.approx({direction.x, -direction.y}));
  CHECK_FALSE(command->auto_steer_enabled());
  CHECK(command->auto_steer_target_rad() == Catch::Approx(0.8));
  input.auto_steer_aim = {view::CancelAutoSteerAim{}};
  (void)view::build_screen(views, input, size, size, 0.01, world, scene.body_visuals, planner);
  CHECK_FALSE(views.auto_steer_aim);
  CHECK(command->auto_steer_target_rad() == Catch::Approx(0.8));
}

TEST_CASE("Craft refocus preserves span and pan cancels the tween") {
  using namespace flop;
  const auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  const auto mode = GENERATE(view::ViewMode::flight, view::ViewMode::map);
  const bool already_focused = GENERATE(false, true);
  view::camera::State camera{
      already_focused ? view::Focus{craft} : view::Focus{std::string{"Hamswell"}}
  };
  camera.lens_span_meters = mode == view::ViewMode::flight ? 100 : 100000;
  camera.offset = {100, 200};
  const auto span = camera.lens_span_meters;
  REQUIRE(camera.frame_focus(view::Focus{craft}, world, mode, true));
  CHECK(camera.anchor() == view::Focus{craft});
  const auto initial = camera.offset;
  REQUIRE(initial.length() > 0);
  camera.advance_focus(0.125, world);
  CHECK(camera.offset.length() < initial.length());
  CHECK(camera.offset.length() > 0);
  CHECK(camera.lens_span_meters == Catch::Approx(span));
  SECTION("Recenter finishes after a quarter second") {
    camera.advance_focus(0.125, world);
    CHECK(camera.offset.length() == Catch::Approx(0));
    CHECK(camera.lens_span_meters == Catch::Approx(span));
  }
  SECTION("Pan cancels the recenter") {
    camera.update({.pan_x = 5}, {1280, 720}, {1280, 720}, mode, world);
    const auto panned = camera.offset;
    camera.advance_focus(1, world);
    CHECK(camera.offset.approx(panned));
  }
}

TEST_CASE("Map recenter preserves the current anchor and span") {
  using namespace flop;
  const auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  const view::Focus anchor{std::string{"Hamswell"}};
  view::camera::State camera{anchor};
  camera.offset = {100, 200};
  camera.lens_span_meters = 100000;
  REQUIRE_FALSE(scene.craft.empty());
  const view::CameraGesture refocus{
      view::ViewMode::map, {}, {1280, 720}, {1280, 720}, view::Focus{scene.craft.front()}, true
  };
  REQUIRE(refocus.apply_focus(camera, world));
  camera.advance_focus(0.125, world);
  CHECK(camera.anchor() == anchor);
  CHECK(camera.offset.length() > 0);
  CHECK(camera.lens_span_meters == Catch::Approx(100000));
  camera.advance_focus(0.125, world);
  CHECK(camera.anchor() == anchor);
  CHECK(camera.offset.length() == Catch::Approx(0));
  CHECK(camera.lens_span_meters == Catch::Approx(100000));
}

TEST_CASE("Flight refocus targets the active craft and preserves span") {
  using namespace flop;
  const auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto craft = scene.craft.front();
  view::camera::State camera{std::string{"Hamswell"}};
  camera.offset = {100, 200};
  camera.lens_span_meters = 100;
  const view::CameraGesture refocus{
      view::ViewMode::flight, {}, {1280, 720}, {1280, 720}, view::Focus{craft}, true
  };
  REQUIRE(refocus.apply_focus(camera, world));
  CHECK(camera.anchor() == view::Focus{craft});
  CHECK(camera.offset.length() > 0);
  camera.advance_focus(0.25, world);
  CHECK(camera.offset.length() == Catch::Approx(0));
  CHECK(camera.lens_span_meters == Catch::Approx(100));
}

TEST_CASE("Surface view follows body-fixed longitude across a full turn") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  const Vec2d surface_point = Vec2d{1000, 0}.rotate(1.49 * std::numbers::pi);
  camera.offset = surface_point;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  CHECK(camera.orientation_rad == Catch::Approx(0.99 * std::numbers::pi));
  const auto &body = world.body("Root");
  const Viewport size{400, 300};
  for (const double seconds : {1.0, 27.0, 74.0}) {
    const double previous = camera.orientation_rad;
    const double before = world.ut_sec();
    UniverseTickAccess::tick(world, seconds);
    REQUIRE(world.ut_sec() > before);
    camera.advance_focus(0, world);
    const double spin = body.rotation().angle_rad(world.ut_sec());
    const auto radial = surface_point.rotate(spin);
    CHECK(camera.world_offset(world).approx(radial));
    CHECK(Vec2d{0, 1}.rotate(camera.orientation_rad).approx(radial / radial.length()));
    CHECK(camera.projection(size).project(radial - camera.world_offset(world)).approx({200, 150}));
    if (seconds == 1.0) {
      CHECK(camera.orientation_rad < 0);
      CHECK(
          shortest_angle_delta(previous, camera.orientation_rad) ==
          Catch::Approx(2 * std::numbers::pi / 100)
      );
    }
  }
}

TEST_CASE("Surface pan steers with the current camera axes on every motion") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 100, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {100, 0};
  camera.lens_span_meters = 40;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  const Viewport size{400, 400};
  Vec2d expected = camera.offset;
  for (const double pixels : {200.0, 100.0, -80.0}) {
    const double previous = camera.orientation_rad;
    expected += Vec2d{-pixels / 10.0, 0}.rotate(previous);
    camera.update({.pan_x = pixels}, size, size, ViewMode::flight, world);
    CHECK(camera.world_offset(world).approx(expected));
    CHECK(camera.orientation_rad != previous);
    CHECK(Vec2d{0, 1}.rotate(camera.orientation_rad).approx(expected / expected.length()));
  }
  const double angle = camera.orientation_rad;
  camera.advance_focus(0.5, world);
  CHECK(camera.orientation_rad == angle);
  CHECK(camera.reference() == camera::Reference::surface);
}

TEST_CASE("Surface zoom holds the cursor near its surface point and updates longitude") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1e6, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {1e6, 0};
  camera.lens_span_meters = 30;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  const Viewport viewport{600, 800};
  const Vec2d cursor{510, 450};
  const auto point = camera.pick(cursor, viewport, viewport, world);
  REQUIRE(point);
  const auto start = camera.world_offset(world);
  const auto orientation = camera.orientation_rad;
  camera.update({.zoom = 2, .zoom_pivot = cursor}, viewport, viewport, ViewMode::flight, world);
  const auto center = camera.world_offset(world);
  CHECK(camera.lens_span_meters == Catch::Approx(30 * std::exp(-0.3)));
  CHECK(center.approx(start + (*point - start) * (1 - std::exp(-0.3))));
  CHECK(camera.orientation_rad != orientation);
  CHECK(Vec2d{0, 1}.rotate(camera.orientation_rad).approx(center / center.length()));
  CHECK(camera.projection(viewport).project(*point - center).approx(cursor, 0, 0.002));
  CHECK(camera.reference() == camera::Reference::surface);
}

TEST_CASE("Every camera view conversion keeps the center and span through the tween") {
  using namespace flop;
  using namespace flop::view;
  using camera::Reference;
  const auto scene = test::orbital_scene();
  const auto &world = *scene.universe;
  const auto anchor = scene.craft.front();
  const auto from = GENERATE(Reference::free, Reference::surface, Reference::craft);
  const auto to = GENERATE(Reference::free, Reference::surface, Reference::craft);
  camera::State camera{anchor};
  const Vec2d offset{3.7, -2.2};
  const Viewport viewport{800, 600};
  camera.offset = offset;
  const double span = camera.lens_span_meters;
  camera.convert_reference(from, world);
  camera.advance_focus(1, world);
  const double before = camera.orientation_rad;
  camera.convert_reference(to, world);
  CHECK(camera.orientation_rad == before);
  for (double elapsed : {0.03, 0.08, 0.15, 1.0}) {
    camera.advance_focus(elapsed, world);
    CHECK(camera.world_offset(world) == offset);
    CHECK(camera.lens_span_meters == span);
    const auto picked = camera.pick({400, 300}, viewport, viewport, world);
    REQUIRE(picked);
    CHECK(*picked == offset);
  }
  camera.convert_reference(from, world);
  camera.advance_focus(1, world);
  CHECK(camera.reference() == from);
  CHECK(camera.world_offset(world) == offset);
  CHECK(camera.lens_span_meters == span);
  CHECK(shortest_angle_delta(camera.orientation_rad, before) == Catch::Approx(0).margin(1e-13));
}

TEST_CASE("Craft view follows attitude and carries the pan offset in craft axes") {
  using namespace flop;
  using namespace flop::view;
  using camera::Reference;
  auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  auto *craft = static_cast<world::CraftAccess &>(world).mutable_craft(id);
  REQUIRE(craft);
  craft->newtonian().set_solved_attitude(0.6, 0, 0);
  camera::State camera{id};
  camera.convert_reference(Reference::craft, world);
  CHECK(camera.orientation_rad == 0);
  camera.advance_focus(0.125, world);
  CHECK(camera.orientation_rad == Catch::Approx(0.3));
  camera.advance_focus(0.125, world);
  const Viewport size{800, 600};
  camera.update({.pan_x = -60, .pan_y = 50}, size, size, ViewMode::flight, world);
  const Vec2d local{60 * camera.lens_span_meters / 600, 50 * camera.lens_span_meters / 600};
  CHECK(camera.world_offset(world).approx(local.rotate(0.6)));
  craft->newtonian().set_solved_attitude(1.1, 0, 0);
  camera.advance_focus(0, world);
  CHECK(camera.orientation_rad == Catch::Approx(1.1));
  CHECK(camera.world_offset(world).approx(local.rotate(1.1)));

  camera.focus_on(std::string{"Hamswell"});
  CHECK(camera.reference() == Reference::craft);
  camera.advance_focus(0, world);
  CHECK(camera.orientation_rad == Catch::Approx(1.1));
  camera.advance_focus(0.25, world);
  CHECK(camera.orientation_rad == 0);
  camera.focus_on(id);
  camera.advance_focus(0.25, world);
  CHECK(camera.reference() == Reference::craft);
  CHECK(camera.orientation_rad == Catch::Approx(1.1));
}

TEST_CASE("Surface pan offset follows the anchor radial basis as the craft moves") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  const auto root = world.origin_id("Root");
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Root", {{1050, 0}, {0, 10}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  camera::State camera{id};
  camera.offset = {9, 3};
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  UniverseTickAccess::install_seed(world, id, {world.ut_sec(), {{0, 1050}, {-10, 0}}, root});
  UniverseTickAccess::publish_at_current_ut(world);
  camera.advance_focus(0, world);
  CHECK(camera.world_offset(world).approx({-3, 9}));
  const Vec2d radial{-3, 1059};
  CHECK(Vec2d{0, 1}.rotate(camera.orientation_rad).approx(radial / radial.length()));
  CHECK(camera.reference() == camera::Reference::surface);
}

TEST_CASE("Free view span is the shorter dimension in flight and map") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  const auto viewport = GENERATE(Viewport{1350, 750}, Viewport{500, 900}, Viewport{2700, 1500});
  camera::State camera{std::string{"Root"}};
  const double span = 37;
  camera.lens_span_meters = span;
  const auto projection = camera.projection(viewport);
  CHECK(
      std::min(viewport.width, viewport.height) / projection.pixels_per_meter == Catch::Approx(span)
  );
  CHECK(camera.orientation_rad == 0);
  CHECK(projection.project({4, 5}).approx(
      {viewport.width / 2.0 + 4 * projection.pixels_per_meter,
       viewport.height / 2.0 - 5 * projection.pixels_per_meter}
  ));
  const Viewport logical{viewport.width / 2, viewport.height / 2};
  const Vec2d cursor{logical.width * 0.7, logical.height * 0.3};
  const auto before = camera.pick(cursor, logical, viewport, world);
  REQUIRE(before);
  camera.update({.zoom = -1, .zoom_pivot = cursor}, logical, viewport, ViewMode::flight, world);
  const auto after = camera.pick(cursor, logical, viewport, world);
  REQUIRE(after);
  CHECK(after->approx(*before));
  CHECK(camera.reference() == camera::Reference::free);

  MapPresentation presentation;
  presentation.advance(0.13, true, true);
  for (double elapsed : {0.0, 1.0}) {
    presentation.advance(elapsed, true, true);
    const auto map = presentation.viewport(viewport).value();
    const auto frame =
        build_map_view({world, world::CraftId::invalid, camera, viewport, {}, {}, {}, {}, &map});
    CHECK(
        std::min(map.source.width, map.source.height) / frame.projection.pixels_per_meter ==
        Catch::Approx(camera.lens_span_meters)
    );
  }
}

TEST_CASE("Rotated picking and the steering handle agree on the world bearing") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {1000, 0};
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  const Viewport viewport{800, 600};
  const auto projection = camera.projection(viewport);
  const Vec2d offset{4, -1};
  const Vec2d pixels = projection.project(offset);
  const auto picked = camera.pick(pixels, viewport, viewport, world);
  REQUIRE(picked);
  CHECK(picked->approx(camera.offset + offset));
  AutoSteerLayout handle{};
  handle.drawable = viewport;
  handle.camera_orientation_rad = camera.orientation_rad;
  CHECK(
      Vec2d{0, 1}
          .rotate(handle.attitude_for(pixels - projection.project({})))
          .approx(offset / offset.length())
  );

  const PresentedMap map{
      MapViewport::full(viewport, viewport), viewport, projection, camera.world_offset(world)
  };
  const auto map_point = map.pick(pixels);
  REQUIRE(map_point);
  CHECK(map_point->approx(*picked));
  const ContextMenu menu{.map_position_meters = map_point};
  CHECK(menu.projected(map.viewport, map.projection, map.camera_position_meters)
            .drawable_offset.approx(pixels));
}

TEST_CASE("Surface view freezes the entry angle and keeps polar pan deltas stable") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {7.5, 0};
  camera.lens_span_meters = 100;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  const double entry_angle = camera.orientation_rad;
  const Viewport viewport{400, 400};
  for (const double pixels : {-10.0, -10.0, -10.0, -10.0}) {
    const auto before = camera.world_offset(world);
    const auto shift = -camera.projection(viewport).unproject_direction({0, pixels}) / 4.0;
    camera.update({.pan_y = pixels}, viewport, viewport, ViewMode::map, world);
    CHECK(camera.world_offset(world).approx(before + shift));
    REQUIRE(camera.frozen_angle_rad());
    CHECK(camera.orientation_rad == Catch::Approx(entry_angle));
    camera.advance_focus(0.1, world);
    CHECK(camera.orientation_rad == Catch::Approx(entry_angle));
  }
  CHECK(camera.world_offset(world).x < 0);
}

TEST_CASE("Surface polar threshold freezes and tweens out") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {4, 0};
  camera.lens_span_meters = 100;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  REQUIRE(camera.frozen_angle_rad());
  const double entry_angle = camera.orientation_rad;
  for (const Vec2d center : {Vec2d{0, 4.5}, Vec2d{-4.5, 0}, Vec2d{0, -5}, Vec2d{5, 0}}) {
    camera.offset = center;
    camera.advance_focus(0.3, world);
    REQUIRE(camera.frozen_angle_rad());
    CHECK(camera.orientation_rad == Catch::Approx(entry_angle));
  }
  camera.offset = {5.1, 0};
  camera.advance_focus(0, world);
  CHECK(camera.orientation_rad == Catch::Approx(entry_angle));
  REQUIRE(camera.frozen_angle_rad());
  camera.advance_focus(0.125, world);
  CHECK(camera.orientation_rad == Catch::Approx(-std::numbers::pi / 4));
  REQUIRE(camera.frozen_angle_rad());
  camera.offset = {0, 6};
  camera.advance_focus(0, world);
  CHECK(camera.orientation_rad == Catch::Approx(-std::numbers::pi / 4));
  camera.offset = {5.1, 0};
  camera.advance_focus(0.125, world);
  CHECK(camera.world_offset(world).approx({5.1, 0}));
  CHECK(camera.lens_span_meters == 100);
  CHECK(camera.orientation_rad == Catch::Approx(-std::numbers::pi / 2));
  CHECK_FALSE(camera.frozen_angle_rad());
  camera.offset = {0, 40};
  camera.advance_focus(0, world);
  CHECK_FALSE(camera.frozen_angle_rad());
  CHECK(camera.orientation_rad == Catch::Approx(0).margin(1e-12));
}

TEST_CASE("Returning to the polar entry region interrupts the exit tween") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {};
  camera.lens_span_meters = 100;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  camera.offset = {60, 0};
  camera.advance_focus(0.125, world);
  const double interrupted = camera.orientation_rad;
  camera.offset = {0, 4};
  camera.advance_focus(0.25, world);
  REQUIRE(camera.frozen_angle_rad());
  CHECK(camera.orientation_rad == Catch::Approx(interrupted));
  CHECK(*camera.frozen_angle_rad() == Catch::Approx(interrupted));
}

TEST_CASE("Surface polar zoom retains its pivot and frozen angle") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {1, 1};
  camera.lens_span_meters = 100;
  camera.convert_reference(camera::Reference::surface, world);
  camera.advance_focus(0.25, world);
  REQUIRE(camera.frozen_angle_rad());
  const auto angle = camera.orientation_rad;
  const Viewport viewport{400, 400};
  const Vec2d cursor{210, 195};
  for (double zoom : {1.0, -1.0, 0.5}) {
    const auto before = camera.pick(cursor, viewport, viewport, world);
    REQUIRE(before);
    camera.update({.zoom = zoom, .zoom_pivot = cursor}, viewport, viewport, ViewMode::map, world);
    const auto after = camera.pick(cursor, viewport, viewport, world);
    REQUIRE(after);
    CHECK(after->approx(*before, 0, 1e-10));
    CHECK(camera.orientation_rad == Catch::Approx(angle));
    REQUIRE(camera.frozen_angle_rad());
  }

  camera::State exiting{std::string{"Root"}};
  exiting.offset = {2.5, 0};
  exiting.lens_span_meters = 100;
  exiting.convert_reference(camera::Reference::surface, world);
  exiting.advance_focus(0.25, world);
  const Vec2d exit_cursor{300, 200};
  const auto before_exit = exiting.pick(exit_cursor, viewport, viewport, world);
  REQUIRE(before_exit);
  exiting.update({.zoom = 6, .zoom_pivot = exit_cursor}, viewport, viewport, ViewMode::map, world);
  const auto after_exit = exiting.pick(exit_cursor, viewport, viewport, world);
  REQUIRE(after_exit);
  CHECK(after_exit->approx(*before_exit, 0, 1e-10));
  CHECK(exiting.orientation_rad == Catch::Approx(0));
  REQUIRE(exiting.frozen_angle_rad());
  exiting.advance_focus(0.125, world);
  CHECK(exiting.orientation_rad != Catch::Approx(0));
}

TEST_CASE("Polar reference conversion preserves center and span for a craft anchor") {
  using namespace flop;
  using namespace flop::view;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  const auto id = world.add_craft(
      {"Test",
       craft::CraftOrbitState{"Root", {{1050, 0}, {0, 10}}, 0},
       {},
       {{"Pod", "a", "A", {}, 0, {}, {}}},
       true},
      {{"Pod", "Pod", 1, true, {}}}
  );
  camera::State camera{id};
  camera.offset = {-1048, 0};
  camera.lens_span_meters = 100;
  const auto center = camera.world_offset(world);
  camera.convert_reference(camera::Reference::surface, world);
  REQUIRE(camera.frozen_angle_rad());
  for (double elapsed : {0.0, 0.125, 0.125}) {
    camera.advance_focus(elapsed, world);
    CHECK(camera.world_offset(world).approx(center));
    CHECK(camera.lens_span_meters == 100);
  }
  const double before = camera.orientation_rad;
  camera.convert_reference(camera::Reference::craft, world);
  CHECK_FALSE(camera.frozen_angle_rad());
  CHECK(camera.orientation_rad == before);
  for (double elapsed : {0.0, 0.125, 0.125}) {
    camera.advance_focus(elapsed, world);
    CHECK(camera.world_offset(world).approx(center));
    CHECK(camera.lens_span_meters == 100);
  }
}

TEST_CASE("Velocity reference controls speed and autosteer directions for the displayed craft") {
  using namespace flop;
  world::Universe world({.bodies = {{"Root", 1000, 100, 10, {}}}});
  const auto id = world.add_craft(
      {"Orbiter",
       craft::CraftOrbitState{"Root", {{9000, 0}, {20, 105}}, 0},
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
  view::camera::State camera{id};
  auto &vehicle = *world.crafts().begin();
  const auto before = world.sample_live_craft(id);
  REQUIRE(before);
  const auto label = [](const view::FlightDrawData &frame) -> const view::TextDraw & {
    REQUIRE(frame.hud.velocity_reference_text);
    return frame.hud.text.at(*frame.hud.velocity_reference_text);
  };
  const auto speed = [](const view::FlightDrawData &frame) {
    const auto found = std::ranges::find_if(frame.hud.text, [](const auto &draw) {
      return draw.text.ends_with(" m/s");
    });
    REQUIRE(found != frame.hud.text.end());
    return std::stod(found->text);
  };
  const auto orbital = view::build_flight(camera, {world, id, visuals});
  REQUIRE(orbital.hud.auto_steer);
  CHECK(label(orbital).text == "ORB");
  CHECK(speed(orbital) == Catch::Approx(before->state.velocity.length()).margin(0.051));
  vehicle.set_velocity_reference(craft::VelocityReference::surface);
  const auto surface = view::build_flight(camera, {world, id, visuals});
  REQUIRE(surface.hud.auto_steer);
  CHECK(label(surface).text == "SURF");
  const auto expected_velocity =
      before->state.velocity -
      (2 * std::numbers::pi / 10.0) * before->state.position.perpendicular();
  CHECK(vehicle.reference_state(before->output_origin_id, before->state)
            .velocity.approx(expected_velocity));
  const craft::plugin::StepState step{before->ut_sec, 0.1, before->output_origin_id, before->state};
  const auto steering = vehicle.steering_step(step);
  CHECK(steering.state == before->state);
  REQUIRE(steering.steering_reference);
  CHECK(steering.steering_reference->velocity.approx(expected_velocity));
  CHECK(speed(surface) == Catch::Approx(expected_velocity.length()).margin(0.051));
  CHECK_FALSE(surface.hud.auto_steer->prograde.approx(orbital.hud.auto_steer->prograde));
  const auto map = view::build_map_hud(world, id, camera.orientation_rad);
  REQUIRE(map.auto_steer);
  CHECK(map.auto_steer->prograde.approx(surface.hud.auto_steer->prograde));
  CHECK(world.sample_live_craft(id)->state == before->state);
}

TEST_CASE("HUD control hover changes only the hovered label") {
  using namespace flop;
  const auto scene = test::orbital_scene();
  auto &world = *scene.universe;
  REQUIRE_FALSE(scene.craft.empty());
  const auto id = scene.craft.front();
  const auto mode = GENERATE(view::ViewMode::flight, view::ViewMode::map);
  view::ViewState views;
  views.active = mode;
  views.flight.subject = views.map.subject = id;
  views.flight.camera.focus_on(id);
  views.map.camera.focus_on(id);
  views.map.presentation.advance(1, mode == view::ViewMode::map);
  view::RoutedInput input;
  input.active = mode;
  app::ManeuverPlanner planner;
  const view::Viewport size{1280, 720};
  const auto first =
      view::build_screen(views, input, size, size, 0, world, scene.body_visuals, planner);
  const auto &plain = mode == view::ViewMode::flight ? first.flight->hud : first.map_hud;
  REQUIRE(plain.auto_steer_status_text);
  const auto original = plain.text[*plain.auto_steer_status_text].tint;
  input.hud_control_hovered = view::HudControl::auto_steer;
  const auto second =
      view::build_screen(views, input, size, size, 0, world, scene.body_visuals, planner);
  const auto &hovered = mode == view::ViewMode::flight ? second.flight->hud : second.map_hud;
  REQUIRE(hovered.auto_steer_status_text);
  CHECK(hovered.text[*hovered.auto_steer_status_text].tint != original);
  if (mode == view::ViewMode::flight) {
    REQUIRE(plain.velocity_reference_text);
    REQUIRE(hovered.velocity_reference_text);
    CHECK(
        plain.text[*plain.velocity_reference_text].tint ==
        hovered.text[*hovered.velocity_reference_text].tint
    );
    input.hud_control_hovered = view::HudControl::velocity_reference;
    const auto third =
        view::build_screen(views, input, size, size, 0, world, scene.body_visuals, planner);
    REQUIRE(third.flight);
    REQUIRE(third.flight->hud.velocity_reference_text);
    const auto &reference_tint =
        third.flight->hud.text[*third.flight->hud.velocity_reference_text].tint;
    CHECK(reference_tint != plain.text[*plain.velocity_reference_text].tint);
    CHECK(reference_tint[2] > reference_tint[1]);
    CHECK(reference_tint[1] > reference_tint[0]);
    input.hud_control_hovered = view::HudControl::altitude_reference;
    const auto fourth =
        view::build_screen(views, input, size, size, 0, world, scene.body_visuals, planner);
    REQUIRE(fourth.flight);
    REQUIRE(fourth.flight->hud.altitude_reference_text);
    REQUIRE(plain.altitude_reference_text);
    const auto &altitude_tint =
        fourth.flight->hud.text[*fourth.flight->hud.altitude_reference_text].tint;
    CHECK(altitude_tint != plain.text[*plain.altitude_reference_text].tint);
    CHECK(altitude_tint[1] > altitude_tint[0]);
    CHECK(altitude_tint[0] > altitude_tint[2]);
    CHECK(
        fourth.flight->hud.text[*fourth.flight->hud.velocity_reference_text].tint ==
        plain.text[*plain.velocity_reference_text].tint
    );
  }
}

TEST_CASE("Altimeter selects datum and terrain independently of velocity reference") {
  using namespace flop;
  constexpr double radius_meters = 100000;
  constexpr double altitude_meters = 100;
  constexpr double epoch_sec = 250;
  world::Universe world(
      {.bodies = {{"Planet", radius_meters, 6, 1000, {}}}, .initial_ut_sec = epoch_sec}
  );
  const auto id = world.add_craft(
      {"Observer",
       craft::CraftOrbitState{
           "Planet", {{radius_meters + altitude_meters, 0}, {0, 200}}, epoch_sec
       },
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
  const std::vector<config::BodyVisualConfig> visuals{{"Planet", "white", {}, {}, {}}};
  view::camera::State camera{id};
  const auto altitude_label = [](const view::FlightDrawData &frame) -> const view::TextDraw & {
    REQUIRE(frame.hud.altitude_reference_text);
    return frame.hud.text.at(*frame.hud.altitude_reference_text);
  };
  const auto altitude_value = [](const view::FlightDrawData &frame) -> const view::TextDraw & {
    REQUIRE(frame.hud.altitude_reference_text);
    return frame.hud.text.at(*frame.hud.altitude_reference_text - 1);
  };
  auto &vehicle = world.crafts().front();
  const auto orbital = view::build_flight(camera, {world, id, visuals});
  CHECK(altitude_label(orbital).text == "ASL");
  CHECK(std::stod(altitude_value(orbital).text) == Catch::Approx(altitude_meters));
  const auto green = parse_hex_color("#71e027")->srgb_to_linear();
  const auto &tint = altitude_label(orbital).tint;
  CHECK(tint[0] == Catch::Approx(green.r));
  CHECK(tint[1] == Catch::Approx(green.g));
  CHECK(tint[2] == Catch::Approx(green.b));
  const auto blue = parse_hex_color("#1cabf3")->srgb_to_linear();
  REQUIRE(orbital.hud.velocity_reference_text);
  const auto &velocity_tint = orbital.hud.text[*orbital.hud.velocity_reference_text].tint;
  CHECK(velocity_tint[0] == Catch::Approx(blue.r));
  CHECK(velocity_tint[1] == Catch::Approx(blue.g));
  CHECK(velocity_tint[2] == Catch::Approx(blue.b));

  vehicle.set_velocity_reference(craft::VelocityReference::surface);
  const auto surface_speed = view::build_flight(camera, {world, id, visuals});
  CHECK(altitude_label(surface_speed).text == "ASL");
  CHECK(altitude_value(surface_speed).text == altitude_value(orbital).text);
  vehicle.set_velocity_reference(craft::VelocityReference::orbital);
  vehicle.set_altitude_reference(craft::AltitudeReference::terrain);
  const auto surface = view::build_flight(camera, {world, id, visuals});
  CHECK(surface.hud.text[*surface.hud.velocity_reference_text].text == "ORB");
  CHECK(altitude_label(surface).text == "AGL");
  CHECK(altitude_label(surface).tint == tint);
  CHECK(altitude_value(surface).anchor == altitude_value(orbital).anchor);
  CHECK(altitude_value(surface).offset_texels == altitude_value(orbital).offset_texels);
  world::TerrainProfile terrain("Planet", radius_meters);
  const double longitude_rad = -std::numbers::pi / 2;
  const double expected = altitude_meters - terrain.elevation(longitude_rad);
  CHECK(std::abs(terrain.elevation(0) - terrain.elevation(longitude_rad)) > 0.01);
  CHECK(std::stod(altitude_value(surface).text) == Catch::Approx(expected).margin(0.006));

  const auto sample = world.sample_live_craft(id);
  REQUIRE(sample);
  world::test::UniversePhysicsAccess::set_landed(
      world,
      id,
      {world.body("Planet").id(), sample->state.position.rotate(-std::numbers::pi / 2), 0}
  );
  const auto landed = view::build_flight(camera, {world, id, visuals});
  CHECK(altitude_label(landed).text == "AGL");
  CHECK(altitude_value(landed).text == altitude_value(surface).text);
}

TEST_CASE("Perspective atmosphere grid covers the visible shell from the default orbit") {
  using namespace flop;
  constexpr view::Viewport viewport{3840, 720};
  constexpr double radius = 3000000.0;
  const double span = GENERATE(0.2, 14.4, 2000.0);
  const double pixels_per_meter = viewport.height / span;
  constexpr double altitude = 80000.0;
  const double focal = viewport.height / (2 * std::tan(view::flight_virtual_fov_rad / 2));
  const Vec2d craft{-1775017.642566629, 2763005.5625398336};
  const view::OrthographicProjection projection{
      viewport, pixels_per_meter, 3 * std::numbers::pi / 4
  };
  const auto center = projection.project(-craft);
  const double radius_pixels = radius * pixels_per_meter;
  const double padding = altitude * pixels_per_meter + std::hypot(viewport.width, viewport.height);
  CHECK_FALSE(view::PlanetGrid::visible(center, radius_pixels, viewport, padding));

  const auto grid = view::PlanetGrid::visible_perspective(
      center, radius_pixels, 1 + altitude / radius, viewport, focal
  );
  REQUIRE(grid);
  CHECK(grid->origin_pixels.x <= 0);
  CHECK(grid->origin_pixels.y <= 0);
  CHECK(grid->origin_pixels.x + grid->extent.width * grid->pixels_per_texel >= viewport.width);
  CHECK(grid->origin_pixels.y + grid->extent.height * grid->pixels_per_texel >= viewport.height);

  // the shell lies outside this rotated frustum and should not allocate a grid
  const view::OrthographicProjection away{viewport, pixels_per_meter, std::numbers::pi / 4};
  CHECK_FALSE(
      view::PlanetGrid::visible_perspective(
          away.project(-craft), radius_pixels, 1 + altitude / radius, viewport, focal
      )
  );
}
