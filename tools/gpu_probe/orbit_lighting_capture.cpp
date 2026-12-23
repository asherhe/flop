#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <SDL3/SDL.h>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include "flop/app/game_scene.hpp"
#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/view/lighting.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/planet_grid.hpp"
#include "flop/view/view_state.hpp"

namespace {

using namespace flop;
constexpr view::Viewport capture_extent{1280, 720};
constexpr view::Viewport coverage_extent{3840, 720};
enum class Capture {
  flight,
  blackout,
  coverage,
  depth,
  atmosphere,
  scattering,
  zoom,
  benchmark,
  sample_count,
  background,
  mask
};
constexpr std::array destinations{"Pyrov", "Hamswell", "Gus", "Discus"};

void write_capture(
    const std::filesystem::path &path,
    const std::vector<std::uint8_t> &pixels,
    view::Viewport extent = capture_extent
) {
  constexpr int channels = 4;
  if (pixels.size() != std::size_t(extent.width) * extent.height * channels)
    throw std::runtime_error("incomplete screenshot buffer");
  if (!stbi_write_png(
          path.string().c_str(),
          extent.width,
          extent.height,
          channels,
          pixels.data(),
          extent.width * channels
      ))
    throw std::runtime_error("could not write " + path.string());
}

void check_grid_contrast(
    render::Renderer &renderer,
    view::MapDrawData map,
    std::span<const config::BodyVisualConfig> visuals,
    const view::PostProcessSettings &settings,
    const view::MapViewport &viewport,
    const std::filesystem::path &output
) {
  const auto grid = renderer.readback_map(map, settings, visuals, viewport);
  map.polar_grids.clear();
  const auto space = renderer.readback_map(map, settings, visuals, viewport);
  std::size_t visible_pixels = 0;
  for (std::size_t channel = 0; channel < grid.size(); channel += 4) {
    if (int(grid[channel]) - int(space[channel]) >= 8) ++visible_pixels;
  }
  if (visible_pixels < grid.size() / 4 / 100)
    throw std::runtime_error(
        "polar grid has insufficient contrast in " + output.filename().string()
    );
  std::cout << output.filename()
            << " grid pixels with at least 8 steps of contrast: " << visible_pixels << '\n';
  write_capture(output, grid, viewport.drawable);
}

void check_live_trajectory(
    render::Renderer &renderer,
    const config::AssetResolver &resolver,
    const std::filesystem::path &output
) {
  auto scene = app::load_game_scene(resolver);
  auto &universe = *scene.universe;
  (void)universe.step(flop::world::StepRequest::service);

  view::MapViewState map;
  map.camera = view::make_map_camera(universe, scene.craft.at(0));
  map.post_process.solar_exposure_stops =
      map.solar_exposure.update(map.camera.offset_to_sun(universe), universe.ut_sec());
  map.body_orbits = view::sample_body_orbits(universe.orbital_origins());
  const auto paths = map.trajectories[scene.craft.at(0)].update(universe, scene.craft.at(0));
  for (bool fullscreen : {true, false}) {
    map.presentation.advance(1, fullscreen);
    auto viewport = map.presentation.viewport(capture_extent).value();
    auto frame = view::build_map_view(
        {universe,
         scene.craft.at(0),
         map.camera,
         capture_extent,
         paths,
         map.body_orbits,
         scene.body_visuals,
         {},
         &viewport}
    );
    if (frame.draw.trajectory_strips.empty() || !frame.draw.sweep.active)
      throw std::runtime_error("the startup orbit did not generate a swept trajectory");
    const auto name = fullscreen ? "live-orbit.png" : "live-orbit-minimap.png";
    viewport.drawable = {viewport.destination.width, viewport.destination.height};
    viewport.destination = {0, 0, viewport.drawable.width, viewport.drawable.height};
    const auto capture = [&](const view::MapDrawData &draw) {
      return renderer.readback_map(draw, map.post_process, scene.body_visuals, viewport);
    };
    auto backdrop = frame.draw;
    backdrop.trajectory_strips.clear();
    const auto background = capture(backdrop);
    const auto count_contrast = [&](const auto &pixels, int steps) {
      std::size_t count = 0;
      for (std::size_t channel = 0; channel < pixels.size(); channel += 4) {
        const int blue = pixels[channel + 2];
        if (blue - int(background[channel + 2]) >= steps && blue - int(pixels[channel]) >= steps)
          ++count;
      }
      return count;
    };
    frame.draw.sweep.active = false;
    const auto route_pixels = count_contrast(capture(frame.draw), 8);
    if (route_pixels < 100)
      throw std::runtime_error("the startup orbit has too few visible pixels");
    frame.draw.sweep.active = true;
    std::size_t least_readable = route_pixels;
    for (float phase : {0.0f, 0.25f, 0.5f, 0.75f}) {
      frame.draw.sweep.phase = phase;
      const auto pixels = capture(frame.draw);
      least_readable = std::min(least_readable, count_contrast(pixels, 24));
      if (phase == 0.5f) write_capture(output / name, pixels, viewport.drawable);
    }
    std::cout << name << " trajectory pixels with at least 24 steps of contrast: " << least_readable
              << '/' << route_pixels << '\n';
    if (least_readable * 5 < route_pixels * 4)
      throw std::runtime_error("the startup orbit loses contrast during the sweep");
  }
}

void check_map_mask(
    render::Renderer &renderer,
    view::MapDrawData map,
    std::span<const config::BodyVisualConfig> visuals,
    const std::filesystem::path &output
) {
  constexpr int line_y = 358;
  map.bodies.push_back({
      .center_pixels = {240, 360},
      .radius_pixels = 48,
      .color = {0.23f, 0.16f, 0.21f},
      .name = "Fallback disc",
  });
  const auto pixel = [](const std::vector<std::uint8_t> &image, int width, int x, int y) {
    const auto start = image.data() + (std::size_t(y) * width + x) * 4;
    return std::array{start[0], start[1], start[2], start[3]};
  };
  const auto at = [&](const std::vector<std::uint8_t> &image, int x, int y = 358) {
    return pixel(image, map.viewport.width, x, y);
  };
  const auto expect = [](bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
  };
  view::PostProcessSettings settings{.exposure_stops = -2.0f};
  map.spheres_of_influence.push_back({{64, line_y + 4}, 56, 1});
  const auto low_world = renderer.readback_map(map, settings, visuals);
  settings.exposure_stops = 2.0f;
  const auto high_world = renderer.readback_map(map, settings, visuals);
  const auto color = view::craft_trajectory_color.srgb_to_linear();
  map.trajectory_strips.push_back(
      {{{8, line_y}, {8, line_y + 2}, {1272, line_y}, {1272, line_y + 2}}, color}
  );
  map.trajectory_strips.push_back(
      {{{8, line_y + 4}, {8, line_y + 6}, {128, line_y + 4}, {128, line_y + 6}},
       {color.r, color.g, color.b, 0.5f}}
  );
  const auto forecast = view::maneuver_trajectory_palette[1].srgb_to_linear();
  map.trajectory_strips.push_back(
      {{{8, line_y + 8}, {8, line_y + 10}, {128, line_y + 8}, {128, line_y + 10}}, forecast}
  );
  const auto high = renderer.readback_map(map, settings, visuals);
  settings.exposure_stops = -2.0f;
  const auto low = renderer.readback_map(map, settings, visuals);

  const auto encoded = at(low, 32);
  const auto authored = view::craft_trajectory_color;
  const std::array wanted{authored.r, authored.g, authored.b};
  for (std::size_t i = 0; i < wanted.size(); ++i)
    expect(std::abs(encoded[i] - wanted[i] * 255.0f) <= 1.0f, "orbit color changed");
  const auto forecast_pixel = at(low, 32, line_y + 8);
  expect(
      forecast_pixel[1] > forecast_pixel[0] + 35 && forecast_pixel[1] > forecast_pixel[2] + 35,
      "forecast lost its authored color"
  );
  expect(encoded == at(high, 32), "orbit color depends on exposure");
  for (const auto *image : {&low, &high}) {
    const auto &background = image == &low ? low_world : high_world;
    const auto linear_blue = [](std::uint8_t value) {
      return Color{0, 0, value / 255.0f}.srgb_to_linear().b;
    };
    const float expected = 0.5f * (color.b + linear_blue(at(background, 32, line_y + 4)[2]));
    const float actual = linear_blue(at(*image, 32, line_y + 4)[2]);
    expect(std::abs(actual - expected) < 0.005f, "orbit opacity did not blend in linear light");
  }
  expect(at(low, 32, line_y + 1) == encoded, "orbit texel lost a row");
  expect(at(low, 32, line_y - 1) == at(low_world, 32, line_y - 1), "orbit edge blurred");
  expect(at(low, 32, line_y + 2) == at(low_world, 32, line_y + 2), "orbit edge blurred");
  expect(at(low_world, 32) != at(high_world, 32), "background did not respond to exposure");
  for (int x : {240, 640}) {
    expect(at(low, x) == at(low_world, x), "orbit visible through body at low exposure");
    expect(at(high, x) == at(high_world, x), "orbit visible through body at high exposure");
    expect(at(low, x) != at(high, x), "body did not respond to exposure");
  }

  expect(at(low, 191) == encoded && at(low, 288) == encoded, "fallback mask escaped its limb");
  expect(
      at(low, 192) == at(low_world, 192) && at(low, 287) == at(low_world, 287),
      "fallback mask left a fringe inside its limb"
  );

  const auto &body = map.bodies.front();
  const int limb = static_cast<int>(body.center_pixels.x - body.radius_pixels);
  bool found_halo = false;
  int last_visible = limb + 6;
  for (int x = limb - 36; x < limb + 6; ++x) {
    const auto blue = at(low, x)[2];
    if (at(low, x) != at(low_world, x)) last_visible = x;
    if (x < limb && blue > at(low_world, x)[2] && blue + 2 < encoded[2]) found_halo = true;
  }
  expect(last_visible >= limb - 3 && last_visible <= limb + 3, "textured mask drifted at limb");
  if (body.name == "Hamswell") expect(found_halo, "halo did not partially mask orbit");

  for (const view::Viewport drawable : {view::Viewport{737, 513}, view::Viewport{393, 273}}) {
    const view::MapViewport region{
        drawable,
        map.viewport,
        {13, 7, drawable.width - 31, drawable.height - 24},
        {19, 211, 841, 299}
    };
    const auto cropped = renderer.readback_map(map, settings, visuals, region);
    const auto &dest = region.destination;
    const auto &source = region.source;
    for (int y = 0; y < drawable.height; ++y) {
      for (int x = 0; x < drawable.width; ++x) {
        const auto actual = pixel(cropped, drawable.width, x, y);
        if (x < dest.x || y < dest.y || x >= dest.x + dest.width || y >= dest.y + dest.height) {
          expect(
              actual == std::array<std::uint8_t, 4>{0, 0, 0, 255}, "map escaped its destination"
          );
          continue;
        }
        const double sx = source.x + (x + 0.5 - dest.x) * source.width / dest.width;
        const double sy = source.y + (y + 0.5 - dest.y) * source.height / dest.height;
        // Exact ties between source texels can round either way after raster interpolation.
        if (std::abs(sx - std::round(sx)) < 0.001 || std::abs(sy - std::round(sy)) < 0.001)
          continue;
        expect(actual == at(low, int(sx), int(sy)), "crop shifted map pixels");
      }
    }
  }
  settings.tonemapping = false;
  const view::PixelRect bounds{0, 0, capture_extent.width, capture_extent.height};
  const view::OrthographicProjection projection{capture_extent, 1};
  const auto region = [&](Vec2d center, double radius, std::optional<std::size_t> parent) {
    return view::PolarGridRegion{
        {}, view::make_polar_grid(center, projection, 270), bounds, radius, parent
    };
  };
  view::MapDrawData weighted{};
  weighted.viewport = capture_extent;
  const Vec2d grid_center{639, 359};
  weighted.polar_grids.push_back(
      {{}, view::make_polar_grid(grid_center, projection, 1500), bounds, 0, std::nullopt}
  );
  const auto weighted_image = renderer.readback_map(weighted, settings, {});
  // sample both rings on the same ray between spokes
  const int minor_ring = at(weighted_image, 681, 503)[0];
  const int major_ring = at(weighted_image, 695, 551)[0];
  const int minor_spoke = at(weighted_image, 761, 367)[0];
  const int base_spoke = at(weighted_image, 761, 359)[0];
  const int added_major_spoke = at(weighted_image, 751, 389)[0];
  std::cout << "Grid brightness (8-bit sRGB), minor/major ring " << minor_ring << '/' << major_ring
            << ", minor/base/refined spoke " << minor_spoke << '/' << base_spoke << '/'
            << added_major_spoke << '\n';
  constexpr int major_contrast = 24;
  expect(
      major_ring >= minor_ring + major_contrast, "a major ring did not stand out from a minor ring"
  );
  expect(
      base_spoke >= minor_spoke + major_contrast &&
          added_major_spoke >= minor_spoke + major_contrast,
      "the base and refined major spokes did not stand out"
  );

  const std::array regions{
      region({575, 335}, 0, std::nullopt),
      region({620, 360}, 180, 0),
      region({760, 360}, 110, 1),
  };
  view::MapDrawData nested{};
  nested.viewport = capture_extent;
  std::array<std::vector<std::uint8_t>, regions.size()> isolated;
  for (std::size_t i = 0; i < regions.size(); ++i) {
    nested.polar_grids = {regions[i]};
    isolated[i] = renderer.readback_map(nested, settings, {});
  }
  nested.polar_grids.assign(regions.begin(), regions.end());
  const auto combined = renderer.readback_map(nested, settings, {});
  std::array<int, regions.size()> visibly_owned{};
  for (int y = 201; y < 520; y += 4) {
    for (int x = 351; x < 900; x += 4) {
      const Vec2d texel{double(x), double(y)};
      const double parent_radius =
          (texel - regions[1].grid.center_pixels).length() - regions[1].soi_radius_pixels;
      const double moon_radius =
          (texel - regions[2].grid.center_pixels).length() - regions[2].soi_radius_pixels;
      if (std::abs(parent_radius) < 2 || std::abs(moon_radius) < 2) continue;
      const std::size_t owner = parent_radius > 0 ? 0 : (moon_radius > 0 ? 1 : 2);
      const auto actual = at(combined, x, y);
      expect(actual == at(isolated[owner], x, y), "polar grid escaped its SOI or exposed a parent");
      if (actual != at(isolated[(owner + 1) % regions.size()], x, y)) ++visibly_owned[owner];
    }
  }
  for (int samples : visibly_owned)
    expect(samples > 0, "polar grid owner was visually untested");
  write_capture(output / "polar-grid-nested.png", combined);

  // stack the faint fills so that drawing them above the grid would measurably dim it
  nested.spheres_of_influence.assign(40, {{640, 360}, 700, 1});
  nested.polar_grids = {region({639, 359}, 0, std::nullopt)};
  const auto grid_over_fill = renderer.readback_map(nested, settings, {});
  nested.polar_grids.clear();
  const auto fill_only = renderer.readback_map(nested, settings, {});
  expect(
      at(grid_over_fill, 300, 359)[0] >= at(fill_only, 300, 359)[0] + 5,
      "SOI fills dimmed the polar grid"
  );
  std::cout << "Map mask readback passed\n";
}

void capture_atmosphere(
    render::Renderer &renderer,
    const world::Universe &universe,
    const std::vector<config::BodyVisualConfig> &visuals,
    const std::filesystem::path &output,
    Capture mode,
    const std::string &name
) {
  view::MapViewState map_view;
  auto &camera = map_view.camera;
  camera = view::camera::State{name};
  const auto to_sun = camera.offset_to_sun(universe);
  camera.orientation_rad = std::atan2(to_sun.y, to_sun.x) - std::numbers::pi;
  auto &settings = map_view.post_process;
  settings.solar_exposure_stops = map_view.solar_exposure.update(to_sun, universe.ut_sec());
  if (mode == Capture::sample_count || mode == Capture::background) {
    settings.tonemapping = false;
    settings.vignette_intensity = 0.0f;
    settings.view_exposure_stops = 0.0f;
    settings.solar_exposure_stops = 0.0f;
    if (mode == Capture::sample_count)
      std::cout << "Atmosphere rays per texel: blue = 1, green = 4, orange = 8\n";
  }
  const double radius = universe.body(name).config().radius_meters;
  const auto scene = [&](double pixels) {
    const bool close = pixels > capture_extent.height;
    camera.lens_span_meters = capture_extent.height * radius / pixels;
    // Center the close-up on a diagonal stretch of the sunlit horizon.
    camera.offset = close ? Vec2d{-radius, 0}.rotate(camera.orientation_rad - 0.5) : Vec2d{};
    auto map = view::build_map_view({universe, world::CraftId::invalid, camera, capture_extent});
    const auto body = std::ranges::find(map.draw.bodies, name, &view::MapDiscDraw::name);
    if (body == map.draw.bodies.end()) throw std::runtime_error("missing map body");
    view::MapDrawData isolated{};
    isolated.viewport = capture_extent;
    isolated.bodies.push_back(*body);
    if (mode == Capture::mask) isolated.polar_grids = std::move(map.draw.polar_grids);
    isolated.show_atmosphere_sample_count = mode == Capture::sample_count;
    if (mode == Capture::background) {
      isolated.trajectory_strips.push_back(
          {{{8, 358}, {8, 360}, {1272, 358}, {1272, 360}}, {0.32f, 0.14f, 0.27f, 1.0f}}
      );
      // A full-resolution point near the sunward limb, separate from the UI-grid line.
      constexpr double y = 306.5;
      const double dy = y - body->center_pixels.y;
      const double distance = body->radius_pixels + (close ? 64.0 : 2.0);
      const double x = body->center_pixels.x - std::sqrt(distance * distance - dy * dy);
      isolated.bodies.push_back(
          {.center_pixels = {std::floor(x) + 0.5, y},
           .radius_pixels = 0.55,
           .color = {0.38f, 0.38f, 0.38f, 1.0f},
           .name = "Capture star"}
      );
    }
    return isolated;
  };

  if (mode == Capture::mask) {
    check_map_mask(renderer, scene(300), visuals, output);
    const auto full = view::MapViewport::full(capture_extent, capture_extent);
    auto overview =
        view::build_map_view({universe, world::CraftId::invalid, camera, capture_extent});
    check_grid_contrast(
        renderer, std::move(overview.draw), visuals, settings, full, output / "polar-grid.png"
    );

    auto inset = view::MapPresentation{}.viewport(capture_extent).value();
    auto minimap = view::build_map_view(
        {universe, world::CraftId::invalid, camera, capture_extent, {}, {}, {}, {}, &inset}
    );
    inset.drawable = {inset.destination.width, inset.destination.height};
    inset.destination = {0, 0, inset.drawable.width, inset.drawable.height};
    check_grid_contrast(
        renderer,
        std::move(minimap.draw),
        visuals,
        settings,
        inset,
        output / "polar-grid-minimap.png"
    );
    return;
  }
  if (mode == Capture::zoom) {
    // Move the horizon by one eighth of a display pixel per frame at fixed UT.
    for (const int start : {88, 304}) {
      for (int frame = 0; frame < 120; ++frame) {
        const auto map = scene(start + frame / 8.0);
        const auto path =
            output / (name + "-" + std::to_string(start) + "-" + std::to_string(frame) + ".png");
        write_capture(path, renderer.readback_map(map, settings, visuals));
      }
    }
    return;
  }

  if (mode == Capture::benchmark) {
    using Clock = std::chrono::steady_clock;
    // Measure rendering through GPU readback at each fixed pose, excluding PNG encoding.
    for (const double pixels : {96.0, 312.0, 48000.0}) {
      const auto map = scene(pixels);
      for (int i = 0; i < 8; ++i)
        static_cast<void>(renderer.readback_map(map, settings, visuals));
      std::array<double, 60> milliseconds{};
      for (auto &elapsed : milliseconds) {
        const auto begin = Clock::now();
        static_cast<void>(renderer.readback_map(map, settings, visuals));
        elapsed = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
      }
      std::ranges::sort(milliseconds);
      std::cout << "BENCH " << pixels << " " << (milliseconds[29] + milliseconds[30]) * 0.5 << " "
                << milliseconds[53] << '\n';
    }
    return;
  }

  for (const double pixels : {48000.0, 312.0, 96.0}) {
    const auto isolated = scene(pixels);
    const auto &body = isolated.bodies.front();
    const std::string shot = pixels > capture_extent.height ? "edge"
                             : pixels == 96.0               ? "disc"
                                                            : "medium";
    auto with_smaa = settings;
    with_smaa.antialiasing = true;
    for (const auto &comparison : {settings, with_smaa}) {
      if ((mode == Capture::sample_count || mode == Capture::background) && comparison.antialiasing)
        continue;
      const std::string suffix = mode == Capture::sample_count ? "-samples.png"
                                 : comparison.antialiasing     ? "-smaa.png"
                                                               : ".png";
      const auto path = output / (name + "-" + shot + suffix);
      write_capture(path, renderer.readback_map(isolated, comparison, visuals));
      std::cout << path << " radius " << body.radius_pixels << " px, solar exposure "
                << settings.solar_exposure_stops << " EV, sunlight " << body.sun_intensity << '\n';
    }
  }
}

void capture_orbits(
    const config::AssetResolver &resolver,
    const std::filesystem::path &output,
    Capture mode,
    const std::string &map_body
) {
  const auto definitions = config::load_body_catalog(resolver);
  std::vector<world::BodyConfig> bodies;
  std::vector<config::BodyVisualConfig> visuals;
  for (const auto &body : definitions) {
    bodies.push_back(body.physical);
    visuals.push_back(body.visual);
  }
  const auto resources = config::load_config<std::vector<craft::ResourceTypeConfig>>(
      resolver, config::AssetPath("assets/resources.yaml")
  );
  const std::unique_ptr<SDL_Window, decltype(&SDL_DestroyWindow)> window(
      SDL_CreateWindow(
          "Orbit lighting capture", capture_extent.width, capture_extent.height, SDL_WINDOW_HIDDEN
      ),
      SDL_DestroyWindow
  );
  if (!window) throw std::runtime_error(SDL_GetError());
  render::Renderer renderer(
      window.get(), resolver, render::shader::ShaderRegistry(render::shader::embedded_manifest())
  );

  if (mode == Capture::depth) {
    const auto visual = std::ranges::find(visuals, "Hamswell", &config::BodyVisualConfig::name);
    if (visual == visuals.end() || !visual->atmosphere)
      throw std::runtime_error("missing Hamswell atmosphere");
    view::FlightDrawData frame;
    frame.viewport = {128, 72};
    frame.post_process.tonemapping = false;
    frame.post_process.antialiasing = false;
    frame.post_process.vignette_intensity = 0;
    view::PlanetDraw body;
    body.name = visual->name;
    body.visual = *visual;
    body.radius_meters = 3000000;
    body.sun_intensity = 0;
    body.sun_direction = {0, 1};
    // A body at sea level without haze must leave the flight background untouched.
    body.radius_pixels = 300000;
    const double focal = frame.viewport.height / (2 * std::tan(view::flight_virtual_fov_rad / 2));
    const double eye_depth = focal / body.radius_pixels;
    body.center_pixels = {64, 36 + body.radius_pixels * std::sqrt(1 - eye_depth * eye_depth)};
    body.sun_intensity = 1;
    body.visual.atmosphere.reset();
    const auto empty = renderer.readback_scene_frame(frame);
    frame.planets = {body};
    const auto without_haze = renderer.readback_scene_frame(frame);
    if (empty != without_haze) throw std::runtime_error("sea-level flight rendered a surface disc");
    std::cout << "sea-level flight has no surface disc\n";
    body.visual = *visual;
    body.visual.surface_material.properties.clear();
    frame.planets.clear();
    auto sprite_config = std::make_shared<craft::plugin::SpriteConfig>();
    sprite_config->material.material_id = "material:craft/sprite";
    sprite_config->material.settings.resources.textures.emplace(
        "albedo", config::MaterialTextureConfig{Color{1, 1, 1, 1}, ColorSpace::linear}
    );
    auto transparent_config = std::make_shared<craft::plugin::SpriteConfig>(*sprite_config);
    transparent_config->material.settings.resources.textures.at("albedo").source =
        Color{1, 1, 1, 0.5f};
    view::SpriteDraw sprite;
    sprite.visual = sprite_config;
    sprite.corners_pixels = {{{0, 72}, {128, 72}, {128, 0}, {0, 0}}};
    const auto sample = [](const std::vector<std::uint16_t> &pixels) {
      const auto value = pixels[(35 * 128 + 64) * 4];
      const int exponent = (value >> 10) & 31;
      const int fraction = value & 1023;
      if (exponent == 0) return std::ldexp(static_cast<double>(fraction), -24);
      return std::ldexp(1.0 + fraction / 1024.0, exponent - 15);
    };
    const auto measure = [&](
                             double radius_pixels, double altitude, int geometry, float sunlight = 0
                         ) {
      body.sun_intensity = sunlight;
      const double focal = frame.viewport.height / (2 * std::tan(view::flight_virtual_fov_rad / 2));
      const double z = focal / radius_pixels;
      const double radial = 1.0 + altitude / body.radius_meters;
      body.radius_pixels = radius_pixels;
      const double eye_y =
          radius_pixels < 1000 ? radial : std::sqrt(std::max(0.0, radial * radial - z * z));
      body.center_pixels = {64, 36 + radius_pixels * eye_y};
      frame.terrain.clear();
      frame.sprites.clear();
      frame.particles.clear();
      if (geometry == 1)
        frame.terrain.push_back({{1, 1, 1, 1}, {{0, 0}, {0, 72}, {128, 0}, {128, 72}}});
      if (geometry >= 2 && geometry <= 4) {
        sprite.visual = geometry == 3 ? transparent_config : sprite_config;
        sprite.corners_pixels =
            geometry == 4 ? std::array<view::PointF, 4>{{{64, 36}, {65, 36}, {65, 35}, {64, 35}}}
                          : std::array<view::PointF, 4>{{{0, 72}, {128, 72}, {128, 0}, {0, 0}}};
        frame.sprites.push_back(sprite);
      }
      if (geometry == 5) {
        frame.particles.push_back(
            {{64.5f, 35.5f},
             1,
             {1, 1, 1, 0.5f},
             0,
             std::make_shared<craft::plugin::ParticleConfig>()}
        );
      }
      frame.planets.clear();
      const double base = sample(renderer.readback_scene_frame(frame));
      frame.planets = {body};
      const double hazy = sample(renderer.readback_scene_frame(frame));
      return hazy / base;
    };
    const double below = measure(300000, -1, 1);
    const double above = measure(300000, 1, 1);
    std::cout << "ground seam transmission below " << below << " above " << above << " delta "
              << std::abs(below - above) << '\n';
    if (std::abs(below - above) > 0.005) throw std::runtime_error("ground altitude seam");
    const double ground = measure(300, 10000, 1);
    const double craft = measure(300, 10000, 2);
    const double transparent = measure(300, 10000, 3);
    const double single_pixel = measure(300, 10000, 4);
    const double particle = measure(300, 10000, 5);
    const double background = measure(300, 10000, 0);
    const double lit_craft = measure(300, 10000, 2, 1);
    std::cout << "zoom transmission ground " << ground << " craft " << craft << " transparent "
              << transparent << " single pixel " << single_pixel << " particle " << particle
              << " background " << background << " craft scattering " << lit_craft - craft << '\n';
    // independent 200000-step integration of this ray gives 0.85603 and 0.74531
    if (!(std::abs(ground - 0.85603) < 0.01 && std::abs(background - 0.74531) < 0.01 &&
          std::abs(ground - craft) < 0.01 && std::abs(ground - transparent) < 0.02 &&
          std::abs(ground - single_pixel) < 0.01 && std::abs(ground - particle) < 0.02 &&
          lit_craft > craft + 0.0001))
      throw std::runtime_error("flight depth attenuation regression");
    return;
  }

  if (mode == Capture::coverage) {
    const auto save = config::load_save(resolver, app::scene_save_path());
    if (save.crafts.empty() || !save.crafts.front().orbit)
      throw std::runtime_error("orbital save has no craft orbit");
    const auto &seed = *save.crafts.front().orbit;
    world::Universe initial(world::UniverseConfig{.bodies = bodies, .resources = resources});
    const auto origin = initial.origin_id(seed.parent_name);
    const orbit::UniversalPropagator propagator(
        initial.body(seed.parent_name).gravitational_parameter(),
        {seed.epoch_sec, seed.state, origin}
    );
    const auto half = [](std::uint16_t value) {
      const int exponent = (value >> 10) & 31;
      const int fraction = value & 1023;
      const double sign = value & 0x8000 ? -1.0 : 1.0;
      if (exponent == 31) return std::numeric_limits<double>::quiet_NaN();
      if (exponent == 0) return sign * std::ldexp(static_cast<double>(fraction), -24);
      return sign * std::ldexp(1.0 + fraction / 1024.0, exponent - 15);
    };
    const std::array scenarios{
        std::pair{0, 0.0},
        std::pair{0, 3 * std::numbers::pi / 4},
        std::pair{300, 0.0},
        std::pair{3500, 0.0}
    };
    for (const auto [time, angle] : scenarios) {
      world::Universe universe(world::UniverseConfig{.bodies = bodies, .resources = resources});
      auto craft = save.crafts.front();
      craft.orbit = craft::CraftOrbitState{seed.parent_name, propagator.state_at(time), 0};
      const auto id = universe.add_craft(std::move(craft), save.part_types);
      (void)universe.step(world::StepRequest::service);
      view::camera::State camera{id};
      camera.orientation_rad = angle;
      auto frame = view::build_flight(camera, {universe, id, visuals, nullptr, coverage_extent});
      frame.hud = {};
      frame.resource_table.reset();
      frame.sprites.clear();
      frame.lights.clear();
      frame.post_process.tonemapping = false;
      frame.post_process.antialiasing = false;
      frame.post_process.vignette_intensity = 0;
      renderer.prepare_scene(view::collect_materials(universe));
      const auto lit = renderer.readback_scene_frame(frame);
      for (auto &body : frame.planets)
        body.sun_intensity = 0;
      const auto all = renderer.readback_scene_frame(frame);
      const auto bodies_in_frame = frame.planets;
      frame.planets.clear();
      const auto base = renderer.readback_scene_frame(frame);
      const auto sample = [&](const std::vector<std::uint16_t> &pixels, int x, int y, int channel) {
        return half(
            pixels[(static_cast<std::size_t>(y) * coverage_extent.width + x) * 4 + channel]
        );
      };
      const auto report = [&](const std::string &name, const std::vector<std::uint16_t> &pixels) {
        std::size_t dim = 0, opaque = 0;
        double alpha_min = 1, alpha_max = 0;
        for (std::size_t i = 0; i < pixels.size(); i += 4) {
          const double reference = half(base[i]);
          const double transmission = reference > 1e-6 ? half(pixels[i]) / reference : 1;
          if (transmission < 0.5) ++dim;
          if (transmission < 0.01) ++opaque;
          const double alpha = half(pixels[i + 3]);
          alpha_min = std::min(alpha_min, alpha);
          alpha_max = std::max(alpha_max, alpha);
        }
        std::cout << name << " T<.5 " << dim << " T<.01 " << opaque << " alpha " << alpha_min
                  << ".." << alpha_max << " samples";
        for (int y : {0, coverage_extent.height / 2, coverage_extent.height - 1}) {
          std::cout << " [";
          for (int x :
               {0,
                coverage_extent.width / 4,
                coverage_extent.width / 2,
                3 * coverage_extent.width / 4,
                coverage_extent.width - 1}) {
            const double reference = sample(base, x, y, 0);
            std::cout << ' ' << std::fixed << std::setprecision(3)
                      << (reference > 1e-6 ? sample(pixels, x, y, 0) / reference : 1);
          }
          std::cout << " ]";
        }
        std::cout << '\n';
      };
      const auto state = universe.sample_live_craft(id)->state;
      std::cout << "coverage t " << time << " angle " << angle << " position " << state.position.x
                << ' ' << state.position.y << " size " << coverage_extent.width << 'x'
                << coverage_extent.height << '\n';
      report("all", all);
      if (time == 0 && angle != 0) {
        const auto ratio = [&](int x) {
          const double reference = sample(base, x, 360, 0);
          if (reference <= 1e-6)
            throw std::runtime_error("coverage check requires a gray background");
          return sample(all, x, 360, 0) / reference;
        };
        const double hit = ratio(960), away = ratio(2880);
        const double lit_hit = sample(lit, 960, 360, 0);
        const double dark_hit = sample(all, 960, 360, 0);
        std::cout << "regression hit " << hit << " away " << away << " scattering "
                  << lit_hit - dark_hit << '\n';
        if (hit > 0.01 || std::abs(away - 1.0) > 0.01 || lit_hit <= dark_hit + 1e-5)
          throw std::runtime_error("perspective atmosphere coverage regression");
      }
      for (const auto &body : bodies_in_frame) {
        if (!body.visual.atmosphere || body.root) continue;
        const double shell_padding =
            body.visual.atmosphere->height_meters * body.radius_pixels / body.radius_meters;
        const double diagonal = std::hypot(coverage_extent.width, coverage_extent.height);
        const auto padded = view::PlanetGrid::visible(
            body.center_pixels, body.radius_pixels, coverage_extent, shell_padding + diagonal
        );
        const auto perspective = view::PlanetGrid::visible_perspective(
            body.center_pixels,
            body.radius_pixels,
            1.0 + body.visual.atmosphere->height_meters / body.radius_meters,
            coverage_extent,
            coverage_extent.height / (2 * std::tan(view::flight_virtual_fov_rad / 2))
        );
        std::cout << "grid " << body.name << " old " << bool(padded) << " perspective "
                  << bool(perspective);
        if (perspective)
          std::cout << " origin " << perspective->origin_pixels.x << ','
                    << perspective->origin_pixels.y << " extent " << perspective->extent.width
                    << 'x' << perspective->extent.height;
        std::cout << '\n';
        if (!perspective) continue;
        frame.planets = {body};
        report(body.name, renderer.readback_scene_frame(frame));
      }
    }
    return;
  }

  if (mode == Capture::blackout) {
    const auto save = config::load_save(resolver, app::scene_save_path());
    if (save.crafts.empty() || !save.crafts.front().orbit)
      throw std::runtime_error("orbital save has no craft orbit");
    const auto &seed = *save.crafts.front().orbit;
    world::Universe initial(world::UniverseConfig{.bodies = bodies, .resources = resources});
    const auto origin = initial.origin_id(seed.parent_name);
    const orbit::UniversalPropagator propagator(
        initial.body(seed.parent_name).gravitational_parameter(),
        {seed.epoch_sec, seed.state, origin}
    );
    for (const int time : {-300, -200, -100, 0, 100, 200, 300, 400, 500, 3500}) {
      world::Universe universe(world::UniverseConfig{.bodies = bodies, .resources = resources});
      auto craft = save.crafts.front();
      craft.orbit = craft::CraftOrbitState{seed.parent_name, propagator.state_at(time), 0};
      const auto id = universe.add_craft(std::move(craft), save.part_types);
      (void)universe.step(world::StepRequest::service);
      view::camera::State camera{id};
      auto frame = view::build_flight(camera, {universe, id, visuals, nullptr, capture_extent});
      frame.hud = {};
      frame.resource_table.reset();
      frame.sprites.clear();
      frame.lights.clear();
      frame.post_process.tonemapping = false;
      frame.post_process.antialiasing = false;
      frame.post_process.vignette_intensity = 0;
      renderer.prepare_scene(view::collect_materials(universe));
      const auto with_atmosphere = renderer.readback_frame(frame);
      const auto planet = std::ranges::find(frame.planets, "Hamswell", &view::PlanetDraw::name);
      if (planet == frame.planets.end()) throw std::runtime_error("missing Hamswell");
      planet->sun_intensity = 0;
      const auto attenuation_only = renderer.readback_frame(frame);
      std::erase_if(frame.planets, [](const auto &body) { return body.name == "Hamswell"; });
      const auto without_atmosphere = renderer.readback_frame(frame);
      std::size_t darkened = 0;
      int max_drop = 0;
      int max_attenuation_drop = 0;
      std::size_t attenuated = 0;
      for (std::size_t i = 0; i < with_atmosphere.size(); i += 4) {
        const int drop = int(without_atmosphere[i]) - int(with_atmosphere[i]);
        if (drop > 5) ++darkened;
        max_drop = std::max(max_drop, drop);
        const int attenuation_drop = int(without_atmosphere[i]) - int(attenuation_only[i]);
        if (attenuation_drop > 5) ++attenuated;
        max_attenuation_drop = std::max(max_attenuation_drop, attenuation_drop);
      }
      const auto state = universe.sample_live_craft(id)->state;
      std::cout << "t " << time << " position " << state.position.x << ", " << state.position.y
                << "; pixels darkened " << darkened << "; max drop " << max_drop
                << "; attenuation only " << attenuated << "; max drop " << max_attenuation_drop
                << '\n';
      if (time == 0 || time == 100 || time == 200 || time == 3500) {
        write_capture(output / ("blackout-" + std::to_string(time) + "-with.png"), with_atmosphere);
        write_capture(
            output / ("blackout-" + std::to_string(time) + "-without.png"), without_atmosphere
        );
        write_capture(
            output / ("blackout-" + std::to_string(time) + "-attenuation.png"), attenuation_only
        );
      }
    }
    return;
  }

  if (mode == Capture::scattering) {
    // Black out surface radiance while keeping the opaque disc and its atmospheric shadow.
    for (auto &visual : visuals) {
      visual.albedo_gain = 0.0f;
      visual.surface_material.properties.erase("_SpecularTex");
      visual.surface_material.properties.erase("_LightTex");
    }
  }
  if (mode != Capture::flight) {
    capture_atmosphere(
        renderer,
        world::Universe(world::UniverseConfig{.bodies = bodies, .resources = resources}),
        visuals,
        output,
        mode,
        map_body
    );
    if (mode == Capture::mask) check_live_trajectory(renderer, resolver, output);
    return;
  }

  const auto save = config::load_save(resolver, app::scene_save_path());
  if (save.crafts.empty()) throw std::runtime_error("orbital save has no craft");

  for (const char *destination : destinations) {
    world::Universe universe(world::UniverseConfig{.bodies = bodies, .resources = resources});
    const double ut = universe.ut_sec();
    const auto &primary = universe.body(destination);
    const auto to_sun = -universe.body_state(destination, ut).position;
    const Vec2d radial = to_sun.rotate(1.0) / to_sun.length();
    const double radius = 1.1 * primary.config().radius_meters;
    const Vec2d position = radial * radius;
    const double speed = std::sqrt(primary.gravitational_parameter() / radius);
    const Vec2d craft_to_sun = to_sun - position;
    // Keep the screen attitude and the local Sun angle fixed between destinations.
    const double attitude = std::atan2(craft_to_sun.y, craft_to_sun.x) - 0.35;
    auto configuration = save.crafts.front();
    configuration.orbit =
        craft::CraftOrbitState{destination, {position, radial.perpendicular() * speed}, ut};
    configuration.initial_attitude = {attitude, 0.0};
    const auto id = universe.add_craft(std::move(configuration), save.part_types);
    (void)universe.step(flop::world::StepRequest::service);

    view::FlightViewState flight;
    auto &camera = flight.camera;
    camera = view::camera::State{id};
    camera.orientation_rad = attitude;
    flight.post_process.solar_exposure_stops =
        flight.solar_exposure.update(camera.offset_to_sun(universe), universe.ut_sec());
    auto frame = flop::view::build_flight(camera, {universe, id, visuals, nullptr, capture_extent});
    frame.post_process = flight.post_process;
    if (frame.sprites.empty() || frame.sprites.front().sun.color[0] <= 0.0f)
      throw std::runtime_error(std::string(destination) + ": missing sunlit craft");
    renderer.prepare_scene(flop::view::collect_materials(universe));
    const auto pixels = renderer.readback_frame(frame);
    const auto path = output / (std::string(destination) + ".png");
    write_capture(path, pixels);
    std::cout << destination << " UT " << ut << ", altitude "
              << (radius - primary.config().radius_meters) / 1000 << " km, solar exposure "
              << frame.post_process.solar_exposure_stops << " EV, sunlight "
              << frame.sprites.front().sun.color[0] << ", peak planetshine "
              << std::ranges::max(frame.sprites.front().planet_shine.color) << '\n';
  }
}

} // namespace

int main(int argc, char **argv) {
  Capture mode = Capture::flight;
  const std::string_view option = argc >= 4 ? argv[3] : "";
  if (option == "--coverage") mode = Capture::coverage;
  else if (option == "--depth") mode = Capture::depth;
  else if (option == "--blackout") mode = Capture::blackout;
  else if (option == "--atmosphere") mode = Capture::atmosphere;
  else if (option == "--scattering-only") mode = Capture::scattering;
  else if (option == "--atmosphere-benchmark") mode = Capture::benchmark;
  else if (option == "--atmosphere-sample-count") mode = Capture::sample_count;
  else if (option == "--atmosphere-zoom") mode = Capture::zoom;
  else if (option == "--atmosphere-background") mode = Capture::background;
  else if (option == "--map-mask") mode = Capture::mask;
  if (argc < 3 || argc > 5 || (argc > 3 && mode == Capture::flight)) {
    std::cerr
        << "usage: flop_orbit_lighting_capture <assets-directory> <output-directory> "
           "[--coverage|--depth|--blackout|--atmosphere|--scattering-only|--atmosphere-zoom|--"
           "atmosphere-benchmark|--"
           "atmosphere-sample-count|--atmosphere-background|--map-mask [body]]\n";
    return 2;
  }
  try {
    if (!SDL_Init(SDL_INIT_VIDEO)) throw std::runtime_error(SDL_GetError());
    const std::filesystem::path output(argv[2]);
    std::filesystem::create_directories(output);
    capture_orbits(config::AssetResolver(argv[1]), output, mode, argc == 5 ? argv[4] : "Hamswell");
    SDL_Quit();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "orbit lighting capture: " << error.what() << '\n';
    SDL_Quit();
    return 1;
  }
}
