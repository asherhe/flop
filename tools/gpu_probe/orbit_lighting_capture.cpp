#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <numbers>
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
#include "flop/render/renderer.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/frame.hpp"
#include "flop/view/lighting.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/view_state.hpp"

namespace {

using namespace flop;
constexpr view::Viewport capture_extent{1280, 720};
enum class Capture { flight, atmosphere, scattering, zoom, benchmark, sample_count, background };
constexpr std::array destinations{"Pyrov", "Hamswell", "Gus", "Discus"};

void write_capture(const std::filesystem::path &path, const std::vector<std::uint8_t> &pixels) {
  constexpr int channels = 4;
  if (pixels.size() != std::size_t(capture_extent.width) * capture_extent.height * channels)
    throw std::runtime_error("incomplete screenshot buffer");
  if (!stbi_write_png(
          path.string().c_str(),
          capture_extent.width,
          capture_extent.height,
          channels,
          pixels.data(),
          capture_extent.width * channels
      ))
    throw std::runtime_error("could not write " + path.string());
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
  camera = view::CameraState{name};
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
    camera.position_meters =
        close ? Vec2d{-radius, 0}.rotate(camera.orientation_rad - 0.5) : Vec2d{};
    const auto map = view::build_map_frame(universe, camera, capture_extent);
    const auto body = std::ranges::find(map.draw.bodies, name, &view::MapDiscDraw::name);
    if (body == map.draw.bodies.end()) throw std::runtime_error("missing map body");
    view::MapDrawData isolated{};
    isolated.viewport = capture_extent;
    isolated.bodies.push_back(*body);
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
        renderer, world::Universe(bodies, resources), visuals, output, mode, map_body
    );
    return;
  }

  const auto save = config::load_save(resolver, app::scene_save_path());
  if (save.crafts.empty()) throw std::runtime_error("orbital save has no craft");

  for (const char *destination : destinations) {
    world::Universe universe(bodies, resources);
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
    universe.controls().submit(world::ControlManager::SelectCraft{id});
    universe.tick(0.0);

    view::FlightViewState flight;
    auto &camera = flight.camera;
    camera = view::CameraState{id};
    camera.orientation_rad = attitude;
    flight.post_process.solar_exposure_stops =
        flight.solar_exposure.update(camera.offset_to_sun(universe), universe.ut_sec());
    auto frame = camera.build_frame({universe, visuals, nullptr, capture_extent});
    frame.post_process = flight.post_process;
    if (frame.sprites.empty() || frame.sprites.front().sun.color[0] <= 0.0f)
      throw std::runtime_error(std::string(destination) + ": missing sunlit craft");
    renderer.prepare_scene(universe);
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
  if (option == "--atmosphere") mode = Capture::atmosphere;
  else if (option == "--scattering-only") mode = Capture::scattering;
  else if (option == "--atmosphere-benchmark") mode = Capture::benchmark;
  else if (option == "--atmosphere-sample-count") mode = Capture::sample_count;
  else if (option == "--atmosphere-zoom") mode = Capture::zoom;
  else if (option == "--atmosphere-background") mode = Capture::background;
  if (argc < 3 || argc > 5 || (argc > 3 && mode == Capture::flight)) {
    std::cerr << "usage: flop_orbit_lighting_capture <assets-directory> <output-directory> "
                 "[--atmosphere|--scattering-only|--atmosphere-zoom|--atmosphere-benchmark|--"
                 "atmosphere-sample-count|--atmosphere-background [body]]\n";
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
