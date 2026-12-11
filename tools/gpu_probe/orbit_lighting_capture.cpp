#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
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

namespace {

using namespace flop;
constexpr view::Viewport capture_extent{1280, 720};
constexpr std::array destinations{"Pyrov", "Hamswell", "Gus", "Discus"};

void capture_orbits(const config::AssetResolver &resolver, const std::filesystem::path &output) {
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
  const auto save = config::load_save(resolver, app::scene_save_path());
  if (save.crafts.empty()) throw std::runtime_error("orbital save has no craft");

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

    view::CameraState camera{id};
    camera.orientation_rad = attitude;
    view::SolarExposure exposure;
    auto frame = camera.build_frame({universe, visuals, nullptr, capture_extent});
    frame.post_process.solar_exposure_stops =
        exposure.update(camera.offset_to_sun(universe), universe.ut_sec());
    if (frame.sprites.empty() || frame.sprites.front().sun.color[0] <= 0.0f)
      throw std::runtime_error(std::string(destination) + ": missing sunlit craft");
    renderer.prepare_scene(universe);
    const auto pixels = renderer.readback_frame(frame);
    const auto path = output / (std::string(destination) + ".png");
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
    std::cout << destination << " UT " << ut << ", altitude "
              << (radius - primary.config().radius_meters) / 1000 << " km, solar exposure "
              << frame.post_process.solar_exposure_stops << " EV, sunlight "
              << frame.sprites.front().sun.color[0] << ", peak planetshine "
              << std::ranges::max(frame.sprites.front().planet_shine.color) << '\n';
  }
}

} // namespace

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "usage: flop_orbit_lighting_capture <assets-directory> <output-directory>\n";
    return 2;
  }
  try {
    if (!SDL_Init(SDL_INIT_VIDEO)) throw std::runtime_error(SDL_GetError());
    const std::filesystem::path output(argv[2]);
    std::filesystem::create_directories(output);
    capture_orbits(config::AssetResolver(argv[1]), output);
    SDL_Quit();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "orbit lighting capture: " << error.what() << '\n';
    SDL_Quit();
    return 1;
  }
}
