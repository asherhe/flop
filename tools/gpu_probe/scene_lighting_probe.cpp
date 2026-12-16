#include <algorithm>
#include <filesystem>
#include <iostream>
#include <stdexcept>

#include <SDL3/SDL.h>

#include "flop/app/game_scene.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/flight_view.hpp"
#include "flop/world/command_router.hpp"

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "usage: flop_scene_lighting_probe <assets-directory>\n";
    return 2;
  }
  try {
    const flop::config::AssetResolver resolver{std::filesystem::path(argv[1])};
    auto scene = flop::app::load_game_scene(resolver);
    auto &world = *scene.universe;
    const auto id = scene.craft.front();
    const auto parts = world.craft(id).parts();
    const auto engine_part = std::ranges::find_if(parts, [](const auto &part) {
      return part.template get_plugin<flop::craft::plugin::EnginePlugin>() != nullptr;
    });
    if (engine_part == parts.end()) throw std::runtime_error("engine missing");
    if (!SDL_Init(SDL_INIT_VIDEO)) throw std::runtime_error(SDL_GetError());
    auto *window = SDL_CreateWindow("scene lighting probe", 16, 16, SDL_WINDOW_HIDDEN);
    if (!window) throw std::runtime_error(SDL_GetError());
    {
      flop::render::Renderer renderer(window, resolver, flop::render::shader::embedded_manifest());
      renderer.prepare_scene(flop::view::collect_materials(world));
      flop::view::CameraState camera{id};
      const flop::view::FlightBuildInputs context{world, id, scene.body_visuals, nullptr, {1, 1}};
      const auto sample = [&] {
        camera.position_meters = {};
        auto frame = flop::view::build_flight(camera, context);
        const auto engine = std::ranges::find_if(frame.sprites, [&](const auto &sprite) {
          return sprite.part == engine_part->part_id();
        });
        if (engine == frame.sprites.end()) throw std::runtime_error("engine sprite missing");
        camera.position_meters = engine->camera_relative_meters;
        frame = flop::view::build_flight(camera, context);
        // isolate local lights while retaining the shipped geometry and materials
        for (auto &sprite : frame.sprites) {
          sprite.sun.color = {};
          sprite.planet_shine = {};
        }
        return renderer.readback_pixel(frame);
      };
      const auto idle = sample();
      const auto session = world.open_control(id);
      if (!session) throw std::runtime_error("The engine craft could not be controlled");
      world.control(*session)->submit(flop::world::SetThrottle{1.0});
      if (world.step().blocked) throw std::runtime_error("The engine craft step blocked");
      const auto burning = sample();
      if (burning[0] <= idle[0] + 3 && burning[1] <= idle[1] + 3)
        throw std::runtime_error("engine thrust did not illuminate the shipped engine sprite");
      world.control(*session)->submit(flop::world::SetThrottle{0.0});
      if (world.step().blocked) throw std::runtime_error("The engine craft step blocked");
      const auto stopped = sample();
      if (stopped[0] > idle[0] + 3 || stopped[1] > idle[1] + 3 || stopped[2] > idle[2] + 3)
        throw std::runtime_error("engine light persisted after throttle closed");
      std::cout << "shipped scene idle: " << int(idle[0]) << ", " << int(idle[1]) << ", "
                << int(idle[2]) << "; burning: " << int(burning[0]) << ", " << int(burning[1])
                << ", " << int(burning[2]) << "; stopped: " << int(stopped[0]) << ", "
                << int(stopped[1]) << ", " << int(stopped[2]) << '\n';
    }
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "scene lighting probe: " << error.what() << '\n';
    SDL_Quit();
    return 1;
  }
}
