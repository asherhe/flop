#include <algorithm>
#include <filesystem>
#include <memory>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/view/particles.hpp"
#include "flop/world/control_manager.hpp"

TEST_CASE("particles reuse capacity and compensate for focus motion") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {1, 1};
  config->rate_per_sec = {10, 10};
  config->start_size_meters = {1, 1};
  config->start_speed_m_per_s = {0, 0};
  flop::view::ParticleSystem particles(1);
  flop::view::ParticleEmitter emitter{{0, 0}, {4, 0}, 0, 1, config};
  particles.emit(emitter, 0.25);
  REQUIRE(particles.particles().size() == 2);
  flop::view::ParticleSystem repeat(1);
  flop::view::ParticleEmitter same_emitter{{0, 0}, {4, 0}, 0, 1, config};
  repeat.emit(same_emitter, 0.25);
  const double angle = particles.particles()[0].angle_rad;
  CHECK(angle >= 0);
  CHECK(angle < 2.0 * std::numbers::pi);
  CHECK(repeat.particles()[0].angle_rad == angle);
  CHECK(emitter.remainder == Catch::Approx(0.5));
  particles.advance(0.5, {1, 0});
  CHECK(particles.particles()[0].angle_rad == angle);
  CHECK(particles.particles()[0].position_meters.x == Catch::Approx(1));
  particles.emit(emitter, 0.05);
  CHECK(particles.particles().size() == 3);
  particles.advance(1, {});
  CHECK(particles.particles().empty());
  config->rate_per_sec = {100000, 100000};
  particles.emit(emitter, 1);
  CHECK(particles.particles().size() == flop::view::ParticleSystem::capacity);
  particles.clear();
  CHECK(particles.particles().empty());
}

TEST_CASE("line emitter emits along its rotated local positive y axis") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {1, 1};
  config->rate_per_sec = {1, 1};
  config->start_speed_m_per_s = {4, 4};
  flop::view::ParticleSystem particles(1);
  flop::view::ParticleEmitter emitter{{}, {}, std::numbers::pi / 2, 1, config};
  particles.emit(emitter, 1);
  REQUIRE(particles.particles().size() == 1);
  CHECK(particles.particles()[0].velocity_m_per_s.x == Catch::Approx(-4));
  CHECK(particles.particles()[0].velocity_m_per_s.y == Catch::Approx(0).margin(1e-12));
}

TEST_CASE("particles born within a tick are aged and distributed along the plume") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {1, 1};
  config->rate_per_sec = {1000, 1000};
  config->start_speed_m_per_s = {10, 10};
  flop::view::ParticleSystem particles(7);
  flop::view::ParticleEmitter emitter{{0, 0}, {25, 0}, 0, 1, config};
  particles.emit(emitter, 0.02);
  REQUIRE(particles.particles().size() == 20);
  double first_age = particles.particles().front().age_sec;
  bool varied = false;
  for (const auto &particle : particles.particles()) {
    CHECK(particle.age_sec >= 0);
    CHECK(particle.age_sec < 0.02);
    CHECK(particle.position_meters.x == 0);
    CHECK(particle.position_meters.y == Catch::Approx(10 * particle.age_sec));
    CHECK(particle.velocity_m_per_s.x == 25);
    varied = varied || particle.age_sec != first_age;
  }
  CHECK(varied);
  particles.advance(0.02, {});
  for (const auto &particle : particles.particles()) {
    CHECK(particle.age_sec >= 0.02);
    CHECK(particle.position_meters.y == Catch::Approx(10 * particle.age_sec));
  }
}

TEST_CASE("particle births that expire during a large tick are discarded") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {0.1, 0.1};
  config->rate_per_sec = {100, 100};
  flop::view::ParticleSystem particles(5);
  flop::view::ParticleEmitter emitter{{}, {}, 0, 1, config};
  particles.emit(emitter, 1);
  REQUIRE_FALSE(particles.particles().empty());
  CHECK(particles.particles().size() < 100);
  for (const auto &particle : particles.particles())
    CHECK(particle.age_sec < particle.lifetime_sec);
}

TEST_CASE("shipped engine emits particles on world steps and focus changes clear them") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const flop::view::Focus focus = id;
  const auto *plugin =
      world.craft(id).part("TestingEngine_3").get_plugin<flop::craft::plugin::ParticlePlugin>();
  REQUIRE(plugin);
  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  (void)world.controls().apply_commands();
  flop::view::ParticleScene particles;
  particles.begin_step(world, focus);
  world.tick(0.02);
  particles.end_step(world, focus, 0.02);
  REQUIRE_FALSE(particles.system().particles().empty());
  const auto count = particles.system().particles().size();
  flop::view::CameraState camera{focus};
  const auto frame = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(frame.particles.size() == count);
  for (const auto &draw : frame.particles)
    CHECK(draw.config == plugin->emitter_config());
  REQUIRE(frame.particles[0].config);
  CHECK(frame.particles[0].config->material.material_id == "material:particle");
  CHECK(frame.particles[0].size_pixels > 0);
  CHECK(frame.particles[0].color[3] > 0);
  CHECK(frame.particles[0].angle_rad == Catch::Approx(particles.system().particles()[0].angle_rad));
  camera.orientation_rad = std::numbers::pi / 2;
  const auto turned = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(turned.particles.size() == count);
  const auto &original = frame.particles.front();
  const auto &rotated = turned.particles.front();
  const double center_x = frame.viewport.width * 0.5;
  const double center_y = frame.viewport.height * 0.5;
  CHECK(rotated.angle_rad == Catch::Approx(original.angle_rad - camera.orientation_rad));
  CHECK(rotated.center_pixels.x == Catch::Approx(center_x + center_y - original.center_pixels.y));
  CHECK(rotated.center_pixels.y == Catch::Approx(center_y + original.center_pixels.x - center_x));

  const auto root = world.frame_id("Sun");
  const auto focus_before = world.sample_live_craft(id, root);
  REQUIRE(focus_before);
  const auto first_particle = particles.system().particles().front();
  constexpr double dt_sec = 0.02;
  world.controls().submit(flop::world::ControlManager::SetThrottle{0});
  particles.begin_step(world, focus);
  world.tick(dt_sec);
  particles.end_step(world, focus, dt_sec);
  REQUIRE(particles.system().particles().size() == count);
  const auto focus_after = world.sample_live_craft(id, root);
  REQUIRE(focus_after);
  const auto &advanced = particles.system().particles().front();
  const auto focus_displacement = focus_after->state.position - focus_before->state.position;
  CHECK(advanced.velocity_m_per_s == first_particle.velocity_m_per_s);
  CHECK(advanced.position_meters.approx(
      first_particle.position_meters + first_particle.velocity_m_per_s * dt_sec - focus_displacement
  ));

  particles.set_focus(std::string("Sun"));
  CHECK(particles.system().particles().empty());
}

TEST_CASE("shipped engine light uses world time and remains stable between ticks") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const auto *light =
      world.craft(id).part("TestingEngine_3").get_plugin<flop::craft::plugin::LightPlugin>();
  REQUIRE(light);
  CHECK(light->strength() == 0.0);
  flop::view::CameraState camera{id};
  const auto before = camera.build_frame({world, scene.body_visuals});
  const auto dormant = std::ranges::find_if(before.lights, [](const auto &item) {
    return item.part.value() == "TestingEngine_3";
  });
  REQUIRE(dormant != before.lights.end());
  CHECK(dormant->color[0] == 0.0f);
  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  (void)world.controls().apply_commands();
  world.tick(0.02);
  const auto first = light->strength();
  CHECK(first > 0.0);
  const auto frame = camera.build_frame({world, scene.body_visuals});
  const auto drawn = std::ranges::find_if(frame.lights, [](const auto &item) {
    return item.part.value() == "TestingEngine_3";
  });
  REQUIRE(drawn != frame.lights.end());
  CHECK(drawn->color[0] == Catch::Approx(3.83 * first).epsilon(1e-5));
  CHECK(light->strength() == first);
  world.tick(0.2);
  const auto second = light->strength();
  CHECK(second != Catch::Approx(first));
  world.tick(0.02);
  CHECK(light->strength() != Catch::Approx(second));
}
