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
#include "flop/world/control_manager.hpp"
#include "flop/world/particles.hpp"

namespace {
void disable_trail(const flop::craft::plugin::ParticlePlugin &core) {
  auto *engine = core.part().get_plugin<flop::craft::plugin::EnginePlugin>();
  if (!engine || engine->config().particle_emitters.size() < 2) return;
  auto *trail =
      core.part().find_plugin(flop::craft::PluginId{engine->config().particle_emitters[1]});
  if (trail) trail->set_enabled(false);
}
} // namespace

TEST_CASE("particles reuse capacity and advance with a frame correction") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {1, 1};
  config->rate_per_sec = {10, 10};
  config->start_size_meters = {1, 1};
  config->start_speed_m_per_s = {0, 0};
  flop::world::ParticleSystem particles(1);
  flop::world::ParticleEmitter emitter{{0, 0}, {4, 0}, 0, 1, config};
  particles.emit(emitter, 0.25);
  REQUIRE(particles.particles().size() == 2);
  flop::world::ParticleSystem repeat(1);
  flop::world::ParticleEmitter same_emitter{{0, 0}, {4, 0}, 0, 1, config};
  repeat.emit(same_emitter, 0.25);
  const double angle = particles.particles()[0].angle_rad;
  CHECK(angle >= 0);
  CHECK(angle < 2.0 * std::numbers::pi);
  CHECK(repeat.particles()[0].angle_rad == angle);
  CHECK(emitter.remainder == Catch::Approx(0.5));
  particles.advance(0.5, {{-1, 0}, {2, 3}});
  CHECK(particles.particles()[0].angle_rad == angle);
  CHECK(particles.particles()[0].position_meters.x == Catch::Approx(1));
  CHECK(particles.particles()[0].velocity_m_per_s == flop::Vec2d{6, 3});
  particles.emit(emitter, 0.05);
  CHECK(particles.particles().size() == 3);
  particles.advance(1, {});
  CHECK(particles.particles().empty());
  config->rate_per_sec = {100000, 100000};
  particles.emit(emitter, 1);
  CHECK(particles.particles().size() == flop::world::ParticleSystem::capacity);
  particles.clear();
  CHECK(particles.particles().empty());
}

TEST_CASE("Exhaust core behavior advances nozzle-local particles and lifetime") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {2, 2};
  config->rate_per_sec = {10, 10};
  config->start_speed_m_per_s = {4, 4};
  flop::world::ParticleSystem particles(1);
  flop::world::ParticleEmitter emitter{{}, {}, 0, 1, config};
  particles.emit(emitter, 0.1);
  REQUIRE(particles.particles().size() == 1);
  const auto before = particles.particles().front();
  particles.advance_with(0);
  CHECK(particles.particles().front().age_sec == before.age_sec);
  particles.advance_with(0.5);
  REQUIRE(particles.particles().size() == 1);
  const auto &after = particles.particles().front();
  CHECK(after.position_meters.approx(before.position_meters + before.velocity_m_per_s * 0.5));
  CHECK(after.velocity_m_per_s == before.velocity_m_per_s);
  CHECK(after.age_sec == Catch::Approx(before.age_sec + 0.5));
  particles.advance_with(2);
  CHECK(particles.particles().empty());
}

TEST_CASE("Exhaust trail advances linearly and transforms the endpoint rebase") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const auto initial = world.sample_live_craft(id).value();
  flop::world::ComovingFrame frame(
      {initial.ut_sec, initial.state, initial.output_frame_id}, {1e-12, 1e-12}
  );
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {10, 10};
  config->rate_per_sec = {10, 10};
  config->spin_rad_per_s = {2, 2};
  flop::world::ParticleSystem particles(1, std::make_unique<flop::world::LinearQuadBehaviour>());
  flop::world::ParticleEmitter emitter{{3, 4}, {2, 1}, 0, 1, config};
  particles.emit(emitter, 0.1);
  REQUIRE(particles.particles().size() == 1);
  const auto before = particles.particles().front();

  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  constexpr double dt = 0.5;
  REQUIRE_FALSE(world.tick(dt).blocked);
  const auto sample = world.sample_live_craft(id).value();
  const auto update = frame.advance(
      world.reference_frames(), {sample.ut_sec, sample.state, sample.output_frame_id}
  );
  REQUIRE(update);
  const auto step = frame.last_step();
  REQUIRE(step);
  flop::orbit::StateVectors expected{
      before.position_meters + before.velocity_m_per_s * dt, before.velocity_m_per_s
  };
  double expected_angle = before.angle_rad + before.angular_velocity_rad_per_s * dt;
  const auto rebase = step->rebase();
  REQUIRE(rebase);
  expected = rebase->transform_motion(expected);
  expected_angle = rebase->transform_pose({{}, expected_angle}).angle_rad;
  particles.advance_with(dt, step.get());
  REQUIRE(particles.particles().size() == 1);
  const auto &after = particles.particles().front();
  CHECK(after.position_meters.approx(expected.position, 1e-10, 1e-10));
  CHECK(after.velocity_m_per_s.approx(expected.velocity, 1e-10, 1e-10));
  CHECK(after.angle_rad == Catch::Approx(expected_angle));
  CHECK(after.angular_velocity_rad_per_s == Catch::Approx(before.angular_velocity_rad_per_s));
  CHECK(after.age_sec == Catch::Approx(before.age_sec + dt));
}

TEST_CASE("Removing one emitter's particles preserves other emitters") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {10, 10};
  config->rate_per_sec = {10, 10};
  flop::world::ParticleSystem particles(1);
  flop::world::ParticleEmitter emitter{{}, {}, 0, 1, config};
  particles.emit(emitter, 0.2, 0);
  particles.emit(emitter, 0.2, 1);
  REQUIRE(particles.particles().size() == 4);
  particles.remove_emitter_particles(0);
  REQUIRE(particles.particles().size() == 2);
  for (const auto &particle : particles.particles())
    CHECK(particle.emitter_index == 1);
}

TEST_CASE("Particle emission respects a shared capacity budget") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {10, 10};
  config->rate_per_sec = {100, 100};
  flop::world::ParticleSystem particles(1);
  flop::world::ParticleEmitter emitter{{}, {}, 0, 1, config};
  particles.emit(emitter, 0.1, 0, 3);
  REQUIRE(particles.particles().size() == 3);
  particles.emit(emitter, 0.1, 0, 2);
  CHECK(particles.particles().size() == 3);
  particles.emit(emitter, 0.1, 0, 5);
  CHECK(particles.particles().size() == 5);
}

TEST_CASE("line emitter emits along its rotated local positive y axis") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {1, 1};
  config->rate_per_sec = {1, 1};
  config->start_speed_m_per_s = {4, 4};
  flop::world::ParticleSystem particles(1);
  flop::world::ParticleEmitter emitter{{}, {}, std::numbers::pi / 2, 1, config};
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
  flop::world::ParticleSystem particles(7);
  flop::world::ParticleEmitter emitter{{0, 0}, {25, 0}, 0, 1, config};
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
  flop::world::ParticleSystem particles(5);
  flop::world::ParticleEmitter emitter{{}, {}, 0, 1, config};
  particles.emit(emitter, 1);
  REQUIRE_FALSE(particles.particles().empty());
  CHECK(particles.particles().size() < 100);
  for (const auto &particle : particles.particles())
    CHECK(particle.age_sec < particle.lifetime_sec);
}

TEST_CASE("Shipped engine emits both the core and the trail") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  REQUIRE_FALSE(world.tick(0.02).blocked);
  const auto batches = world.particles().batches();
  REQUIRE(batches.size() == 2);
  CHECK_FALSE(batches[0].particles->particles().empty());
  CHECK_FALSE(batches[1].particles->particles().empty());
  CHECK(
      batches[0].particles->particles().front().config->behaviour ==
      flop::craft::plugin::ParticleBehaviourKind::linear_quad
  );
  CHECK(
      batches[1].particles->particles().front().config->behaviour ==
      flop::craft::plugin::ParticleBehaviourKind::linear_quad
  );
  flop::view::CameraState camera{id};
  const auto draw = camera.build_frame({world, scene.body_visuals, &world.particles()});
  CHECK(draw.particles.size() == world.particles().particle_count());
}

TEST_CASE("Shipped engine plumes remain attached through motion and camera changes") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const flop::view::Focus focus = id;
  const auto *plugin = world.craft(id)
                           .part("TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca")
                           .get_plugin<flop::craft::plugin::ParticlePlugin>();
  REQUIRE(plugin);
  disable_trail(*plugin);
  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  (void)world.controls().apply_commands();
  flop::world::ParticleManager particles;
  const auto sample_attached = [&] {
    const auto sample = world.sample_live_craft(id).value();
    return flop::orbit::OrbitState{sample.ut_sec, sample.state, sample.output_frame_id};
  };
  const auto &frames = world.reference_frames();
  constexpr double dt_sec = 0.02;
  const auto advance_plume = [&] {
    REQUIRE_FALSE(world.tick(dt_sec).blocked);
    particles.step(world, dt_sec);
  };

  advance_plume();
  REQUIRE_FALSE(world.particles().batches().front().particles->particles().empty());
  const auto &live_craft = world.craft(id);
  const auto &engine_part = plugin->part();
  const auto *engine = engine_part.get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto nozzle_handle = engine->nozzle_frame();
  REQUIRE(nozzle_handle.lock());
  CHECK(nozzle_handle.lock()->snapshot().origin.epoch == world.ut_sec());
  CHECK(engine->nozzle_pose().position_meters == flop::Vec2d{0, -0.75});
  CHECK(engine->nozzle_pose().angle_rad == Catch::Approx(std::numbers::pi));
  const auto emitter_frame = world.particles().batches().front().frame;
  const auto center = sample_attached();
  const auto mass = live_craft.mass_properties();
  const auto spin =
      mass.moment_of_inertia_kg_m2 > 0
          ? live_craft.newtonian().angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
          : 0;
  const flop::world::CoordFrameSnapshot craft_frame{
      center, live_craft.newtonian().angle_rad(), spin
  };
  const flop::world::FixedFrame part_mount{
      {engine_part.position_meters - mass.center_of_mass_meters, engine_part.angle_rad}
  };
  const auto expected_nozzle =
      flop::world::FixedFrame{engine->nozzle_pose()}.snapshot(part_mount.snapshot(craft_frame));
  CHECK(emitter_frame.origin_offset_meters.approx(expected_nozzle.origin_offset_meters));
  CHECK(emitter_frame.orientation_rad == Catch::Approx(expected_nozzle.orientation_rad));
  const auto universe_age =
      world.particles().batches().front().particles->particles().front().age_sec;
  REQUIRE_FALSE(world.tick(0).blocked);
  CHECK(world.particles().batches().front().particles->particles().front().age_sec == universe_age);
  REQUIRE_FALSE(particles.batches().front().particles->particles().empty());
  const auto count = particles.batches().front().particles->particles().size();
  flop::view::CameraState camera{focus};
  const auto world_draw = camera.build_frame({world, scene.body_visuals, &world.particles()});
  CHECK(
      world_draw.particles.size() ==
      world.particles().batches().front().particles->particles().size()
  );
  REQUIRE_FALSE(world_draw.particles.empty());
  const auto frame = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(frame.particles.size() == count);
  for (const auto &draw : frame.particles)
    CHECK(draw.config == plugin->emitter_config());
  REQUIRE(frame.particles[0].config);
  CHECK(frame.particles[0].config->material.material_id == "material:particle");
  CHECK(frame.particles[0].size_pixels > 0);
  CHECK(frame.particles[0].color[3] > 0);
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

  const auto first = particles.batches().front().particles->particles().front();
  advance_plume();
  CHECK(engine->nozzle_frame() == nozzle_handle);
  REQUIRE(nozzle_handle.lock());
  CHECK(nozzle_handle.lock()->snapshot().origin.epoch == world.ut_sec());
  REQUIRE(particles.batches().front().particles->particles().size() > count);
  const auto &advanced = particles.batches().front().particles->particles().front();
  CHECK(advanced.age_sec == Catch::Approx(first.age_sec + dt_sec));
  CHECK(advanced.position_meters.approx(
      first.position_meters + first.velocity_m_per_s * dt_sec, 0, 1e-8
  ));
  CHECK(advanced.velocity_m_per_s == first.velocity_m_per_s);

  const double age_before_focus = advanced.age_sec;
  camera.orientation_rad = 0;
  const auto before_focus = camera.build_frame({world, scene.body_visuals, &particles});
  const auto attached = sample_attached();
  camera.focus_on(frames.frame(attached.frame_id).name);
  // keep the camera in the same physical place while switching anchors at fixed UT.
  camera.position_meters = attached.state.position;
  const auto body_focus = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(body_focus.particles.size() == before_focus.particles.size());
  CHECK(
      body_focus.particles[0].center_pixels.x ==
      Catch::Approx(before_focus.particles[0].center_pixels.x).margin(1e-4)
  );
  CHECK(
      body_focus.particles[0].center_pixels.y ==
      Catch::Approx(before_focus.particles[0].center_pixels.y).margin(1e-4)
  );
  CHECK(particles.batches().front().particles->particles().front().age_sec == age_before_focus);

  // Existing plume samples rotate with the nozzle even after emission stops.
  camera.focus_on(id);
  camera.position_meters = {};
  const auto before_turn = camera.build_frame({world, scene.body_visuals, &particles});
  auto &craft = *world.crafts().begin();
  for (auto &part : craft.parts()) {
    for (auto &installed : part.installed_plugins()) {
      if (auto *emitter = dynamic_cast<flop::craft::plugin::ParticlePlugin *>(installed.get()))
        emitter->set_emission_strength(0.0);
    }
  }
  const double old_angle = craft.newtonian().angle_rad();
  craft.newtonian() = flop::craft::CraftNewtonian({old_angle + 0.5, 0});
  world.controls().submit(flop::world::ControlManager::SetThrottle{0.0});
  REQUIRE_FALSE(world.tick(1e-6).blocked);
  particles.step(world, 1e-6);
  const auto after_turn = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(after_turn.particles.size() == before_turn.particles.size());
  CHECK(
      after_turn.particles.front().angle_rad ==
      Catch::Approx(before_turn.particles.front().angle_rad + 0.5).margin(1e-5)
  );
  const double cx = before_turn.viewport.width * 0.5;
  const double cy = before_turn.viewport.height * 0.5;
  const double x = before_turn.particles.front().center_pixels.x - cx;
  const double y = before_turn.particles.front().center_pixels.y - cy;
  CHECK(
      after_turn.particles.front().center_pixels.x ==
      Catch::Approx(cx + x * std::cos(0.5) + y * std::sin(0.5)).margin(0.01)
  );
  CHECK(
      after_turn.particles.front().center_pixels.y ==
      Catch::Approx(cy - x * std::sin(0.5) + y * std::cos(0.5)).margin(0.01)
  );
}

TEST_CASE("shipped engine light uses world time and remains stable between ticks") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const auto *light = world.craft(id)
                          .part("TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca")
                          .get_plugin<flop::craft::plugin::LightPlugin>();
  REQUIRE(light);
  CHECK(light->strength() == 0.0);
  flop::view::CameraState camera{id};
  const auto before = camera.build_frame({world, scene.body_visuals});
  const auto dormant = std::ranges::find_if(before.lights, [](const auto &item) {
    return item.part.value() == "TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca";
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
    return item.part.value() == "TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca";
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

TEST_CASE("Comoving particle path remains ballistic through recenters and camera changes") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const flop::view::Focus focus = id;
  const auto *plugin = world.craft(id)
                           .part("TestingEngine-604eacf0-ee32-4af6-acb9-a75cbb67eaca")
                           .get_plugin<flop::craft::plugin::ParticlePlugin>();
  REQUIRE(plugin);
  disable_trail(*plugin);
  world.controls().submit(flop::world::ControlManager::SelectCraft{id});
  world.controls().submit(flop::world::ControlManager::SetThrottle{1.0});
  (void)world.controls().apply_commands();
  flop::world::ParticleManager particles(flop::world::ParticleMotion::comoving);
  const auto sample_attached = [&] {
    const auto sample = world.sample_live_craft(id).value();
    return flop::orbit::OrbitState{sample.ut_sec, sample.state, sample.output_frame_id};
  };
  const auto &frames = world.reference_frames();
  flop::world::ComovingFrame comoving(sample_attached(), {100, 1e-5});
  constexpr double dt_sec = 0.02;
  const auto advance_plume = [&] {
    REQUIRE_FALSE(world.tick(dt_sec).blocked);
    const auto step = comoving.advance(frames, sample_attached());
    REQUIRE(step);
    REQUIRE(step->rebase);
    particles.step(world, comoving, *step);
  };

  advance_plume();
  REQUIRE_FALSE(particles.batches().front().particles->particles().empty());
  const auto count = particles.batches().front().particles->particles().size();
  flop::view::CameraState camera{focus};
  const auto frame = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(frame.particles.size() == count);
  for (const auto &draw : frame.particles)
    CHECK(draw.config == plugin->emitter_config());
  REQUIRE(frame.particles[0].config);
  CHECK(frame.particles[0].config->material.material_id == "material:particle");
  CHECK(frame.particles[0].size_pixels > 0);
  CHECK(frame.particles[0].color[3] > 0);
  CHECK(
      frame.particles[0].angle_rad ==
      Catch::Approx(particles.batches().front().particles->particles()[0].angle_rad)
  );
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
  const auto first = particles.batches().front().particles->particles().front();
  const auto before =
      comoving.snapshot().from_local(frames, {first.position_meters, first.velocity_m_per_s}, root);
  advance_plume();
  REQUIRE(particles.batches().front().particles->particles().size() > count);
  const auto &advanced = particles.batches().front().particles->particles().front();
  const auto after = comoving.snapshot().from_local(
      frames, {advanced.position_meters, advanced.velocity_m_per_s}, root
  );
  CHECK(advanced.age_sec == Catch::Approx(first.age_sec + dt_sec));
  CHECK(after.state.velocity.approx(before.state.velocity, 0, 1e-8));
  CHECK(
      after.state.position.approx(before.state.position + before.state.velocity * dt_sec, 0, 3e-4)
  );

  const double age_before_focus = advanced.age_sec;
  camera.orientation_rad = 0;
  const auto before_focus = camera.build_frame({world, scene.body_visuals, &particles});
  const auto attached = sample_attached();
  camera.focus_on(frames.frame(attached.frame_id).name);
  // keep the camera in the same physical place while switching anchors at fixed UT.
  camera.position_meters = attached.state.position;
  const auto body_focus = camera.build_frame({world, scene.body_visuals, &particles});
  REQUIRE(body_focus.particles.size() == before_focus.particles.size());
  CHECK(
      body_focus.particles[0].center_pixels.x ==
      Catch::Approx(before_focus.particles[0].center_pixels.x).margin(1e-4)
  );
  CHECK(
      body_focus.particles[0].center_pixels.y ==
      Catch::Approx(before_focus.particles[0].center_pixels.y).margin(1e-4)
  );
  CHECK(particles.batches().front().particles->particles().front().age_sec == age_before_focus);
}

TEST_CASE("An engine nozzle frame remains identified until its owner is destroyed") {
  const flop::config::AssetResolver resolver(std::filesystem::path(FLOP_TEST_ASSET_ROOT));
  auto scene = flop::app::load_game_scene(resolver);
  const auto sample = scene.universe->sample_live_craft(scene.craft.front()).value();
  flop::world::CoordFrameHandle handle;
  {
    auto engine = std::make_unique<flop::craft::plugin::EnginePlugin>(
        flop::craft::plugin::EngineConfig{}, scene.universe->resources(), true
    );
    const flop::world::CoordFrameSnapshot part{
        {sample.ut_sec, sample.state, sample.output_frame_id}
    };
    CHECK_FALSE(engine->nozzle_frame().lock());
    engine->update_nozzle_frame(part);
    handle = engine->nozzle_frame();
    REQUIRE(handle.lock());
    auto next = part;
    next.origin.epoch += 1;
    engine->set_enabled(false);
    engine->update_nozzle_frame(next);
    CHECK(engine->nozzle_frame() == handle);
    CHECK(handle.lock()->snapshot().origin.epoch == next.origin.epoch);
  }
  CHECK_FALSE(handle.lock());
}

TEST_CASE("Linear quad spin is sampled at emission and advances over its lifetime") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {10, 10};
  config->rate_per_sec = {10, 10};
  config->spin_rad_per_s = {2, 2};
  flop::world::ParticleSystem system(1);
  flop::world::ParticleEmitter emitter{{}, {}, 0, 1, config};
  system.emit(emitter, 0.1);
  REQUIRE(system.particles().size() == 1);
  const auto before = system.particles().front();
  CHECK(before.angular_velocity_rad_per_s == Catch::Approx(2));
  system.advance_with(0.5);
  CHECK(system.particles().front().angle_rad == Catch::Approx(before.angle_rad + 1));
}
