#include <algorithm>
#include <memory>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/app/game_scene.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/world/command_router.hpp"
#include "flop/world/control_session.hpp"
#include "flop/world/particles.hpp"

#include "support/orbital_scene.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniverseTickAccess;

TEST_CASE("particles born within a tick are aged and distributed along the plume") {
  auto config = std::make_shared<flop::craft::plugin::ParticleConfig>();
  config->lifetime_sec = {0.1, 0.1};
  config->rate_per_sec = {1000, 1000};
  config->start_speed_m_per_s = {10, 10};
  flop::world::ParticleSystem particles(7);
  flop::world::ParticleEmitter emitter{{0, 0}, {25, 0}, 0, 1, config};
  particles.emit(emitter, 0.02);
  REQUIRE_FALSE(particles.particles().empty());
  const auto first_age = particles.particles().front().age_sec;
  bool varied = false;
  for (const auto &particle : particles.particles()) {
    CHECK(particle.age_sec >= 0);
    CHECK(particle.age_sec < particle.lifetime_sec);
    CHECK(particle.position_meters.y == Catch::Approx(particle.velocity_m_per_s.y * particle.age_sec));
    varied |= particle.age_sec != first_age;
  }
  CHECK(varied);
  particles.advance_with(0);
  CHECK(particles.particles().front().age_sec == first_age);
  particles.advance_with(0.02);
  CHECK(particles.particles().front().age_sec == Catch::Approx(first_age + 0.02));
  particles.advance_with(1);
  CHECK(particles.particles().empty());
  particles.emit(emitter, 1);
  REQUIRE_FALSE(particles.particles().empty());
  for (const auto &particle : particles.particles())
    CHECK(particle.age_sec < particle.lifetime_sec);
  particles.advance_with(0.1);
  CHECK(particles.particles().empty());
}

TEST_CASE("Engine emits both the core and the trail") {
  auto scene = flop::test::orbital_scene();
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  static_cast<flop::world::CraftAccess &>(world).mutable_craft(id)->control().set_throttle(1.0);
  REQUIRE_FALSE(UniverseTickAccess::tick(world, 0.02).blocked);
  const auto &craft = world.craft(id);
  const auto *engine = craft.part("engine").get_plugin<flop::craft::plugin::EnginePlugin>();
  REQUIRE(engine);
  const auto nozzle = engine->nozzle_frame();
  REQUIRE(nozzle.lock());
  const auto nozzle_frame = nozzle.lock()->snapshot();
  CHECK(nozzle_frame.origin.epoch == world.ut_sec());
  const auto batches = world.particles().batches();
  REQUIRE(batches.size() == 2);
  for (const auto &batch : batches) {
    REQUIRE_FALSE(batch.particles->particles().empty());
    CHECK(batch.frame.origin.epoch == world.ut_sec());
  }
  CHECK(batches.front().frame.origin == nozzle_frame.origin);
  CHECK(batches.front().frame.origin_offset_meters == nozzle_frame.origin_offset_meters);
  const auto first_age = batches.front().particles->particles().front().age_sec;
  flop::view::camera::State camera{id};
  const auto first = flop::view::build_flight(camera, {world, id, scene.body_visuals, &world.particles()});
  const auto second = flop::view::build_flight(camera, {world, id, scene.body_visuals, &world.particles()});
  CHECK(first.particles.size() == world.particles().particle_count());
  CHECK(second.particles.size() == first.particles.size());
  CHECK(batches.front().particles->particles().front().age_sec == first_age);
  CHECK(engine->nozzle_frame() == nozzle);
  CHECK(world.ut_sec() == nozzle_frame.origin.epoch);
}
