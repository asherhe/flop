#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/ref_frame.hpp"
#include "flop/world/comoving_frame.hpp"

using flop::Vec2d;
using flop::orbit::OrbitState;
using flop::orbit::RefFrameManager;
using flop::orbit::StateVectors;
using flop::orbit::UniversalPropagator;
using flop::world::ComovingFrame;

TEST_CASE("The comoving frame follows gravity and returns the local gravity difference") {
  constexpr double mu = 1e12;
  const RefFrameManager frames({{"Root", mu, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const OrbitState seed{0, {{10000, 0}, {0, 10000}}, root};
  const UniversalPropagator orbit(mu, seed);
  ComovingFrame frame(seed, {1, 1});

  CHECK(frame.local_gravity_at(frames, {}) == Vec2d{});
  CHECK(frame.local_gravity_at(frames, {100, 0})
            .approx(Vec2d{mu / (10000.0 * 10000.0) - mu / (10100.0 * 10100.0), 0}));
  const OrbitState coast{0.02, orbit.state_at(0.02), root};
  const auto step = frame.advance(frames, coast);
  REQUIRE(step);
  CHECK_FALSE(step->rebase);
  CHECK(frame.snapshot().origin.state == coast.state);
  CHECK(step->ballistic_correction.position.x > 0);
  CHECK(step->ballistic_correction.velocity.x > 0);
  CHECK((coast.state.position + step->ballistic_correction.position)
            .approx(seed.state.position + seed.state.velocity * step->dt_sec, 0, 1e-10));
}

TEST_CASE("Local gravity resolves tiny separations on a large orbit") {
  constexpr double mu = 1e20;
  constexpr double radius_meters = 1e12;
  constexpr double separation_meters = 1e-6;
  const RefFrameManager frames({{"Root", mu, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const ComovingFrame frame({0, {{radius_meters, 0}, {0, 1e4}}, root}, {1, 1});

  const auto tide = frame.local_gravity_at(frames, {separation_meters, 0});
  const double expected =
      2 * mu / radius_meters / radius_meters / radius_meters * separation_meters;
  CHECK(tide.approx(Vec2d{expected, 0}, 1e-12, 0));
}

TEST_CASE("Position and velocity drift independently trigger a comoving rebase") {
  constexpr double mu = 1e12;
  const RefFrameManager frames({{"Root", mu, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const OrbitState seed{0, {{10000, 0}, {0, 10000}}, root};
  const UniversalPropagator orbit(mu, seed);
  ComovingFrame frame(seed, {10, 3});
  const OrbitState coasting{1, orbit.state_at(1), root};
  OrbitState attached = coasting;
  SECTION("small drift does not move the origin") {
    attached.state.velocity.x += 2;
    attached.state.position.y += 9;
    const auto step = frame.advance(frames, attached);
    REQUIRE(step);
    CHECK_FALSE(step->rebase);
    CHECK(frame.snapshot().origin.state == coasting.state);
    return;
  }
  SECTION("position drift") {
    attached.state.position.x += 20;
  }
  SECTION("a burn changes velocity before position") {
    attached.state.velocity.y += 4;
  }
  const auto step = frame.advance(frames, attached);
  REQUIRE(step);
  REQUIRE(step->rebase);
  CHECK(frame.snapshot().origin.state == attached.state);
  const StateVectors old_local{{2, 3}, {4, 5}};
  const StateVectors rebased{
      old_local.position + step->rebase->position, old_local.velocity + step->rebase->velocity
  };
  const auto after = frame.snapshot().from_local(frames, rebased, root);
  CHECK(after.state.position.approx(coasting.state.position + old_local.position));
  CHECK(after.state.velocity.approx(coasting.state.velocity + old_local.velocity));
}

TEST_CASE("A warped comoving step preserves inertial motion across its own SOI crossing") {
  constexpr double mu = 1e6;
  const RefFrameManager frames({
      {"Root", mu, {}, {}, 0},
      {"Moon", 1e4, "Root", OrbitState{0, {{1e4, 0}, {0, 10}}, {}}, 100},
  });
  const auto root = frames.frame_id("Root");
  const auto moon = frames.frame_id("Moon");
  const OrbitState seed{0, {{10075, -600}, {0, 140}}, root};
  const auto trajectory = flop::orbit::build_patches(frames, seed, 0, 5);
  REQUIRE(trajectory.patches.size() == 2);
  REQUIRE(trajectory.patches.back().orbit.frame_id == moon);
  const auto run = [&](int ticks) {
    ComovingFrame frame(seed, {1, 1});
    StateVectors particle{{2, 3}, {4, 5}};
    for (int tick = 1; tick <= ticks; ++tick) {
      const double ut_sec = 5.0 * tick / ticks;
      const auto *patch = trajectory.patch_at(ut_sec);
      REQUIRE(patch);
      const auto native = patch->orbit.frame_id;
      const auto attached = trajectory.sample_at(ut_sec, native, frames);
      REQUIRE(attached);
      const auto step = frame.advance(frames, {ut_sec, attached->state, native});
      REQUIRE(step);
      CHECK_FALSE(step->rebase);
      particle.position += particle.velocity * step->dt_sec + step->ballistic_correction.position;
      particle.velocity += step->ballistic_correction.velocity;
    }
    CHECK(frame.snapshot().origin.frame_id == moon);
    return frame.snapshot().from_local(frames, particle, root).state;
  };

  const StateVectors expected{
      seed.state.position + Vec2d{2, 3} + (seed.state.velocity + Vec2d{4, 5}) * 5,
      seed.state.velocity + Vec2d{4, 5}
  };
  CHECK(run(1).approx(expected, 0, 1e-7));
  CHECK(run(20).approx(expected, 0, 1e-7));
}
