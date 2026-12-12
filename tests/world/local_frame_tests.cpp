#include <numbers>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/ref_frame.hpp"
#include "flop/world/local_frame.hpp"

using flop::Vec2d;
using flop::orbit::OrbitState;
using flop::orbit::RefFrameManager;
using flop::world::LocalFrameSnapshot;

TEST_CASE("A local frame transforms velocity relative to its moving and rotating axes") {
  const RefFrameManager frames({{"Root", 1e14, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const LocalFrameSnapshot frame{{12, {{1e10, -1e10}, {23, 42}}, root}, std::numbers::pi / 2, 2};
  const OrbitState state{12, {{1e10, -1e10 + 0.125}, {21, 43}}, root};

  const auto local = frame.to_local(frames, state);
  CHECK(local.position.approx(Vec2d{0.125, 0}));
  CHECK(local.velocity.approx(Vec2d{1, 1.75}));
  CHECK(frame.from_local(frames, local, root).state.approx(state.state, 0, 1e-8));
  CHECK_THROWS_AS(frame.to_local(frames, OrbitState{13, state.state, root}), std::invalid_argument);

  auto displaced_frame = frame;
  displaced_frame.origin_offset_meters = {0.25, 0};
  const auto displaced = displaced_frame.to_local(frames, state);
  CHECK(displaced.position.approx(Vec2d{-0.125, 0}));
  CHECK(displaced.velocity.approx(local.velocity));
  CHECK(displaced_frame.from_local(frames, displaced, root).state.approx(state.state, 0, 1e-8));
}

TEST_CASE("A local frame resolves a shared orbital offset before adding local detail") {
  const RefFrameManager frames({
      {"Root", 1e14, {}, {}, 0},
      {"Moon", 1e9, "Root", OrbitState{0, {{1e12, 0}, {0, 10}}, {}}, 1e8},
  });
  const auto moon = frames.frame_id("Moon");
  const auto root = frames.frame_id("Root");
  const LocalFrameSnapshot frame{{0, {{6000, 0}, {0, 15}}, moon}};
  const OrbitState state{0, {{6000.000001, 0}, {0, 15.000001}}, moon};

  const auto local = frame.to_local(frames, state);
  CHECK(local.position.approx(Vec2d{1e-6, 0}));
  CHECK(local.velocity.approx(Vec2d{0, 1e-6}));
  const auto center_in_root = frame.from_local(frames, {}, root);
  CHECK(frame.to_local(frames, center_in_root).position == Vec2d{});
  CHECK(frame.to_local(frames, center_in_root).velocity == Vec2d{});

  const LocalFrameSnapshot at_moon_in_root{{0, {{1e12, 0}, {0, 10}}, root}};
  const OrbitState nearby{0, {{1e-6, 0}, {0, 1e-6}}, moon};
  const auto near_local = at_moon_in_root.to_local(frames, nearby);
  CHECK(near_local.position.approx(nearby.state.position));
  CHECK(near_local.velocity.approx(nearby.state.velocity));
}
