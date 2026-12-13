#include <numbers>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/ref_frame.hpp"
#include "flop/world/coord_frame.hpp"

using flop::Vec2d;
using flop::orbit::OrbitState;
using flop::orbit::RefFrameManager;
using flop::world::CoordFrameSnapshot;

TEST_CASE("A local frame transforms velocity relative to its moving and rotating axes") {
  const RefFrameManager frames({{"Root", 1e14, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const CoordFrameSnapshot frame{{12, {{1e10, -1e10}, {23, 42}}, root}, std::numbers::pi / 2, 2};
  const OrbitState state{12, {{1e10, -1e10 + 0.125}, {21, 43}}, root};

  const auto local = frame.to_local(frames, state);
  CHECK(local.position.approx(Vec2d{0.125, 0}));
  CHECK(local.velocity.approx(Vec2d{1, 1.75}));
  CHECK(frame.from_local(frames, local, root).state.approx(state.state, 0, 1e-8));
  CHECK_THROWS_AS(frame.to_local(frames, OrbitState{13, state.state, root}), std::invalid_argument);

  const auto displaced_frame = flop::world::FixedFrame{{{0.25, 0}, 0}}.snapshot(frame);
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
  const CoordFrameSnapshot frame{{0, {{6000, 0}, {0, 15}}, moon}};
  const OrbitState state{0, {{6000.000001, 0}, {0, 15.000001}}, moon};

  const auto local = frame.to_local(frames, state);
  CHECK(local.position.approx(Vec2d{1e-6, 0}));
  CHECK(local.velocity.approx(Vec2d{0, 1e-6}));
  const auto center_in_root = frame.from_local(frames, {}, root);
  CHECK(frame.to_local(frames, center_in_root).position == Vec2d{});
  CHECK(frame.to_local(frames, center_in_root).velocity == Vec2d{});

  const CoordFrameSnapshot at_moon_in_root{{0, {{1e12, 0}, {0, 10}}, root}};
  const OrbitState nearby{0, {{1e-6, 0}, {0, 1e-6}}, moon};
  const auto near_local = at_moon_in_root.to_local(frames, nearby);
  CHECK(near_local.position.approx(nearby.state.position));
  CHECK(near_local.velocity.approx(nearby.state.velocity));
}

TEST_CASE("Coordinate transforms preserve full state between rotating frames") {
  using flop::world::CoordState;
  using flop::world::CoordTransform;
  using std::numbers::pi;

  const RefFrameManager frames({{"Root", 1e14, {}, {}, 0}});
  const auto root = frames.frame_id("Root");
  const OrbitState anchor{10, {{1e15, -1e15}, {3000, 8000}}, root};
  const CoordFrameSnapshot source{anchor, pi / 2, 2};
  const CoordFrameSnapshot destination{anchor, 0, 0.5, {4, -3}, {-1, 2}};
  const CoordState before{{{2, 0}, 0.25}, {1, 0}, 0.75};

  const auto transform = CoordTransform::between(frames, source, destination);
  CHECK(transform.rotate_vector({1, 0}).approx({0, 1}));
  CHECK(transform.transform_point({2, 0}).approx({-4, 5}));
  const auto pose = transform.transform_pose(before.pose);
  CHECK(pose.position_meters.approx({-4, 5}));
  CHECK(pose.angle_rad == pi / 2 + 0.25);
  const auto after = transform.transform_state(before);
  CHECK(after.pose.position_meters.approx(pose.position_meters));
  CHECK(after.pose.angle_rad == pose.angle_rad);
  CHECK(after.velocity_m_per_s.approx({-0.5, 1}));
  CHECK(after.angular_velocity_rad_per_s == 2.25);

  const auto restored = CoordTransform::between(frames, destination, source).transform_state(after);
  CHECK(restored.pose.position_meters.approx(before.pose.position_meters));
  CHECK(restored.pose.angle_rad == before.pose.angle_rad);
  CHECK(restored.velocity_m_per_s.approx(before.velocity_m_per_s));
  CHECK(restored.angular_velocity_rad_per_s == before.angular_velocity_rad_per_s);
}

TEST_CASE("A camera pan cancels an orbital offset before adding nearby detail") {
  const RefFrameManager frames({
      {"Root", 1e14, {}, {}, 0},
      {"Moon", 1e9, "Root", OrbitState{0, {{1e12, 0}, {0, 10}}, {}}, 1e8},
  });
  const auto root = frames.frame_id("Root");
  const auto moon = frames.frame_id("Moon");
  const flop::world::FixedFrame pan{{{1e12, 0}, 0}};
  const auto camera = pan.snapshot({{0, {{}, {}}, root}});
  const OrbitState target{0, {{1e-6, 0}, {0, 0}}, moon};

  CHECK(camera.to_local(frames, target).position.approx({1e-6, 0}));
}
