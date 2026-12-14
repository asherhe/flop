#include <numbers>
#include <stdexcept>

#include <catch2/catch_test_macros.hpp>

#include "flop/orbit/origin.hpp"
#include "flop/world/coord_frame.hpp"

using flop::Vec2d;
using flop::orbit::OrbitState;
using flop::orbit::OriginHierarchy;
using flop::world::CoordFrameSnapshot;

TEST_CASE("A local frame transforms velocity relative to its moving and rotating axes") {
  const OriginHierarchy origins({{"Root", 1e14, {}, {}, 0}});
  const auto root = origins.origin_id("Root");
  const CoordFrameSnapshot frame{{12, {{1e10, -1e10}, {23, 42}}, root}, std::numbers::pi / 2, 2};
  const OrbitState state{12, {{1e10, -1e10 + 0.125}, {21, 43}}, root};

  const auto local = frame.to_local(origins, state);
  CHECK(local.position.approx(Vec2d{0.125, 0}));
  CHECK(local.velocity.approx(Vec2d{1, 1.75}));
  CHECK(frame.from_local(origins, local, root).state.approx(state.state, 0, 1e-8));
  CHECK_THROWS_AS(
      frame.to_local(origins, OrbitState{13, state.state, root}), std::invalid_argument
  );

  const auto displaced_frame = flop::world::FixedFrame{{{0.25, 0}, 0}}.snapshot(frame);
  const auto displaced = displaced_frame.to_local(origins, state);
  CHECK(displaced.position.approx(Vec2d{-0.125, 0}));
  CHECK(displaced.velocity.approx(local.velocity));
  CHECK(displaced_frame.from_local(origins, displaced, root).state.approx(state.state, 0, 1e-8));
}

TEST_CASE("A local frame resolves a shared orbital offset before adding local detail") {
  const OriginHierarchy origins({
      {"Root", 1e14, {}, {}, 0},
      {"Moon", 1e9, "Root", OrbitState{0, {{1e12, 0}, {0, 10}}, {}}, 1e8},
  });
  const auto moon = origins.origin_id("Moon");
  const auto root = origins.origin_id("Root");
  const CoordFrameSnapshot frame{{0, {{6000, 0}, {0, 15}}, moon}};
  const OrbitState state{0, {{6000.000001, 0}, {0, 15.000001}}, moon};

  const auto local = frame.to_local(origins, state);
  CHECK(local.position.approx(Vec2d{1e-6, 0}));
  CHECK(local.velocity.approx(Vec2d{0, 1e-6}));
  const auto center_in_root = frame.from_local(origins, {}, root);
  CHECK(frame.to_local(origins, center_in_root).position == Vec2d{});
  CHECK(frame.to_local(origins, center_in_root).velocity == Vec2d{});

  const CoordFrameSnapshot at_moon_in_root{{0, {{1e12, 0}, {0, 10}}, root}};
  const OrbitState nearby{0, {{1e-6, 0}, {0, 1e-6}}, moon};
  const auto near_local = at_moon_in_root.to_local(origins, nearby);
  CHECK(near_local.position.approx(nearby.state.position));
  CHECK(near_local.velocity.approx(nearby.state.velocity));
}

TEST_CASE("Coordinate transforms preserve full state between rotating frames") {
  using flop::world::CoordState;
  using flop::world::CoordTransform;
  using std::numbers::pi;

  const OriginHierarchy origins({{"Root", 1e14, {}, {}, 0}});
  const auto root = origins.origin_id("Root");
  const OrbitState anchor{10, {{1e15, -1e15}, {3000, 8000}}, root};
  const CoordFrameSnapshot source{anchor, pi / 2, 2};
  const CoordFrameSnapshot destination{anchor, 0, 0.5, {4, -3}, {-1, 2}};
  const CoordState before{{{2, 0}, 0.25}, {1, 0}, 0.75};

  const auto transform = CoordTransform::between(origins, source, destination);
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

  const auto restored =
      CoordTransform::between(origins, destination, source).transform_state(after);
  CHECK(restored.pose.position_meters.approx(before.pose.position_meters));
  CHECK(restored.pose.angle_rad == before.pose.angle_rad);
  CHECK(restored.velocity_m_per_s.approx(before.velocity_m_per_s));
  CHECK(restored.angular_velocity_rad_per_s == before.angular_velocity_rad_per_s);
}

TEST_CASE("A camera pan cancels an orbital offset before adding nearby detail") {
  const OriginHierarchy origins({
      {"Root", 1e14, {}, {}, 0},
      {"Moon", 1e9, "Root", OrbitState{0, {{1e12, 0}, {0, 10}}, {}}, 1e8},
  });
  const auto root = origins.origin_id("Root");
  const auto moon = origins.origin_id("Moon");
  const flop::world::FixedFrame pan{{{1e12, 0}, 0}};
  const auto camera = pan.snapshot({{0, {{}, {}}, root}});
  const OrbitState target{0, {{1e-6, 0}, {0, 0}}, moon};

  CHECK(camera.to_local(origins, target).position.approx({1e-6, 0}));
}

TEST_CASE("Coordinate frame handles reference live frames without owning them") {
  using flop::world::CoordFrame;
  using flop::world::CoordFrameHandle;
  struct TestFrame final : CoordFrame {
    CoordFrameSnapshot state;
    [[nodiscard]] CoordFrameSnapshot snapshot() const override { return state; }
    [[nodiscard]] std::shared_ptr<const flop::world::CoordFrameStep> last_step() const override {
      return {};
    }
  };

  CoordFrameHandle retired;
  const CoordFrameHandle empty;
  CHECK_FALSE(empty.lock());
  {
    auto frame = std::make_shared<TestFrame>();
    frame->state = {{1, {{2, 3}, {4, 5}}, {}}};
    retired = CoordFrameHandle(frame);
    const CoordFrameHandle same(frame);
    CHECK(retired == same);
    REQUIRE(retired.lock());
    CHECK(retired.lock()->snapshot().origin.epoch == 1);
    frame->state = {{2, {{6, 7}, {8, 9}}, {}}};
    REQUIRE(retired.lock());
    CHECK(retired.lock()->snapshot().origin.epoch == 2);
    CHECK(retired.lock()->snapshot().origin.state.position == Vec2d{6, 7});
    auto other = std::make_shared<TestFrame>();
    CHECK_FALSE(CoordFrameHandle(other) == retired);
  }
  CHECK_FALSE(retired.lock());
  CHECK_FALSE(retired == empty);
  auto replacement = std::make_shared<TestFrame>();
  CHECK_FALSE(CoordFrameHandle(replacement) == retired);
}

TEST_CASE("Fixed coordinate frames expose immutable no-correction steps") {
  using flop::world::FixedCoordFrame;
  using flop::world::GravityField;
  using flop::world::GravityPoint;
  struct UnexpectedGravity final : GravityField {
    [[nodiscard]] Vec2d differential_acceleration_m_per_s2(
        const GravityPoint &, Vec2d
    ) const override {
      throw std::runtime_error("fixed visual origins must not query gravity");
    }
    [[nodiscard]] Vec2d acceleration_m_per_s2(const GravityPoint &) const override {
      throw std::runtime_error("fixed visual origins must not query gravity");
    }
  } gravity;
  const OriginHierarchy origins({{"Root", 1e14, {}, {}, 0}});
  const auto root = origins.origin_id("Root");
  const CoordFrameSnapshot initial{{1, {{100, 20}, {4, 5}}, root}};
  const CoordFrameSnapshot next{{2, {{200, 20}, {4, 5}}, root}, 1.5};
  FixedCoordFrame frame(initial);
  CHECK_FALSE(frame.last_step());
  frame.commit(next);
  auto first = frame.last_step();
  REQUIRE(first);
  CHECK(first->begin().origin.epoch == 1);
  CHECK(first->end().origin.epoch == 2);
  CHECK_FALSE(first->rebase());
  CHECK(first->effective_acceleration_m_per_s2(1.5, {{3, 4}, {5, 6}}, gravity) == Vec2d{});
  CHECK_THROWS_AS(first->effective_acceleration_m_per_s2(3, {}, gravity), std::invalid_argument);
  CHECK_THROWS_AS(frame.commit(initial), std::invalid_argument);
  CHECK(frame.snapshot().origin.epoch == 2);
  const CoordFrameSnapshot after{{3, {{300, 20}, {4, 5}}, root}};
  const auto rebase = flop::world::CoordTransform::between(origins, after, after);
  frame.commit(after, rebase);
  CHECK(first->end().origin.epoch == 2);
  REQUIRE(frame.last_step()->rebase());
  CHECK(frame.last_step()->rebase()->transform_motion({}).position == Vec2d{});
}
