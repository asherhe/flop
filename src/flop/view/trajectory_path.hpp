#pragma once

#include <cstdint>
#include <limits>
#include <vector>

#include "flop/math/vec2.hpp"
#include "flop/orbit/frame_id.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::orbit {
struct OrbitPatchSegments;
class RefFrameManager;
} // namespace flop::orbit

namespace flop::view {

struct TrajectorySample {
  double ut_sec;
  Vec2d position_meters;
};

enum class OrbitMarkerKind : std::uint8_t { periapsis, apoapsis, soi_capture, soi_escape };

struct TrajectoryMarker {
  OrbitMarkerKind kind;
  TrajectorySample sample;
};

struct TrajectoryPath {
  orbit::FrameId frame;
  std::vector<TrajectorySample> samples;
  bool closed;
  std::vector<TrajectoryMarker> markers{};
  double apsis_fade_size_meters{std::numeric_limits<double>::infinity()};
};

// sample the verified portions at or after begin_ut, keeping each arc in its native frame.
// a closed path represents one covered revolution, including the timed return to its start.
[[nodiscard]] std::vector<TrajectoryPath> sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage, const orbit::RefFrameManager &frames, double begin_ut
);

struct BodyOrbitPath {
  orbit::FrameId body;
  TrajectoryPath path;
  double chord_tolerance_meters;
};

// Sample one revolution of every authored body orbit in its parent's frame.
[[nodiscard]] std::vector<BodyOrbitPath> sample_body_orbits(const orbit::RefFrameManager &frames);

void build_body_orbit_centerline(
    const BodyOrbitPath &body,
    const orbit::RefFrameManager &frames,
    Vec2d camera_relative_parent,
    const OrthographicProjection &projection,
    std::vector<Vec2d> &centerline
);

} // namespace flop::view
