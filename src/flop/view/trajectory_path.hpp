#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "flop/math/vec2.hpp"
#include "flop/orbit/state.hpp"
#include "flop/view/map_label.hpp"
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

struct TrajectoryMarker {
  OrbitMarkerKind kind;
  TrajectorySample sample;
};

struct TrajectoryDisplacement {
  orbit::FrameId attachment;
  std::vector<Vec2d> offsets;
};

struct TrajectoryPath {
  orbit::FrameId frame;
  std::vector<TrajectorySample> samples;
  bool closed;
  std::vector<TrajectoryMarker> markers{};
  double apsis_fade_size_meters{std::numeric_limits<double>::infinity()};
  double orbit_epoch{};
  // Retain the source conic and coarse frame offsets across camera changes.
  std::optional<orbit::OrbitState> seed{};
  std::vector<TrajectoryDisplacement> displacements{};
};

struct SampledTrajectories {
  std::vector<TrajectoryPath> paths;
  bool reached_solar_limit{};
};

// sample the verified portions at or after begin_ut, keeping each arc in its native frame.
// a closed path represents one covered revolution, including the timed return to its start.
[[nodiscard]] SampledTrajectories sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage, const orbit::RefFrameManager &frames, double begin_ut
);

struct BodyOrbitPath {
  orbit::FrameId body;
  TrajectoryPath path;
};

// Sample one revolution of every authored body orbit in its parent's frame.
[[nodiscard]] std::vector<BodyOrbitPath> sample_body_orbits(const orbit::RefFrameManager &frames);

struct TrajectoryInterval {
  double begin_ut;
  double end_ut;
};

// Append the visible strips in travel order. The stroke extends past the viewport
// edge, but the returned times describe the unpadded centerline. strip_times, if
// given, receives the UT of every strip vertex.
[[nodiscard]] std::vector<TrajectoryInterval> draw_trajectory_path(
    const TrajectoryPath &path,
    const orbit::RefFrameManager &frames,
    orbit::FrameId attachment,
    Vec2d camera_relative_origin,
    const OrthographicProjection &projection,
    double width_pixels,
    std::vector<std::vector<Vec2d>> &strips,
    std::optional<TrajectorySample> live_start = {},
    std::vector<std::vector<double>> *strip_times = nullptr
);

} // namespace flop::view
