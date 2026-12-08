#pragma once

#include <vector>

#include "flop/math/vec2.hpp"
#include "flop/orbit/frame_id.hpp"

namespace flop::orbit {
struct OrbitPatchSegments;
class RefFrameManager;
} // namespace flop::orbit

namespace flop::view {

struct TrajectorySample {
  double ut_sec;
  Vec2d position_meters;
};

struct TrajectoryPath {
  orbit::FrameId frame;
  std::vector<TrajectorySample> samples;
  bool closed;
};

// sample the verified portions at or after begin_ut, keeping each arc in its native frame.
// a closed path represents one covered revolution, including the timed return to its start.
[[nodiscard]] std::vector<TrajectoryPath> sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage, const orbit::RefFrameManager &frames, double begin_ut
);

} // namespace flop::view
