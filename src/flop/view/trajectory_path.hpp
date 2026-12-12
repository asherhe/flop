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
struct RefFrame;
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
  std::optional<SoiCrossing> crossing{};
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
  // Optional start of the opacity falloff toward the last sample.
  std::optional<double> fade_out_begin_ut{};
  std::optional<ManeuverTrajectorySource> maneuver_source{};
  // A recurring conic is drawn once even when more laps have been verified.
  double verified_end_ut{-std::numeric_limits<double>::infinity()};
  // Remaining native-frame distance for each sample of a terminal open arc.
  std::vector<double> open_end_distances{};
};

struct SampledTrajectories {
  std::vector<TrajectoryPath> paths;
  bool reached_solar_limit{};
};

// twice the largest planetary apoapsis, or zero when the root has no bound planets.
[[nodiscard]] double solar_display_radius(
    const orbit::RefFrameManager &frames, const orbit::RefFrame &root
);

// sample the verified portions at or after begin_ut, keeping each arc in its native frame.
// a closed path represents one covered revolution, including the timed return to its start.
[[nodiscard]] SampledTrajectories sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage,
    const orbit::RefFrameManager &frames,
    double begin_ut,
    double end_ut = std::numeric_limits<double>::infinity(),
    bool fade_open_end = true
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

// A short arc on the live conic in travel order, ending at the committed state.
[[nodiscard]] std::vector<TrajectorySample> sample_trajectory_lookback(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &live, double length_meters
);

} // namespace flop::view
