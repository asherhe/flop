#include "flop/view/trajectory_path.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/orbit/ref_frame.hpp"

namespace flop::view {
namespace {

// seed several spans so a whole revolution or an arc with closely spaced endpoints
// cannot be mistaken for a straight segment by a single midpoint check.
constexpr int initial_spans = 8;
constexpr int subdivision_depth = 7;
constexpr double chord_error_fraction = 2e-4;

double chord_error(Vec2d before, Vec2d middle, Vec2d after) {
  const auto chord = after - before;
  const auto offset = middle - before;
  const double length = chord.length();
  if (length == 0.0) return offset.length();
  const auto direction = chord / length;
  return (offset - direction * std::clamp(offset.dot(direction), 0.0, length)).length();
}

void append_arc(
    const orbit::UniversalPropagator &propagator,
    TrajectorySample start,
    TrajectorySample end,
    double tolerance,
    int depth,
    std::vector<TrajectorySample> &samples
) {
  const double mid_ut = std::midpoint(start.ut_sec, end.ut_sec);
  if (depth > 0 && mid_ut > start.ut_sec && mid_ut < end.ut_sec) {
    const TrajectorySample middle{mid_ut, propagator.position_at(mid_ut)};
    if (chord_error(start.position_meters, middle.position_meters, end.position_meters) >
        tolerance) {
      append_arc(propagator, start, middle, tolerance, depth - 1, samples);
      append_arc(propagator, middle, end, tolerance, depth - 1, samples);
      return;
    }
  }
  samples.push_back(end);
}

TrajectoryPath sample_patch(const orbit::OrbitPatch &patch, double mu, double begin, double end) {
  const orbit::UniversalPropagator propagator(mu, patch.orbit);
  const auto geometry = orbit::geometry(mu, patch.orbit);
  const double loop_end = begin + geometry.period;
  const bool closed = loop_end > begin && loop_end <= end;
  if (closed) end = loop_end;

  TrajectoryPath path{patch.orbit.frame_id, {{begin, propagator.position_at(begin)}}, closed};
  const double tolerance = geometry.semilatus_rectum * chord_error_fraction;
  std::vector<double> knots;
  knots.reserve(initial_spans + 2);
  for (int span = 1; span <= initial_spans; ++span) {
    knots.push_back(std::lerp(begin, end, static_cast<double>(span) / initial_spans));
  }
  const auto apsides =
      orbit::next_apsis_times(mu, {begin, propagator.state_at(begin), patch.orbit.frame_id});
  const auto sample_at = [&](double ut) {
    return TrajectorySample{
        ut, closed && ut == end ? path.samples.front().position_meters : propagator.position_at(ut)
    };
  };
  const auto add_apsis = [&](OrbitMarkerKind kind, std::optional<double> time) {
    if (!time || *time < begin || *time > end) return;
    path.markers.push_back({kind, sample_at(*time)});
    knots.push_back(*time);
  };
  add_apsis(OrbitMarkerKind::periapsis, apsides.periapsis_ut);
  add_apsis(OrbitMarkerKind::apoapsis, apsides.apoapsis_ut);
  std::ranges::sort(knots);
  for (const double ut : knots) {
    if (ut <= path.samples.back().ut_sec) continue;
    append_arc(
        propagator, path.samples.back(), sample_at(ut), tolerance, subdivision_depth, path.samples
    );
  }
  return path;
}

} // namespace

std::vector<TrajectoryPath> sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage, const orbit::RefFrameManager &frames, double begin_ut
) {
  if (!std::isfinite(begin_ut) || !std::isfinite(coverage.searched_through)) return {};
  const double verified_end =
      coverage.endpoint_resolved
          ? coverage.searched_through
          : std::nextafter(coverage.searched_through, -std::numeric_limits<double>::infinity());
  std::vector<TrajectoryPath> paths;
  paths.reserve(coverage.patches.size());
  for (std::size_t i = 0; i < coverage.patches.size(); ++i) {
    const auto &patch = coverage.patches[i];
    const double begin = std::max(patch.begin_ut, begin_ut);
    const double end = std::min(patch.end_ut, verified_end);
    if (!std::isfinite(begin) || !std::isfinite(end) || end <= begin) continue;
    const double mu = frames.frame(patch.orbit.frame_id).gravitational_parameter;
    auto path = sample_patch(patch, mu, begin, end);
    if (path.samples.size() < (path.closed ? 4u : 2u)) continue;

    const auto &first = path.samples.front();
    const auto &last = path.samples.back();
    if (i > 0 && first.ut_sec == patch.begin_ut && coverage.patches[i - 1].end_ut == first.ut_sec &&
        (paths.empty() || paths.back().samples.back().ut_sec != first.ut_sec)) {
      path.markers.push_back({OrbitMarkerKind::soi_crossing, first});
    }
    // A same-UT chain is drawn as one marker where the verified path changes frame.
    if (last.ut_sec == patch.end_ut) {
      const auto *destination = coverage.patch_at(last.ut_sec);
      if (destination && destination->orbit.frame_id != patch.orbit.frame_id) {
        path.markers.push_back({OrbitMarkerKind::soi_crossing, last});
      }
    }
    paths.push_back(std::move(path));
  }
  return paths;
}

} // namespace flop::view
