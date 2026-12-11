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

TrajectoryPath sample_path(
    const orbit::UniversalPropagator &propagator,
    orbit::FrameId frame,
    const orbit::OrbitGeometry &geometry,
    double begin,
    double end,
    orbit::OrbitApsisTimes apsides = {}
) {
  const double loop_end = begin + geometry.period;
  const bool closed = loop_end > begin && loop_end <= end;
  if (closed) end = loop_end;

  TrajectoryPath path{frame, {{begin, propagator.position_at(begin)}}, closed};
  const double tolerance = geometry.semilatus_rectum * chord_error_fraction;
  std::vector<double> knots;
  knots.reserve(initial_spans + 2);
  for (int span = 1; span <= initial_spans; ++span) {
    knots.push_back(std::lerp(begin, end, static_cast<double>(span) / initial_spans));
  }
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
  const auto crossing_kind = [&](orbit::FrameId from, orbit::FrameId to) {
    return frames.frame(from).parent == to ? OrbitMarkerKind::soi_escape
                                           : OrbitMarkerKind::soi_capture;
  };
  for (std::size_t i = 0; i < coverage.patches.size(); ++i) {
    const auto &patch = coverage.patches[i];
    const double begin = std::max(patch.begin_ut, begin_ut);
    const double end = std::min(patch.end_ut, verified_end);
    if (!std::isfinite(begin) || !std::isfinite(end) || end <= begin) continue;
    const double mu = frames.frame(patch.orbit.frame_id).gravitational_parameter;
    const orbit::UniversalPropagator propagator(mu, patch.orbit);
    const auto geometry = orbit::geometry(mu, patch.orbit);
    const auto apsides =
        orbit::next_apsis_times(mu, {begin, propagator.state_at(begin), patch.orbit.frame_id});
    auto path = sample_path(propagator, patch.orbit.frame_id, geometry, begin, end, apsides);
    if (path.samples.size() < (path.closed ? 4u : 2u)) continue;

    path.orbit_epoch = patch.orbit.epoch;
    path.apsis_fade_size_meters = std::isfinite(geometry.apoapsis)
                                      ? std::midpoint(geometry.periapsis, geometry.apoapsis)
                                      : frames.frame(path.frame).sphere_of_influence_radius;
    const auto &first = path.samples.front();
    const auto &last = path.samples.back();
    if (i > 0 && first.ut_sec == patch.begin_ut && coverage.patches[i - 1].end_ut == first.ut_sec &&
        (paths.empty() || paths.back().samples.back().ut_sec != first.ut_sec)) {
      path.markers.push_back(
          {crossing_kind(coverage.patches[i - 1].orbit.frame_id, patch.orbit.frame_id), first}
      );
    }
    // A same-UT chain uses the first crossing's icon at the verified patch endpoint.
    if (last.ut_sec == patch.end_ut) {
      const auto *destination = coverage.patch_at(last.ut_sec);
      if (destination && destination->orbit.frame_id != patch.orbit.frame_id &&
          i + 1 < coverage.patches.size()) {
        path.markers.push_back(
            {crossing_kind(patch.orbit.frame_id, coverage.patches[i + 1].orbit.frame_id), last}
        );
      }
    }
    paths.push_back(std::move(path));
  }
  return paths;
}

std::vector<BodyOrbitPath> sample_body_orbits(const orbit::RefFrameManager &frames) {
  std::vector<BodyOrbitPath> paths;
  for (const auto &body : frames.frames()) {
    if (!body.orbit_about_parent) continue;
    const auto &seed = *body.orbit_about_parent;
    const auto shape = orbit::geometry(frames.frame(seed.frame_id).gravitational_parameter, seed);
    const double end = seed.epoch + shape.period;
    if (!std::isfinite(end) || end <= seed.epoch) continue;
    paths.push_back(
        {body.id,
         sample_path(
             frames.propagator_about_parent(body.id), seed.frame_id, shape, seed.epoch, end
         ),
         shape.semilatus_rectum * chord_error_fraction}
    );
  }
  return paths;
}

void build_body_orbit_centerline(
    const BodyOrbitPath &body,
    const orbit::RefFrameManager &frames,
    Vec2d camera_relative_parent,
    const OrthographicProjection &projection,
    std::vector<Vec2d> &centerline
) {
  const auto &samples = body.path.samples;
  centerline.clear();
  if (samples.empty()) return;
  centerline.reserve(samples.size());
  const double padding = body.chord_tolerance_meters * projection.pixels_per_meter;
  constexpr double target_error_pixels = 0.25;
  const auto &propagator = frames.propagator_about_parent(body.body);
  std::vector<TrajectorySample> refined;
  centerline.push_back(camera_relative_parent + samples.front().position_meters);
  auto previous_pixel = projection.project(centerline.front());
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const auto relative = camera_relative_parent + samples[i].position_meters;
    const auto pixel = projection.project(relative);
    const bool near_view =
        std::min(previous_pixel.x, pixel.x) <= projection.viewport.width + padding &&
        std::max(previous_pixel.x, pixel.x) >= -padding &&
        std::min(previous_pixel.y, pixel.y) <= projection.viewport.height + padding &&
        std::max(previous_pixel.y, pixel.y) >= -padding;
    if (padding > target_error_pixels && near_view) {
      refined.clear();
      append_arc(
          propagator,
          samples[i - 1],
          samples[i],
          target_error_pixels / projection.pixels_per_meter,
          subdivision_depth,
          refined
      );
      for (const auto &sample : refined) {
        centerline.push_back(camera_relative_parent + sample.position_meters);
      }
    } else {
      centerline.push_back(relative);
    }
    previous_pixel = pixel;
  }
}

} // namespace flop::view
