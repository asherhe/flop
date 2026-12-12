#include "flop/view/trajectory_path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <utility>

#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/orbit/ref_frame.hpp"
#include "flop/view/trajectory_mesh.hpp"

namespace flop::view {
namespace {

// seed several spans so a whole revolution or an arc with closely spaced endpoints
// cannot be mistaken for a straight segment by a single midpoint check.
constexpr int initial_spans = 8;
constexpr int subdivision_depth = 7;
constexpr int max_initial_conic_spans = 1024;
constexpr double chord_error_fraction = 2e-4;
constexpr double turn = 2 * std::numbers::pi;
constexpr double lap_end_fade_angle = turn / 12;

struct ConicSampler {
  Vec2d periapsis_axis;
  Vec2d transverse_axis;
  double eccentricity;
  double semilatus_rectum;
  double period;
  double time_scale;
  TrajectorySample start;
  double start_time_from_periapsis;

  double time_from_periapsis(double angle) const {
    const double principal = std::remainder(angle, turn);
    const double sine = std::sin(principal / 2);
    const double cosine = std::cos(principal / 2);
    if (std::isfinite(period)) {
      const double eccentric =
          2 * std::atan2(std::sqrt(1 - eccentricity) * sine, std::sqrt(1 + eccentricity) * cosine);
      const double laps = std::round((angle - principal) / turn);
      return laps * period + time_scale * (eccentric - eccentricity * std::sin(eccentric));
    }
    const double hyperbolic =
        2 * std::atanh(std::sqrt((eccentricity - 1) / (eccentricity + 1)) * sine / cosine);
    return time_scale * (eccentricity * std::sinh(hyperbolic) - hyperbolic);
  }

  double angle_at(TrajectorySample sample) const {
    const auto position = sample.position_meters / sample.position_meters.length();
    double angle = std::atan2(position.dot(transverse_axis), position.dot(periapsis_axis));
    if (std::isfinite(period)) {
      // Use the timed interval to distinguish repeated visits to the same angle.
      const double elapsed = sample.ut_sec - start.ut_sec;
      const double principal_elapsed = time_from_periapsis(angle) - start_time_from_periapsis;
      angle += turn * std::round((elapsed - principal_elapsed) / period);
    }
    return angle;
  }

  std::optional<TrajectorySample> sample_at(double angle) const {
    const double principal = std::remainder(angle, turn);
    const double angle_cosine = std::cos(principal);
    const double denominator = std::fma(eccentricity, angle_cosine, 1.0);
    if (denominator <= 0) return std::nullopt;
    const auto position = (periapsis_axis * angle_cosine + transverse_axis * std::sin(principal)) *
                          (semilatus_rectum / denominator);
    const double ut = start.ut_sec + (time_from_periapsis(angle) - start_time_from_periapsis);
    if (!is_finite(position) || !std::isfinite(ut)) return std::nullopt;
    return TrajectorySample{ut, position};
  }
};

std::optional<ConicSampler> make_conic_sampler(
    const orbit::OrbitState &seed,
    const orbit::OrbitGeometry &geometry,
    double mu,
    TrajectorySample start
) {
  constexpr double circular_tolerance = 64 * std::numeric_limits<double>::epsilon();
  const double e = geometry.eccentricity;
  const bool bound = std::isfinite(geometry.period);
  // Keep the universal sampler near the parabolic limit and for radial motion.
  if (std::abs(e - 1) < 1e-6 || bound != (e < 1) || !(geometry.semilatus_rectum > 0))
    return std::nullopt;

  const auto radial = seed.state.position / seed.state.position.length();
  const double momentum = geometry.specific_angular_momentum;
  const auto eccentricity_vector = seed.state.velocity.perpendicular() * (-momentum / mu) - radial;
  const bool circular = e <= circular_tolerance;
  const auto axis = circular ? radial : eccentricity_vector / eccentricity_vector.length();
  const double p = geometry.semilatus_rectum;
  const double shape = std::sqrt(std::abs(1 - e) * (1 + e));
  const double time_scale =
      bound ? geometry.period / turn : (p / std::abs(momentum)) * (p / (shape * shape * shape));
  if (!is_finite(axis) || !std::isfinite(time_scale) || !(time_scale > 0)) return std::nullopt;
  ConicSampler sampler{
      axis,
      axis.perpendicular() * std::copysign(1.0, momentum),
      circular ? 0.0 : e,
      p,
      geometry.period,
      time_scale,
      start,
      0.0
  };
  const auto radial_start = start.position_meters / start.position_meters.length();
  sampler.start_time_from_periapsis = sampler.time_from_periapsis(
      std::atan2(radial_start.dot(sampler.transverse_axis), radial_start.dot(axis))
  );
  if (!std::isfinite(sampler.start_time_from_periapsis)) return std::nullopt;
  return sampler;
}

double chord_error(Vec2d before, Vec2d middle, Vec2d after) {
  const auto chord = after - before;
  const auto offset = middle - before;
  const double length = chord.length();
  if (length == 0.0) return offset.length();
  const auto direction = chord / length;
  return (offset - direction * std::clamp(offset.dot(direction), 0.0, length)).length();
}

template <class SampleAt>
bool append_arc(
    const SampleAt &sample_at,
    double first,
    double last,
    TrajectorySample start,
    TrajectorySample end,
    double tolerance,
    int depth,
    std::vector<TrajectorySample> &samples
) {
  const double mid = std::midpoint(first, last);
  if (depth > 0 && mid > first && mid < last) {
    const auto middle = sample_at(mid);
    if (!middle) return false;
    if (chord_error(start.position_meters, middle->position_meters, end.position_meters) >
        tolerance) {
      if (middle->ut_sec <= start.ut_sec || middle->ut_sec >= end.ut_sec) return false;
      return append_arc(sample_at, first, mid, start, *middle, tolerance, depth - 1, samples) &&
             append_arc(sample_at, mid, last, *middle, end, tolerance, depth - 1, samples);
    }
  }
  samples.push_back(end);
  return true;
}

bool append_conic_spans(
    const ConicSampler &sampler,
    const std::vector<TrajectorySample> &knots,
    double tolerance,
    std::vector<TrajectorySample> &samples
) {
  const auto sample_at = [&](double angle) { return sampler.sample_at(angle); };
  double first = sampler.angle_at(knots.front());
  for (std::size_t i = 1; i < knots.size(); ++i) {
    const auto &knot = knots[i];
    const double last = sampler.angle_at(knot);
    const double span_count = std::ceil((last - first) / (turn / initial_spans));
    if (!(span_count >= 1 && span_count <= max_initial_conic_spans)) return false;
    // The propagated endpoints remain authoritative. Check that the inferred lap
    // and forward time formula agree before generating interior vertices.
    const auto recovered = sample_at(last);
    const double time_tolerance =
        1e-8 * (knot.ut_sec - knots.front().ut_sec) +
        32 * std::numeric_limits<double>::epsilon() *
            std::max(std::abs(knot.ut_sec), std::abs(knots.front().ut_sec));
    if (!recovered || std::abs(recovered->ut_sec - knot.ut_sec) > time_tolerance ||
        (recovered->position_meters - knot.position_meters).length() > tolerance)
      return false;

    const int spans = static_cast<int>(span_count);
    double start_angle = first;
    for (int span = 1; span <= spans; ++span) {
      const double end_angle = std::lerp(first, last, static_cast<double>(span) / spans);
      const auto end = span == spans ? std::optional{knot} : sample_at(end_angle);
      if (!end || end->ut_sec <= samples.back().ut_sec || end->ut_sec > knot.ut_sec ||
          !append_arc(
              sample_at,
              start_angle,
              end_angle,
              samples.back(),
              *end,
              tolerance,
              subdivision_depth,
              samples
          ))
        return false;
      start_angle = end_angle;
    }
    first = last;
  }
  return true;
}

TrajectoryPath sample_path(
    const orbit::UniversalPropagator &propagator,
    const orbit::OrbitState &seed,
    const orbit::OrbitGeometry &geometry,
    double mu,
    TrajectorySample start,
    double end,
    orbit::OrbitApsisTimes apsides = {},
    bool stop_at_one_revolution = true,
    bool fade_lap_end = false
) {
  const double begin = start.ut_sec;
  const double loop_end = begin + geometry.period;
  const bool closed =
      loop_end > begin && loop_end <= end && (stop_at_one_revolution || loop_end == end);
  if (closed) end = loop_end;

  TrajectoryPath path{seed.frame_id, {start}, closed};
  path.seed = seed;
  const double tolerance = geometry.semilatus_rectum * chord_error_fraction;
  const auto sample_at = [&](double ut) {
    return TrajectorySample{
        ut, closed && ut == end ? path.samples.front().position_meters : propagator.position_at(ut)
    };
  };
  const auto add_apsis = [&](OrbitMarkerKind kind, std::optional<double> time) {
    if (!time || *time < begin || *time > end) return;
    path.markers.push_back({kind, sample_at(*time)});
  };
  add_apsis(OrbitMarkerKind::periapsis, apsides.periapsis_ut);
  add_apsis(OrbitMarkerKind::apoapsis, apsides.apoapsis_ut);
  std::vector<TrajectorySample> knots{path.samples.front(), sample_at(end)};
  for (const auto &marker : path.markers)
    if (marker.sample.ut_sec > begin && marker.sample.ut_sec < end) knots.push_back(marker.sample);
  const auto conic = make_conic_sampler(seed, geometry, mu, start);
  if (closed && fade_lap_end && conic) {
    const double angle = conic->angle_at(knots[1]) - lap_end_fade_angle;
    if (const auto fade_start = conic->sample_at(angle);
        fade_start && fade_start->ut_sec > begin && fade_start->ut_sec < end) {
      path.fade_out_begin_ut = fade_start->ut_sec;
      if (std::ranges::find(knots, fade_start->ut_sec, &TrajectorySample::ut_sec) == knots.end())
        knots.push_back(*fade_start);
    }
  }
  std::ranges::sort(knots, {}, &TrajectorySample::ut_sec);
  if (conic && append_conic_spans(*conic, knots, tolerance, path.samples)) return path;

  // Restart from the clipped endpoints and apsides if the angle or time is ill-conditioned.
  path.samples.resize(1);
  const auto timed_sample_at = [&](double ut) { return std::optional{sample_at(ut)}; };
  for (int span = 1; span < initial_spans; ++span) {
    knots.push_back(sample_at(std::lerp(begin, end, static_cast<double>(span) / initial_spans)));
  }
  std::ranges::sort(knots, {}, &TrajectorySample::ut_sec);
  for (const auto &knot : knots) {
    const auto previous = path.samples.back();
    if (knot.ut_sec <= previous.ut_sec) continue;
    if (!append_arc(
            timed_sample_at,
            previous.ut_sec,
            knot.ut_sec,
            previous,
            knot,
            tolerance,
            subdivision_depth,
            path.samples
        ))
      path.samples.push_back(knot);
  }
  return path;
}

} // namespace

double solar_display_radius(const orbit::RefFrameManager &frames, const orbit::RefFrame &root) {
  double outermost_apoapsis = 0.0;
  for (const auto &planet : frames.frames()) {
    if (planet.parent != root.id || !planet.orbit_about_parent) continue;
    const auto shape = orbit::geometry(root.gravitational_parameter, *planet.orbit_about_parent);
    if (std::isfinite(shape.apoapsis))
      outermost_apoapsis = std::max(outermost_apoapsis, shape.apoapsis);
  }
  return 2 * outermost_apoapsis;
}

namespace {

struct PathBounds {
  double begin;
  double end;
  bool reached_solar_limit{};
};

PathBounds clip_open_solar_path(
    const orbit::UniversalPropagator &propagator,
    const orbit::StateVectors &initial,
    orbit::OrbitApsisTimes apsides,
    double radius,
    PathBounds bounds
) {
  const double first_radius = initial.position.length();
  const bool departing = initial.position.dot(initial.velocity) >= 0;
  if (departing && first_radius >= radius) return {bounds.begin, bounds.begin, true};

  // An open conic has one radial minimum. Split there when the verified interval
  // includes it, so an arc with both endpoints outside can still pass inside.
  const double closest =
      departing ? bounds.begin
                : std::clamp(apsides.periapsis_ut.value_or(bounds.end), bounds.begin, bounds.end);
  const auto distance_at = [&](double ut) { return propagator.position_at(ut).length(); };
  if (first_radius > radius && distance_at(closest) >= radius) {
    const bool passed_periapsis = apsides.periapsis_ut && *apsides.periapsis_ut <= bounds.end;
    return {bounds.end, bounds.end, passed_periapsis};
  }

  const auto boundary = [&](double first, double last, bool outbound) {
    for (int iteration = 0; iteration < 64; ++iteration) {
      const double middle = std::midpoint(first, last);
      if (middle == first || middle == last) break;
      if ((distance_at(middle) < radius) == outbound) {
        first = middle;
      } else {
        last = middle;
      }
    }
    return outbound ? first : last;
  };
  if (first_radius > radius) bounds.begin = boundary(bounds.begin, closest, false);
  if (closest < bounds.end) {
    const double last_radius = distance_at(bounds.end);
    if (last_radius >= radius) {
      if (last_radius > radius) bounds.end = boundary(closest, bounds.end, true);
      bounds.reached_solar_limit = true;
    }
  }
  return bounds;
}

} // namespace

SampledTrajectories sample_trajectory_paths(
    const orbit::OrbitPatchSegments &coverage,
    const orbit::RefFrameManager &frames,
    double begin_ut,
    double end_ut,
    bool fade_open_end
) {
  if (!std::isfinite(begin_ut) || !std::isfinite(coverage.searched_through)) return {};
  const double verified_end =
      coverage.endpoint_resolved
          ? coverage.searched_through
          : std::nextafter(coverage.searched_through, -std::numeric_limits<double>::infinity());
  SampledTrajectories result;
  auto &paths = result.paths;
  constexpr std::size_t max_displayed_patches = 1 + 6;
  paths.reserve(std::min(coverage.patches.size(), max_displayed_patches));
  std::optional<double> solar_radius;
  const auto crossing_kind = [&](orbit::FrameId from, orbit::FrameId to) {
    return frames.frame(from).parent == to ? OrbitMarkerKind::soi_escape
                                           : OrbitMarkerKind::soi_capture;
  };
  for (std::size_t i = 0; i < coverage.patches.size(); ++i) {
    const auto &patch = coverage.patches[i];
    double begin = std::max(patch.begin_ut, begin_ut);
    double end = std::min({patch.end_ut, verified_end, end_ut});
    if (!std::isfinite(begin) || !std::isfinite(end) || end <= begin) continue;
    const auto &primary = frames.frame(patch.orbit.frame_id);
    const double mu = primary.gravitational_parameter;
    const orbit::UniversalPropagator propagator(mu, patch.orbit);
    const auto geometry = orbit::geometry(mu, patch.orbit);
    auto initial_state = propagator.state_at(begin);
    const auto apsides = orbit::next_apsis_times(mu, {begin, initial_state, patch.orbit.frame_id});
    bool reached_solar_limit = false;
    if (!primary.parent && !std::isfinite(geometry.period)) {
      if (!solar_radius) solar_radius = solar_display_radius(frames, primary);
      if (std::isfinite(*solar_radius) && *solar_radius > 0) {
        const auto clipped =
            clip_open_solar_path(propagator, initial_state, apsides, *solar_radius, {begin, end});
        reached_solar_limit = clipped.reached_solar_limit;
        if (clipped.begin != begin && clipped.begin < clipped.end)
          initial_state = propagator.state_at(clipped.begin);
        begin = clipped.begin;
        end = clipped.end;
      }
    }
    const auto *destination = end == patch.end_ut ? coverage.patch_at(end) : nullptr;
    const bool verified_crossing =
        destination && destination->orbit.frame_id != patch.orbit.frame_id;
    result.reached_solar_limit = reached_solar_limit && !verified_crossing;
    if (end <= begin) {
      if (result.reached_solar_limit) break;
      continue;
    }
    const bool begins_at_crossing = i > 0 && begin == patch.begin_ut &&
                                    coverage.patches[i - 1].end_ut == begin &&
                                    coverage.patches[i - 1].orbit.frame_id != patch.orbit.frame_id;
    auto path = sample_path(
        propagator,
        patch.orbit,
        geometry,
        mu,
        {begin, initial_state.position},
        end,
        apsides,
        !verified_crossing,
        begins_at_crossing && !verified_crossing
    );
    if (path.samples.size() < (path.closed ? 4u : 2u)) {
      if (result.reached_solar_limit) break;
      continue;
    }

    path.orbit_epoch = patch.orbit.epoch;
    path.verified_end_ut = end;
    path.apsis_fade_size_meters = std::isfinite(geometry.apoapsis)
                                      ? std::midpoint(geometry.periapsis, geometry.apoapsis)
                                      : frames.frame(path.frame).sphere_of_influence_radius;
    const auto &first = path.samples.front();
    const auto &last = path.samples.back();
    const auto append_crossing = [&](std::size_t from, const TrajectorySample &sample) {
      const auto source = coverage.patches[from].orbit.frame_id;
      const auto target = coverage.patches[from + 1].orbit.frame_id;
      path.markers.push_back({crossing_kind(source, target), sample, SoiCrossing{source, target}});
    };
    if (i > 0 && first.ut_sec == patch.begin_ut &&
        (paths.empty() || paths.back().samples.back().ut_sec != first.ut_sec)) {
      // The source may have no visible arc when the map starts at the transition.
      auto from = i;
      while (from > 0 && coverage.patches[from - 1].end_ut == first.ut_sec)
        --from;
      for (; from < i; ++from)
        append_crossing(from, first);
    }
    if (verified_crossing) {
      // Intermediate frames can have zero duration. Preserve every verified
      // crossing at the common endpoint even when no arc can be drawn for it.
      for (auto from = i;
           from + 1 < coverage.patches.size() && coverage.patches[from].end_ut == last.ut_sec &&
           coverage.patches[from + 1].begin_ut == last.ut_sec;
           ++from)
        append_crossing(from, last);
    }
    const bool complete_end = coverage.endpoint_resolved &&
                              end == std::min(coverage.searched_through, end_ut) &&
                              (!std::isfinite(end_ut) || coverage.searched_through >= end_ut);
    if (fade_open_end && !std::isfinite(geometry.period) && !verified_crossing &&
        (complete_end || result.reached_solar_limit)) {
      auto &remaining = path.open_end_distances;
      remaining.resize(path.samples.size());
      for (std::size_t k = remaining.size() - 1; k > 0; --k) {
        remaining[k - 1] =
            remaining[k] +
            (path.samples[k].position_meters - path.samples[k - 1].position_meters).length();
      }
      if (!(remaining.front() > 0) || !std::isfinite(remaining.front())) remaining.clear();
    }
    paths.push_back(std::move(path));
    if (result.reached_solar_limit || paths.size() == max_displayed_patches) break;
  }
  // These offsets depend on the forecast UTs, never on the camera or current UT.
  for (auto &path : paths) {
    for (auto parent = frames.frame(path.frame).parent; parent;
         parent = frames.frame(*parent).parent) {
      if (std::ranges::find(paths, *parent, &TrajectoryPath::frame) == paths.end()) continue;
      auto &placement = path.displacements.emplace_back(*parent, std::vector<Vec2d>{});
      placement.offsets.reserve(path.samples.size());
      for (const auto &sample : path.samples)
        placement.offsets.push_back(frames.offset(path.frame, *parent, sample.ut_sec).position);
    }
  }
  return result;
}

std::vector<BodyOrbitPath> sample_body_orbits(const orbit::RefFrameManager &frames) {
  std::vector<BodyOrbitPath> paths;
  for (const auto &body : frames.frames()) {
    if (!body.orbit_about_parent) continue;
    const auto &seed = *body.orbit_about_parent;
    const double mu = frames.frame(seed.frame_id).gravitational_parameter;
    const auto shape = orbit::geometry(mu, seed);
    const double end = seed.epoch + shape.period;
    if (!std::isfinite(end) || end <= seed.epoch) continue;
    paths.push_back(
        {body.id,
         sample_path(
             frames.propagator_about_parent(body.id),
             seed,
             shape,
             mu,
             {seed.epoch, seed.state.position},
             end
         )}
    );
  }
  return paths;
}

namespace {

struct ProjectedSample {
  TrajectorySample native;
  Vec2d pixel;
};

Vec2d interpolate(Vec2d a, Vec2d b, double fraction) {
  return {std::lerp(a.x, b.x, fraction), std::lerp(a.y, b.y, fraction)};
}

// Clip a short chord against the SOI in body-relative coordinates.
double soi_clip_fraction(Vec2d first, Vec2d last, double radius, bool keep_inside) {
  const auto outside = [&](Vec2d point) {
    return keep_inside ? point.length() > radius : point.length() < radius;
  };
  if (outside(first)) return 0;
  const auto chord = last - first;
  const auto length = chord.length();
  if (length == 0) return 1;
  // A short chord can pass through a small SOI even when both ends are outside.
  const double limit =
      keep_inside ? 1.0 : std::clamp(-first.dot(chord / length) / length, 0.0, 1.0);
  if (!outside(interpolate(first, last, limit))) return 1;
  double low = 0;
  double high = limit;
  for (int i = 0; i < 24; ++i) {
    const double middle = std::midpoint(low, high);
    if (outside(interpolate(first, last, middle))) high = middle;
    else low = middle;
  }
  return low;
}

// A bound on the acceleration of the moving frame, including all intermediate
// bodies when the attachment is more than one level above the native frame.
double frame_acceleration(
    const orbit::RefFrameManager &frames, orbit::FrameId frame, orbit::FrameId attachment
) {
  double acceleration = 0;
  while (frame != attachment) {
    const auto &body = frames.frame(frame);
    frame = body.parent.value();
    const double mu = frames.frame(frame).gravitational_parameter;
    const double radius = orbit::geometry(mu, *body.orbit_about_parent).periapsis;
    acceleration += mu / (radius * radius);
  }
  return acceleration;
}

struct VisibleArcs {
  Viewport viewport;
  double padding;
  std::vector<std::vector<Vec2d>> lines{};
  // UT of each line point, interpolated along its refined chord.
  std::vector<std::vector<double>> times{};
  std::vector<TrajectoryInterval> intervals{};

  void append(const ProjectedSample &a, const ProjectedSample &b, const ConicSampler *conic) {
    const auto stroke = clip_chord(a.pixel, b.pixel, viewport, padding);
    if (!stroke) return;
    const auto start = interpolate(a.pixel, b.pixel, stroke->first);
    const auto end = interpolate(a.pixel, b.pixel, stroke->last);
    if (start == end) return;
    const auto ut_at = [&](double fraction) {
      return std::lerp(a.native.ut_sec, b.native.ut_sec, fraction);
    };
    if (lines.empty() || lines.back().back() != start) {
      lines.push_back({start});
      times.push_back({ut_at(stroke->first)});
    }
    lines.back().push_back(end);
    times.back().push_back(ut_at(stroke->last));

    const auto visible = clip_chord(a.pixel, b.pixel, viewport);
    if (!visible) return;
    const auto time_at = [&](double fraction) {
      const double ut = std::lerp(a.native.ut_sec, b.native.ut_sec, fraction);
      if (!conic || fraction == 0 || fraction == 1) return ut;
      // The clipped point's direction gives its anomaly on the native conic.
      const auto position =
          interpolate(a.native.position_meters, b.native.position_meters, fraction);
      const auto sample = conic->sample_at(conic->angle_at({ut, position}));
      return sample ? std::clamp(sample->ut_sec, a.native.ut_sec, b.native.ut_sec) : ut;
    };
    const auto first = time_at(visible->first);
    const auto last = time_at(visible->last);
    if (last <= first) return;
    if (!intervals.empty() && intervals.back().end_ut == first) intervals.back().end_ut = last;
    else intervals.push_back({first, last});
  }

  void emit(
      bool closed,
      double width,
      std::vector<std::vector<Vec2d>> &strips,
      std::vector<std::vector<double>> *strip_times
  ) {
    // A visible loop seam needs a join, even when the opposite side was clipped.
    const bool seam = closed && !lines.empty() && lines.front().front() == lines.back().back();
    const bool whole = seam && lines.size() == 1;
    std::optional<TrajectoryInterval> joined_lap;
    if (seam && !whole) {
      joined_lap = TrajectoryInterval{times.front().front(), times.back().back()};
      auto &last = lines.back();
      last.insert(last.end(), lines.front().begin() + 1, lines.front().end());
      lines.front() = std::move(last);
      lines.pop_back();
      auto &last_times = times.back();
      last_times.insert(last_times.end(), times.front().begin() + 1, times.front().end());
      times.front() = std::move(last_times);
      times.pop_back();
    }
    for (std::size_t i = 0; i < lines.size(); ++i) {
      auto mesh = build_trajectory_mesh(std::move(lines[i]), std::move(times[i]), width, whole);
      if (mesh.vertices.empty()) continue;
      if (strip_times && i == 0 && joined_lap) {
        // Both sides share the same join. Duplicate its vertex pair so the
        // end-to-start time reset crosses only zero-area triangles.
        const auto closing =
            std::ranges::find(mesh.values.rbegin(), mesh.values.rend(), joined_lap->end_ut);
        if (closing != mesh.values.rend()) {
          const auto next = closing.base() - mesh.values.begin();
          const std::array pair{mesh.vertices[next - 2], mesh.vertices[next - 1]};
          mesh.vertices.insert(mesh.vertices.begin() + next, pair.begin(), pair.end());
          mesh.values.insert(mesh.values.begin() + next, 2, joined_lap->begin_ut);
        }
      }
      strips.push_back(std::move(mesh.vertices));
      if (strip_times) strip_times->push_back(std::move(mesh.values));
    }
  }
};

} // namespace

std::vector<TrajectoryInterval> draw_trajectory_path(
    const TrajectoryPath &path,
    const orbit::RefFrameManager &frames,
    orbit::FrameId attachment,
    Vec2d camera_relative_origin,
    const OrthographicProjection &projection,
    double width_pixels,
    std::vector<std::vector<Vec2d>> &strips,
    std::optional<TrajectorySample> live_start,
    std::vector<std::vector<double>> *strip_times
) {
  if (path.samples.size() < 2) return {};
  const bool attached = path.frame == attachment;
  const auto &samples = path.samples;
  const auto cached =
      std::ranges::find(path.displacements, attachment, &TrajectoryDisplacement::attachment);
  const double mu = frames.frame(path.frame).gravitational_parameter;
  const auto shape = path.seed ? orbit::geometry(mu, *path.seed) : orbit::OrbitGeometry{};
  const auto conic =
      path.seed ? make_conic_sampler(*path.seed, shape, mu, samples.front()) : std::nullopt;
  std::optional<orbit::UniversalPropagator> fallback;
  const double motion = frame_acceleration(frames, path.frame, attachment);
  VisibleArcs arcs{projection.viewport, trajectory_padding(width_pixels)};
  const auto project = [&](TrajectorySample sample, std::size_t index) {
    auto center = camera_relative_origin;
    if (!attached) {
      center += cached != path.displacements.end() && index < cached->offsets.size()
                    ? cached->offsets[index]
                    : frames.offset(path.frame, attachment, sample.ut_sec).position;
    }
    return ProjectedSample{sample, projection.project(center + sample.position_meters)};
  };

  constexpr double target_error_pixels = 0.25;
  constexpr int max_depth = 20;
  int remaining_subdivisions = 32768;
  const double max_acceleration = !path.seed ? motion
                                  : shape.periapsis == 0
                                      ? std::numeric_limits<double>::infinity()
                                      : motion + mu / (shape.periapsis * shape.periapsis);
  const auto refine =
      [&](auto &self, const ProjectedSample &a, const ProjectedSample &b, int depth) -> void {
    const double dt = b.native.ut_sec - a.native.ut_sec;
    // Linear interpolation in UT deviates by at most max|acceleration| * dt虏 / 8.
    // This encloses the placed curve even if its chord misses the viewport.
    const double scale = dt * dt * projection.pixels_per_meter / 8;
    const double error = max_acceleration * scale;
    if (error > target_error_pixels && depth > 0 && remaining_subdivisions > 0) {
      if (!clip_chord(a.pixel, b.pixel, projection.viewport, arcs.padding + error)) return;
      // Only recover angles for spans that may need subdivision. Away from
      // periapsis the endpoint radii give a much tighter acceleration bound.
      const double begin_angle = conic ? conic->angle_at(a.native) : 0;
      const double end_angle = conic ? conic->angle_at(b.native) : 0;
      if (path.seed &&
          (shape.periapsis == 0 || (conic && std::ceil(begin_angle / turn) * turn > end_angle))) {
        const double radius =
            std::min(a.native.position_meters.length(), b.native.position_meters.length());
        const double local_error = (motion + mu / (radius * radius)) * scale;
        if (!clip_chord(a.pixel, b.pixel, projection.viewport, arcs.padding + local_error)) return;
        if (local_error <= target_error_pixels)
          return arcs.append(a, b, attached && conic ? &*conic : nullptr);
      }
      const auto first = a.native.ut_sec;
      const auto last = b.native.ut_sec;
      auto mid = conic ? conic->sample_at(std::midpoint(begin_angle, end_angle)) : std::nullopt;
      if (!mid || mid->ut_sec <= first || mid->ut_sec >= last) {
        const double ut = std::midpoint(first, last);
        if (path.seed && !fallback) fallback.emplace(mu, *path.seed);
        const auto position =
            fallback ? fallback->position_at(ut)
                     : interpolate(a.native.position_meters, b.native.position_meters, 0.5);
        mid = TrajectorySample{ut, position};
      }
      if (mid->ut_sec > first && mid->ut_sec < last) {
        --remaining_subdivisions;
        const auto middle = project(*mid, samples.size());
        self(self, a, middle, depth - 1);
        self(self, middle, b, depth - 1);
        return;
      }
    }
    arcs.append(a, b, attached && conic ? &*conic : nullptr);
  };

  auto first = samples.begin();
  if (live_start)
    first = std::ranges::upper_bound(samples, live_start->ut_sec, {}, &TrajectorySample::ut_sec);
  if (first == samples.end()) return {};
  auto previous = live_start ? project(*live_start, samples.size()) : project(*first++, 0);
  for (auto it = first; it != samples.end(); ++it) {
    const auto next = project(*it, it - samples.begin());
    refine(refine, previous, next, max_depth);
    previous = next;
  }
  arcs.emit(attached && path.closed, width_pixels, strips, strip_times);
  return std::move(arcs.intervals);
}

std::vector<TrajectorySample> sample_trajectory_lookback(
    const orbit::RefFrameManager &frames, const orbit::OrbitState &live, double length_meters
) {
  if (!(length_meters > 0) || !std::isfinite(length_meters)) return {};
  const auto &primary = frames.frame(live.frame_id);
  const double mu = primary.gravitational_parameter;
  if (std::isfinite(orbit::geometry(mu, live).period)) return {};

  struct ChildSoi {
    const orbit::UniversalPropagator *propagator;
    double radius;
    Vec2d center;
  };
  std::vector<ChildSoi> children;
  const double live_radius = live.state.position.length();
  for (const auto &body : frames.frames()) {
    if (body.parent != primary.id) continue;
    const auto shape = orbit::geometry(mu, *body.orbit_about_parent);
    const double radius = body.sphere_of_influence_radius;
    if (live_radius + length_meters < shape.periapsis - radius ||
        live_radius - length_meters > shape.apoapsis + radius)
      continue;
    const auto &propagator = frames.propagator_about_parent(body.id);
    children.push_back({&propagator, radius, propagator.position_at(live.epoch)});
  }

  const orbit::UniversalPropagator propagator(mu, live);
  std::vector<TrajectorySample> samples{{live.epoch, live.state.position}};
  auto state = live.state;
  double traversed = 0;
  constexpr int max_steps = 64;
  for (int i = 0; i < max_steps && traversed < length_meters; ++i) {
    const auto before = samples.back();
    const double radius = state.position.length();
    const double speed = std::max(state.velocity.length(), std::sqrt(mu / radius));
    // Limit segment length and shorten steps near the primary where the arc bends.
    const double step = std::min(length_meters / 12, radius / 8);
    const double ut = before.ut_sec - step / speed;
    if (ut >= before.ut_sec || !std::isfinite(ut)) break;
    const auto next = propagator.state_at(ut);
    const double chord = (next.position - before.position_meters).length();
    if (!(chord > 0) || !std::isfinite(chord)) break;

    double fraction = (length_meters - traversed) / chord;
    if (primary.parent) {
      fraction = std::min(
          fraction,
          soi_clip_fraction(
              before.position_meters, next.position, primary.sphere_of_influence_radius, true
          )
      );
    }
    for (auto &child : children) {
      const auto center = child.propagator->position_at(ut);
      fraction = std::min(
          fraction,
          soi_clip_fraction(
              before.position_meters - child.center, next.position - center, child.radius, false
          )
      );
      child.center = center;
    }
    if (fraction <= 0) break;
    if (fraction < 1) {
      samples.push_back(
          {std::lerp(before.ut_sec, ut, fraction),
           interpolate(before.position_meters, next.position, fraction)}
      );
      break;
    }
    samples.push_back({ut, next.position});
    traversed += chord;
    state = next;
  }
  if (samples.size() < 2) return {};
  std::ranges::reverse(samples);
  return samples;
}

} // namespace flop::view
