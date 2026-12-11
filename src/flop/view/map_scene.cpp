#include "flop/view/map_scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

#include "flop/orbit/prediction/encounter.hpp"

namespace flop::view {
namespace {

constexpr double trajectory_width_pixels = 3.0;
constexpr double celestial_line_width_pixels = 2.0;

double open_orbit_window(double mu, const orbit::StateVectors &state) {
  const double radius = state.position.length();
  const double speed = std::max(state.velocity.length(), std::sqrt(mu / radius));
  return radius / speed;
}

const TrajectoryMarker *crossing_at_end(const TrajectoryPath &path, double ut) {
  if (path.samples.empty() || path.samples.back().ut_sec != ut) return nullptr;
  for (const auto &marker : path.markers) {
    if (marker.sample.ut_sec == ut &&
        (marker.kind == OrbitMarkerKind::soi_capture || marker.kind == OrbitMarkerKind::soi_escape))
      return &marker;
  }
  return nullptr;
}

double soi_visibility(Vec2d center, double radius, Viewport viewport) {
  const double w = viewport.width;
  const double h = viewport.height;
  if (!is_finite(center) || !std::isfinite(radius) || radius <= 0.0 || w <= 0 || h <= 0) return 0.0;
  const Vec2d nearest{std::clamp(center.x, 0.0, w), std::clamp(center.y, 0.0, h)};
  if ((nearest - center).length() >= radius) return 0.0;

  // Match the Unity fade as each corner moves from 0.8 to 1.2 SOI radii.
  const std::array corners{Vec2d{0.0, 0.0}, Vec2d{w, 0.0}, Vec2d{0.0, h}, Vec2d{w, h}};
  double visibility = 0.0;
  for (const auto corner : corners) {
    const double distance = (corner - center).length() / radius;
    visibility += std::clamp((distance - 0.8) / 0.4, 0.0, 1.0);
  }
  return visibility / corners.size();
}

} // namespace

std::span<const std::uint64_t> MapMarkerTracker::update(
    std::span<MapOrbitMarkerDraw> markers,
    double ut,
    world::CraftId active,
    const std::optional<Focus> &target,
    MapForecastCoverage coverage
) {
  const auto same_relationship = [](const OrbitMarkerId &a, const OrbitMarkerId &b) {
    return a.craft == b.craft && a.kind == b.kind && a.target == b.target &&
           (a.crossing || b.crossing ? a.crossing == b.crossing : a.frame == b.frame);
  };
  std::vector<Event> current;
  std::vector<std::size_t> endpoints;
  endpoints.reserve(markers.size());
  for (const auto &marker : markers) {
    const auto same_event = std::ranges::find_if(current, [&](const Event &event) {
      return event.ut == marker.ut_sec && same_relationship(event.id, marker.id);
    });
    if (same_event == current.end()) {
      endpoints.push_back(current.size());
      current.push_back({marker.id, marker.ut_sec, marker.forecast_interval, marker.recurring});
    } else {
      endpoints.push_back(static_cast<std::size_t>(same_event - current.begin()));
      same_event->interval.begin_ut =
          std::min(same_event->interval.begin_ut, marker.forecast_interval.begin_ut);
      same_event->interval.end_ut =
          std::max(same_event->interval.end_ut, marker.forecast_interval.end_ut);
    }
  }

  const auto elapsed = [&](const Event &event) {
    return (event.recurring ? event.interval.end_ut : event.ut) < ut;
  };
  const auto distance = [&](const Event &old, const Event &next) {
    if (elapsed(old) || !same_relationship(old.id, next.id) ||
        old.interval.begin_ut > next.interval.end_ut ||
        next.interval.begin_ut > old.interval.end_ut)
      return std::numeric_limits<double>::infinity();
    // A recurring apsis belongs to its continuing segment, even when the next lap changes.
    return old.recurring || next.recurring
               ? std::abs(old.interval.begin_ut - next.interval.begin_ut)
               : std::abs(old.ut - next.ut);
  };
  const auto nearest = [](auto &&score, std::size_t count) -> std::optional<std::size_t> {
    auto best = std::numeric_limits<double>::infinity();
    std::optional<std::size_t> index;
    for (std::size_t i = 0; i < count; ++i) {
      const auto separation = score(i);
      if (separation < best) {
        best = separation;
        index = i;
      } else if (separation == best) index.reset();
    }
    return index;
  };

  std::vector<bool> matched(events_.size());
  for (std::size_t i = 0; i < current.size(); ++i) {
    auto &event = current[i];
    const auto old =
        nearest([&](std::size_t j) { return distance(events_[j], event); }, events_.size());
    // Both sides must agree. A new prediction must not steal an ID from a closer match.
    if (old &&
        nearest(
            [&](std::size_t j) { return distance(events_[*old], current[j]); }, current.size()
        ) == i) {
      event.id.event_serial = events_[*old].id.event_serial;
      matched[*old] = true;
    } else event.id.event_serial = ++next_id_;
  }
  for (std::size_t i = 0; i < markers.size(); ++i) {
    markers[i].id.event_serial = current[endpoints[i]].id.event_serial;
    markers[i].id.epoch = 0;
  }

  retired_.clear();
  for (std::size_t i = 0; i < events_.size(); ++i) {
    const auto &event = events_[i];
    if (matched[i]) continue;
    const bool encounter = event.id.kind == OrbitMarkerKind::encounter;
    const bool covered =
        event.id.craft == active && (!encounter || event.id.target == target) &&
        event.ut <= (encounter ? coverage.encounter_through : coverage.orbit_through);
    if (elapsed(event) || covered) retired_.push_back(event.id.event_serial);
    else current.push_back(event);
  }
  events_ = std::move(current);
  return retired_;
}

std::span<const TrajectoryPath> MapTrajectory::update(
    world::Universe &universe, std::size_t search_steps
) {
  const auto id = universe.controls().active_craft_id();
  const auto committed = universe.sample_live_craft(id);
  auto crafts = universe.crafts();
  const auto active = std::ranges::find_if(crafts, [id](const craft::Craft &craft) {
    return static_cast<world::CraftId>(craft.runtime_id()) == id;
  });
  if (!committed || active == crafts.end() ||
      committed->craft->seed_revision != (*active).seed_revision()) {
    request_.reset();
    sampled_revision_.reset();
    paths_.clear();
    coverage_ = {};
    return {};
  }

  auto &craft = *active;
  const double ut = committed->ut_sec;
  const auto &frames = universe.reference_frames();
  if (!request_ || request_->craft != id || request_->seed_revision != craft.seed_revision() ||
      ut >= request_->refresh_ut) {
    const auto &seed = craft.orbit_state();
    const double mu = frames.frame(seed.frame_id).gravitational_parameter;
    const double period = orbit::geometry(mu, seed).period;
    const bool bound = std::isfinite(period);
    const double end_ut = ut + (bound ? period : open_orbit_window(mu, committed->state));
    const double refresh_ut =
        bound ? std::midpoint(ut, end_ut) : std::numeric_limits<double>::infinity();
    request_ = Request{id, craft.seed_revision(), ut, end_ut, refresh_ut};
    sampled_revision_.reset();
    paths_.clear();
    coverage_ = {};
    if (!std::isfinite(end_ut) || end_ut <= ut) {
      request_.reset();
      return {};
    }
  }

  if (request_->reached_solar_limit) return paths_;

  const double requested_end = std::max(ut, request_->end_ut);
  const auto &forecast = craft.predict_patches(ut, requested_end, search_steps);
  if (forecast.forecast_revision == sampled_revision_) return paths_;

  auto sampled = sample_trajectory_paths(forecast.segments, frames, request_->begin_ut);
  paths_ = std::move(sampled.paths);
  encounter_target_revision_.reset();
  request_->reached_solar_limit = sampled.reached_solar_limit;
  sampled_revision_ = forecast.forecast_revision;

  const auto &coverage = forecast.segments;
  coverage_.orbit_through =
      coverage.endpoint_resolved && coverage.searched_through >= requested_end && !paths_.empty()
          ? paths_.back().samples.back().ut_sec
          : -std::numeric_limits<double>::infinity();
  if (request_->reached_solar_limit || !coverage.endpoint_resolved || coverage.patches.empty() ||
      coverage.searched_through < requested_end)
    return paths_;

  // Extend on the next frame so a visible map makes at most one forecast call per frame.
  const auto &last = coverage.patches.back();
  const double mu = frames.frame(last.orbit.frame_id).gravitational_parameter;
  const double period = orbit::geometry(mu, last.orbit).period;
  double next_end = requested_end;
  if (!std::isfinite(period)) {
    const double elapsed = coverage.searched_through - std::max(last.begin_ut, request_->begin_ut);
    next_end =
        coverage.searched_through + std::max(elapsed, open_orbit_window(mu, last.orbit.state));
  } else if (coverage.patches.size() > 1) {
    // A bound arrival gets a full lap from its entry, even if it arrived near the request end.
    next_end = last.begin_ut + period;
  }
  if (std::isfinite(next_end) && next_end > requested_end) request_->end_ut = next_end;
  return paths_;
}

std::span<const MapEncounter> MapTrajectory::encounters(
    const world::Universe &universe, const std::optional<Focus> &target
) {
  const auto active = universe.controls().active_craft_id();
  if (encounter_target_ != target || encounter_craft_ != active) {
    encounter_target_ = target;
    encounter_craft_ = active;
    encounter_target_revision_.reset();
    encounters_.clear();
  }
  if (!target || *target == Focus{active} || paths_.empty()) {
    coverage_.encounter_through = -std::numeric_limits<double>::infinity();
    return {};
  }

  const auto &frames = universe.reference_frames();
  std::span<const orbit::OrbitPatch> target_patches;
  orbit::OrbitPatch body_patch;
  std::uint64_t revision = 0;
  double verified_end = std::numeric_limits<double>::infinity();
  if (const auto *name = std::get_if<std::string>(&*target)) {
    if (universe.find_body_id(*name)) {
      const auto &frame = frames.frame(universe.frame_id(*name));
      if (frame.orbit_about_parent) {
        constexpr double infinity = std::numeric_limits<double>::infinity();
        body_patch = {*frame.orbit_about_parent, -infinity, infinity};
        target_patches = std::span{&body_patch, 1};
      }
    }
  } else {
    const auto craft_id = std::get<world::CraftId>(*target);
    const auto *craft = universe.find_craft(craft_id);
    const auto committed = universe.sample_live_craft(craft_id);
    if (craft && committed &&
        craft->forecast().source_seed_revision == committed->craft->seed_revision) {
      const auto &forecast = craft->forecast();
      revision = forecast.forecast_revision;
      const auto &coverage = forecast.segments;
      verified_end = coverage.endpoint_resolved
                         ? coverage.searched_through
                         : std::nextafter(coverage.searched_through, -verified_end);
      target_patches = coverage.patches;
    }
  }
  if (target_patches.empty()) {
    encounter_target_revision_.reset();
    coverage_.encounter_through = -std::numeric_limits<double>::infinity();
    return {};
  }
  if (encounter_target_revision_ == revision) return encounters_;

  encounter_target_revision_ = revision;
  encounters_.clear();
  coverage_.encounter_through = std::min(coverage_.orbit_through, verified_end);
  constexpr std::size_t search_steps = 1024;
  for (const auto &path : paths_) {
    if (!path.seed || path.samples.empty()) continue;
    for (const auto &patch : target_patches) {
      if (path.frame != patch.orbit.frame_id) continue;
      const double begin =
          std::max({universe.ut_sec(), path.samples.front().ut_sec, patch.begin_ut});
      const double end = std::min({path.samples.back().ut_sec, patch.end_ut, verified_end});
      if (begin >= end) continue;
      const auto result =
          orbit::closest_approaches(frames, *path.seed, patch.orbit, begin, end, search_steps);
      coverage_.encounter_through =
          result.searched_through < end
              ? std::min(coverage_.encounter_through, result.searched_through)
              : coverage_.encounter_through;
      for (const auto &event : result.encounters) {
        encounters_.push_back(
            {{active, path.frame, OrbitMarkerKind::encounter, 0, target},
             event.first.position,
             event.second.position,
             (event.first.position - event.second.position).length(),
             event.ut,
             {path.samples.front().ut_sec, path.samples.back().ut_sec}}
        );
      }
    }
  }
  std::ranges::sort(encounters_, {}, &MapEncounter::ut_sec);
  return encounters_;
}

CameraState make_map_camera(const world::Universe &universe, Viewport viewport) {
  const auto &frames = universe.reference_frames();
  const auto craft_id = universe.controls().active_craft_id();
  const auto craft = universe.sample_live_craft(craft_id);
  const auto catalog = frames.frames();
  const auto root = std::ranges::find_if(catalog, [](const auto &frame) { return !frame.parent; });
  const auto &primary = craft ? frames.frame(craft->output_frame_id) : *root;
  CameraState camera{craft ? Focus{craft_id} : Focus{primary.name}};
  const double distance = craft ? craft->state.position.length() : 0.0;
  const double radius = universe.body(primary.name).config().radius_meters;
  const int short_side = std::min(viewport.width, viewport.height);
  const double pixels = short_side > 0 ? short_side : 720;
  // fit the primary and craft with padding on the shorter axis
  camera.lens_span_meters *=
      camera.projection(viewport).pixels_per_meter * (2.5 * (radius + distance) / pixels);
  return camera;
}

MapFrame build_map_frame(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    std::span<const TrajectoryPath> trajectories,
    std::span<const BodyOrbitPath> body_orbits,
    std::span<const config::BodyVisualConfig> visuals,
    std::span<const MapEncounter> encounters
) {
  const double ut = universe.ut_sec();
  MapFrame result{
      ut, camera.projection(viewport), camera.position_meters, {}, {viewport, {}, {}, {}}
  };
  const auto &frames = universe.reference_frames();
  result.samples.reserve(universe.bodies().size() + universe.craft_count());

  for (const auto &body : universe.bodies()) {
    const auto frame = universe.frame_id(body.name());
    const auto sample = universe.sample_live_body(body.id(), frame).value();
    result.samples.push_back(
        {body.name(),
         body.name(),
         sample.ut_sec,
         sample.output_frame_id,
         sample.state,
         frames.frame(frame).parent,
         body.config().radius_meters}
    );
  }
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto sample = universe.sample_live_craft(id).value();
    result.samples.push_back(
        {id,
         std::string(craft.name()),
         sample.ut_sec,
         sample.output_frame_id,
         sample.state,
         sample.craft.value().primary_frame_id,
         0.0,
         craft.newtonian().angle_rad()}
    );
  }

  const auto anchor = std::ranges::find(result.samples, camera.anchor(), &MapSample::id);
  if (anchor == result.samples.end()) throw std::invalid_argument("unknown map camera anchor");
  const auto camera_relative = [&](orbit::FrameId frame, Vec2d position, double sample_ut) {
    const auto offset = frames.offset(frame, anchor->frame, sample_ut).position;
    return (offset - anchor->state.position) + position - camera.position_meters;
  };
  result.draw.labels.reserve(result.samples.size());
  for (const auto &sample : result.samples) {
    const auto relative = camera_relative(sample.frame, sample.state.position, sample.ut_sec);
    const auto pixels = result.projection.project(relative);
    if (sample.radius_meters > 0.0) {
      const auto &orbit = universe.body(sample.name).config().orbit;
      const double scale = result.projection.pixels_per_meter;
      result.draw.labels.push_back({sample.id, sample.name, pixels, result.draw.bodies.size()});
      const auto visual = std::ranges::find(visuals, sample.name, &config::BodyVisualConfig::name);
      const auto tint = visual == visuals.end() ? std::nullopt : parse_hex_color(visual->color);
      const Color fallback = sample.primary ? Color{0.14f, 0.32f, 0.52f} : Color{1, 0.675f, 0.265f};
      result.draw.bodies.push_back(
          {pixels,
           sample.radius_meters * scale,
           !sample.primary,
           orbit ? orbit->semimajor_axis_meters * scale : 0.0,
           tint ? tint->srgb_to_linear() : fallback}
      );
      if (sample.primary) {
        const double radius = frames.frame(sample.frame).sphere_of_influence_radius *
                              result.projection.pixels_per_meter;
        const double visibility = soi_visibility(pixels, radius, viewport);
        if (visibility > 0.0)
          result.draw.spheres_of_influence.push_back({pixels, radius, visibility});
      }
    } else {
      if (!sample.name.empty()) result.draw.labels.push_back({sample.id, sample.name, pixels});
      result.draw.craft_symbols.push_back({pixels, sample.heading_rad - camera.orientation_rad});
    }
  }
  result.draw.trajectory_strips.reserve(trajectories.size());
  result.draw.body_orbit_strips.reserve(body_orbits.size());
  for (const auto &orbit : body_orbits) {
    // Body orbits follow the parent's current position, including when it orbits another body.
    const auto origin = camera_relative(orbit.path.frame, {}, ut);
    (void)draw_trajectory_path(
        orbit.path,
        frames,
        orbit.path.frame,
        origin,
        result.projection,
        celestial_line_width_pixels,
        result.draw.body_orbit_strips
    );
    if (result.draw.body_orbit_colors.size() == result.draw.body_orbit_strips.size()) continue;
    const auto &name = frames.frame(orbit.body).name;
    const auto visual = std::ranges::find(visuals, name, &config::BodyVisualConfig::name);
    Color color{0.29f, 0.39f, 0.51f, 1.0f};
    if (visual != visuals.end()) {
      if (const auto tint = parse_hex_color(visual->color)) color = tint->srgb_to_linear();
    }
    result.draw.body_orbit_colors.resize(result.draw.body_orbit_strips.size(), color);
  }
  const auto active = std::ranges::find(
      result.samples, Focus{universe.controls().active_craft_id()}, &MapSample::id
  );
  for (std::size_t i = 0; i < trajectories.size(); ++i) {
    const auto &path = trajectories[i];
    if (path.samples.empty()) continue;
    double start_ut = path.samples.front().ut_sec;
    std::optional<TrajectorySample> live_start;
    // An SOI crossing can interrupt even a bound orbit before the craft returns.
    if (!path.closed && active != result.samples.end() && path.frame == active->frame &&
        start_ut <= active->ut_sec) {
      // Keep the verified samples cached and replace the elapsed portion with the live endpoint.
      if (active->ut_sec >= path.samples.back().ut_sec) continue;
      start_ut = active->ut_sec;
      live_start = TrajectorySample{start_ut, active->state.position};
    }

    // The attachment body stays at its current position. Only motion within
    // that body's frame is evaluated at the forecast time.
    const auto draw_path = [&](orbit::FrameId attachment, Vec2d origin) {
      auto intervals = draw_trajectory_path(
          path,
          frames,
          attachment,
          origin,
          result.projection,
          trajectory_width_pixels,
          result.draw.trajectory_strips,
          live_start
      );
      if (!intervals.empty())
        result.visible_trajectories.push_back({i, attachment, std::move(intervals)});
    };
    const auto &primary = frames.frame(path.frame);
    for (auto parent = primary.parent; parent; parent = frames.frame(*parent).parent) {
      if (std::ranges::any_of(trajectories, [&](const auto &other) {
            return other.frame == *parent && !other.samples.empty();
          }))
        draw_path(*parent, camera_relative(*parent, {}, ut));
    }
    const auto origin = camera_relative(path.frame, {}, ut);
    draw_path(path.frame, origin);

    const auto add_marker = [&](const TrajectoryMarker &marker, const TrajectorySample &sample) {
      const bool apsis =
          marker.kind == OrbitMarkerKind::periapsis || marker.kind == OrbitMarkerKind::apoapsis;
      const auto relative = origin + sample.position_meters;
      auto &draw = result.draw.orbit_markers.emplace_back(
          MapOrbitMarkerDraw{
              marker.kind,
              result.projection.project(relative),
              path.apsis_fade_size_meters * result.projection.pixels_per_meter,
              sample.position_meters.length() - universe.body(primary.name).config().radius_meters,
              sample.ut_sec,
              {universe.controls().active_craft_id(),
               path.frame,
               marker.kind,
               apsis ? path.orbit_epoch : sample.ut_sec}
          }
      );
      draw.id.crossing = marker.crossing;
      draw.forecast_interval = {path.samples.front().ut_sec, path.samples.back().ut_sec};
      draw.recurring = apsis && path.closed;
    };

    // A crossing has one event time but an endpoint on each attached conic.
    if (i > 0) {
      if (const auto *crossing = crossing_at_end(trajectories[i - 1], start_ut))
        add_marker(*crossing, path.samples.front());
    }
    for (const auto &marker : path.markers) {
      const auto &sample = marker.sample;
      if (sample.ut_sec < start_ut) continue;
      const double radius = sample.position_meters.length();
      if (marker.kind == OrbitMarkerKind::periapsis &&
          radius < universe.body(primary.name).config().radius_meters) {
        continue;
      }
      if (marker.kind == OrbitMarkerKind::apoapsis && primary.parent &&
          radius > primary.sphere_of_influence_radius) {
        continue;
      }
      add_marker(marker, sample);
    }
  }
  unsigned number = 0;
  for (const auto &event : encounters) {
    if (event.ut_sec < ut) continue;
    const auto origin = camera_relative(event.id.frame, {}, ut);
    ++number;
    const auto craft = result.projection.project(origin + event.position_meters);
    const auto target = result.projection.project(origin + event.target_position_meters);
    result.draw.approach_connectors.push_back({craft, target, number});
    const auto marker = [&](Vec2d position, bool target_endpoint) {
      auto id = event.id;
      id.target_endpoint = target_endpoint;
      result.draw.orbit_markers.push_back(
          {OrbitMarkerKind::encounter,
           position,
           std::numeric_limits<double>::infinity(),
           event.separation_meters,
           event.ut_sec,
           id,
           MapNameState::hidden,
           0,
           number,
           event.forecast_interval}
      );
    };
    marker(craft, false);
    marker(target, true);
  }
  return result;
}

} // namespace flop::view
