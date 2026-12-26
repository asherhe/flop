#include "flop/view/map_scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "flop/orbit/prediction/encounter.hpp"
#include "flop/view/map_sweep.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/text_format.hpp"
#include "flop/view/trajectory_mesh.hpp"

namespace flop::view {
namespace {

constexpr double trajectory_width_pixels = 3.0;
constexpr double lookback_length_pixels = 48.0;
constexpr double celestial_line_width_pixels = 2.0;
constexpr double zoom_out_fade_start_pixels = 24.0;
constexpr double zoom_out_fade_end_pixels = 8.0;
constexpr double parent_frame_reveal_start = 0.8;
constexpr double parent_frame_reveal_end = 1.5;
constexpr double forecast_refresh_laps = 0.125;

enum class ApproachDisplay { separate, group, hide_later };

ApproachDisplay approach_display(const MapEncounter &first, const MapEncounter &second) {
  const auto &a = first.target_orbit_point;
  const auto &b = second.target_orbit_point;
  if (!a || !b || first.id.origin_id != second.id.origin_id ||
      first.id.target != second.id.target ||
      first.id.maneuver_source != second.id.maneuver_source ||
      first.forecast_interval.begin_ut != second.forecast_interval.begin_ut ||
      a->primary != b->primary || a->epoch != b->epoch || !first.craft_period ||
      first.craft_period != second.craft_period)
    return ApproachDisplay::separate;

  const double laps = (second.ut_sec - first.ut_sec) / *first.craft_period;
  if (laps > 1.5) return ApproachDisplay::separate;
  if (laps > 0.5) return ApproachDisplay::hide_later;

  constexpr double orbit_fraction = 0.02;
  constexpr double miss_fraction = 0.05;
  const auto nearby = [orbit_fraction](Vec2d first_point, Vec2d second_point) {
    const double radius = std::min(first_point.length(), second_point.length());
    return radius > 0 && (first_point - second_point).length() <= orbit_fraction * radius;
  };
  const bool nearby_pass =
      nearby(first.position_meters, second.position_meters) &&
      nearby(a->position_meters, b->position_meters) &&
      std::abs(first.separation_meters - second.separation_meters) <=
          miss_fraction * std::min(first.separation_meters, second.separation_meters);
  return nearby_pass ? ApproachDisplay::group : ApproachDisplay::separate;
}

double smoothstep(double low, double high, double value) {
  const double t = std::clamp((value - low) / (high - low), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

struct ProjectedSoi {
  orbit::OriginId origin_id;
  std::optional<orbit::OriginId> parent;
  Vec2d center;
  double radius;
  double surface_radius;
};

PixelRect clip_to_soi(PixelRect bounds, const ProjectedSoi &soi) {
  if (!is_finite(soi.center) || !std::isfinite(soi.radius) || soi.radius <= 0) return {};
  const auto left = double(bounds.x);
  const auto top = double(bounds.y);
  const auto right = left + bounds.width;
  const auto bottom = top + bounds.height;
  const Vec2d nearest{std::clamp(soi.center.x, left, right), std::clamp(soi.center.y, top, bottom)};
  if ((nearest - soi.center).length() >= soi.radius) return {};
  const int x = static_cast<int>(std::max(left, std::floor(soi.center.x - soi.radius)));
  const int y = static_cast<int>(std::max(top, std::floor(soi.center.y - soi.radius)));
  return {
      x,
      y,
      static_cast<int>(std::min(right, std::ceil(soi.center.x + soi.radius))) - x,
      static_cast<int>(std::min(bottom, std::ceil(soi.center.y + soi.radius))) - y,
  };
}

void extract_polar_grids(
    std::span<const ProjectedSoi> sois,
    const OrthographicProjection &projection,
    PixelRect crop,
    std::vector<PolarGridRegion> &grids
) {
  if (crop.width <= 0 || crop.height <= 0) return;
  std::unordered_map<orbit::OriginId, std::vector<const ProjectedSoi *>> children;
  const ProjectedSoi *root = nullptr;
  for (const auto &soi : sois) {
    if (soi.parent) children[*soi.parent].push_back(&soi);
    else root = &soi;
  }
  if (!root) return;

  const auto append = [&](const auto &self,
                          const ProjectedSoi &soi,
                          PixelRect bounds,
                          std::optional<std::size_t> parent) -> void {
    if (parent) bounds = clip_to_soi(bounds, soi);
    if (bounds.width <= 0 || bounds.height <= 0) return;
    const auto found = children.find(soi.origin_id);
    double radius = polar_grid_radius(soi.center, bounds);
    if (parent) radius = std::min(radius, soi.radius);
    if (parent || found != children.end()) {
      constexpr int samples_per_axis = 5;
      double sum_squared = 0;
      int count = 0;
      for (int y = 0; y < samples_per_axis; ++y) {
        for (int x = 0; x < samples_per_axis; ++x) {
          const Vec2d point{
              bounds.x + (x + 0.5) * bounds.width / samples_per_axis,
              bounds.y + (y + 0.5) * bounds.height / samples_per_axis,
          };
          const auto offset = point - soi.center;
          if (parent && offset.length() >= soi.radius) continue;
          auto ancestor = parent;
          while (ancestor && grids[*ancestor].parent) {
            const auto &region = grids[*ancestor];
            if ((point - region.grid.center_pixels).length() >= region.soi_radius_pixels) break;
            ancestor = region.parent;
          }
          if (ancestor && grids[*ancestor].parent) continue;
          if (found != children.end() && std::ranges::any_of(found->second, [&](const auto *child) {
                return (point - child->center).length() < child->radius;
              }))
            continue;
          sum_squared += offset.dot(offset);
          ++count;
        }
      }
      if (count) radius = std::sqrt(sum_squared / count);
    }
    const auto index = grids.size();
    grids.push_back(
        {soi.origin_id, make_polar_grid(soi.center, projection, radius), bounds, soi.radius, parent}
    );
    grids.back().grid.surface_radius_pixels = soi.surface_radius;
    if (found != children.end())
      for (const auto *child : found->second)
        self(self, *child, bounds, index);
  };
  append(append, *root, crop, std::nullopt);
}

void append_lookback(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &live,
    Vec2d origin,
    const OrthographicProjection &projection,
    float opacity,
    std::optional<double> sweep_position,
    std::vector<MapOrbitStripDraw> &strips
) {
  if (opacity == 0) return;
  const auto craft_position = projection.project(origin + live.state.position);
  const double margin = lookback_length_pixels + trajectory_padding(trajectory_width_pixels);
  if (!clip_chord(craft_position, craft_position, projection.viewport, margin)) return;
  const auto samples = sample_trajectory_lookback(
      origins, live, lookback_length_pixels / projection.pixels_per_meter
  );
  if (samples.size() < 2) return;

  std::vector<Vec2d> points;
  std::vector<double> distances;
  points.reserve(samples.size());
  distances.reserve(samples.size());
  double distance = 0;
  for (const auto &sample : samples) {
    const auto point = projection.project(origin + sample.position_meters);
    if (!points.empty()) distance += (point - points.back()).length();
    points.push_back(point);
    distances.push_back(distance);
  }
  if (!(distance > 0)) return;
  auto mesh = build_trajectory_mesh(
      std::move(points), std::move(distances), trajectory_width_pixels, false
  );
  if (mesh.vertices.empty()) return;
  auto color = craft_trajectory_color.srgb_to_linear();
  color.a = opacity;
  MapOrbitStripDraw strip{std::move(mesh.vertices), color};
  strip.vertex_opacity.reserve(mesh.values.size());
  for (const double along : mesh.values)
    strip.vertex_opacity.push_back(static_cast<float>(smoothstep(0, distance, along)));
  // The lookback shares the live endpoint's brightness without taking sweep time.
  if (sweep_position)
    strip.sweep.assign(strip.vertices.size(), static_cast<float>(*sweep_position));
  strips.push_back(std::move(strip));
}

// Celestial orbits fade out once they are too small to read. Measure the whole
// orbit so a camera pan does not fade it when only a short chord is visible.
double body_orbit_extent_pixels(
    const TrajectoryPath &path, const orbit::OriginHierarchy &origins, double pixels_per_meter
) {
  if (path.samples.empty()) return 0;
  if (path.closed && path.seed) {
    const auto shape =
        orbit::geometry(origins.origin(path.origin_id).gravitational_parameter, *path.seed);
    return (shape.periapsis + shape.apoapsis) * pixels_per_meter;
  }
  Vec2d min = path.samples.front().position_meters;
  Vec2d max = min;
  for (const auto &sample : path.samples) {
    min = {std::min(min.x, sample.position_meters.x), std::min(min.y, sample.position_meters.y)};
    max = {std::max(max.x, sample.position_meters.x), std::max(max.y, sample.position_meters.y)};
  }
  return (max - min).length() * pixels_per_meter;
}

// One when the viewport sits snugly inside the SOI, zero once enough space
// beyond its boundary is visible for the parent frame to matter. Measured to the
// farthest viewport point, so a centered view reveals at 0.8 to 1.5 SOI radii of
// half-diagonal and panning toward the boundary reveals sooner.
double soi_containment(Vec2d center, double radius, Viewport viewport) {
  const auto [width, height] = viewport;
  if (width <= 0 || height <= 0 || !is_finite(center) || !std::isfinite(radius) || radius <= 0)
    return 0;
  const double far_x = std::max(center.x, width - center.x);
  const double far_y = std::max(center.y, height - center.y);
  return 1 -
         smoothstep(
             parent_frame_reveal_start, parent_frame_reveal_end, std::hypot(far_x, far_y) / radius
         );
}
double open_orbit_window(double mu, const orbit::StateVectors &state) {
  const double radius = state.position.length();
  const double speed = std::max(state.velocity.length(), std::sqrt(mu / radius));
  return radius / speed;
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

double open_orbit_end(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &seed,
    const orbit::StateVectors &live,
    double ut
) {
  const auto &primary = origins.origin(seed.origin_id);
  const double mu = primary.gravitational_parameter;
  const double radius =
      primary.parent ? primary.sphere_of_influence_radius : solar_display_radius(origins, primary);
  if (std::isfinite(radius) && radius > 0) {
    // pick the request horizon analytically. the patch forecast still verifies all SOI crossings.
    const auto exit =
        orbit::first_radius_exit(mu, seed, radius, ut, std::numeric_limits<double>::max(), 0);
    if (exit.crossing_ut && *exit.crossing_ut > ut) return *exit.crossing_ut;
  }
  return ut + open_orbit_window(mu, live);
}

double trajectory_forecast_end(
    const orbit::OriginHierarchy &origins, const orbit::OrbitState &seed, double begin_ut
) {
  const auto &primary = origins.origin(seed.origin_id);
  const double mu = primary.gravitational_parameter;
  const auto shape = orbit::geometry(mu, seed);
  const double period = shape.period;
  if (!std::isfinite(period)) {
    const auto state = orbit::UniversalPropagator(mu, seed).state_at(begin_ut);
    return open_orbit_end(origins, seed, state, begin_ut);
  }
  const double end_ut = begin_ut + period;
  if (primary.parent && std::isfinite(end_ut) && end_ut > begin_ut) {
    const auto escape = orbit::first_soi_escape(origins, seed, begin_ut, end_ut, 0);
    if (escape.crossing_ut && *escape.crossing_ut > begin_ut) return *escape.crossing_ut;
  }
  return end_ut;
}

double extend_arrival_horizon(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitPatchSegments &coverage,
    double begin_ut,
    double end_ut
) {
  const auto &patches = coverage.patches;
  if (patches.size() < 2 || patches[1].begin_ut < begin_ut || patches[1].begin_ut > end_ut)
    return end_ut;

  const auto &arrival = patches[1];
  double outcome_end = trajectory_forecast_end(origins, arrival.orbit, arrival.begin_ut);
  if (!std::isfinite(outcome_end)) return end_ut;
  std::size_t outcome = 1;
  // A flyby includes the outbound crossing back into the original primary and
  // a pass on the resulting orbit. A different encounter starts a new story.
  if (patches.size() > 2 && patches[2].begin_ut <= outcome_end &&
      origins.origin(arrival.orbit.origin_id).parent == patches.front().orbit.origin_id &&
      patches[2].orbit.origin_id == patches.front().orbit.origin_id) {
    outcome = 2;
    outcome_end = trajectory_forecast_end(origins, patches[2].orbit, patches[2].begin_ut);
    if (!std::isfinite(outcome_end)) return end_ut;
  }

  if (patches.size() > outcome + 1 && patches[outcome + 1].begin_ut <= outcome_end) {
    const auto &next = patches[outcome + 1];
    // Preserve the escape marker when the outcome itself leaves this primary.
    if (origins.origin(patches[outcome].orbit.origin_id).parent == next.orbit.origin_id)
      return next.begin_ut;
    return std::nextafter(next.begin_ut, patches[outcome].begin_ut);
  }
  return outcome_end;
}

std::span<const std::uint64_t> MapMarkerTracker::update(
    std::span<MapOrbitMarkerDraw> markers,
    double ut,
    world::CraftId active,
    const std::optional<Focus> &target,
    MapForecastCoverage coverage
) {
  const auto same_relationship = [](const OrbitMarkerId &a, const OrbitMarkerId &b) {
    return a.craft == b.craft && a.kind == b.kind && a.target == b.target &&
           a.preview == b.preview && a.producing_node() == b.producing_node() &&
           (a.crossing || b.crossing ? a.crossing == b.crossing : a.origin_id == b.origin_id);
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
    const world::Universe &universe, world::CraftId id, std::size_t search_steps
) {
  const auto committed = universe.sample_live_craft(id);
  const auto *active = universe.find_craft(id);
  if (!committed || !active || universe.landed_state(id) ||
      committed->craft->seed_revision != active->seed_revision()) {
    forecast_ = {};
    request_.reset();
    sampled_revision_.reset();
    paths_.clear();
    coverage_ = {};
    return {};
  }

  auto &craft = *active;
  const double ut = committed->ut_sec;
  const auto &origins = universe.orbital_origins();
  if (!request_ || request_->craft != id || request_->seed_revision != craft.seed_revision() ||
      ut >= request_->refresh_ut) {
    if (!request_ || request_->craft != id || request_->seed_revision != craft.seed_revision())
      forecast_ = {};
    const auto &seed = craft.orbit_state();
    const double mu = origins.origin(seed.origin_id).gravitational_parameter;
    const double period = orbit::geometry(mu, seed).period;
    const double end_ut = trajectory_forecast_end(origins, seed, ut);
    double refresh_ut = std::numeric_limits<double>::infinity();
    if (std::isfinite(period)) refresh_ut = ut + forecast_refresh_laps * period;
    else if (
        const auto &primary = origins.origin(seed.origin_id);
        !primary.parent && !(solar_display_radius(origins, primary) > 0)
    )
      refresh_ut = std::midpoint(ut, end_ut);
    request_ = Request{id, craft.seed_revision(), ut, end_ut, refresh_ut};
    sampled_revision_.reset();
    encounters_.invalidate();
    paths_.clear();
    coverage_ = {};
    if (!std::isfinite(end_ut) || end_ut <= ut) {
      request_.reset();
      return {};
    }
  }

  if (request_->reached_solar_limit &&
      (paths_.empty() || !std::ranges::any_of(paths_, &TrajectoryPath::atmospheric)))
    return paths_;

  for (std::size_t pass = 0; pass < map_forecast_horizon_passes; ++pass) {
    const double requested_end = std::max(ut, request_->end_ut);
    if (!forecast_.source_seed_revision) {
      forecast_.segments =
          orbit::build_patches(origins, craft.orbit_state(), ut, requested_end, search_steps);
      forecast_.source_seed_revision = craft.seed_revision();
      ++forecast_.forecast_revision;
    } else if (orbit::extend_patches(origins, forecast_.segments, requested_end, search_steps)) {
      ++forecast_.forecast_revision;
    }
    const auto &forecast = forecast_;
    const double next_end =
        extend_arrival_horizon(origins, forecast.segments, request_->begin_ut, requested_end);
    request_->end_ut = next_end;
    if (next_end <= requested_end) break;
  }

  const auto &forecast = forecast_;
  search_steps_ = search_steps;
  const auto prediction =
      universe.predict_atmosphere(id, forecast.segments, request_->end_ut, search_steps);
  const auto &atmospheric = *prediction;
  if (atmospheric.status != world::AtmosphericPredictionStatus::no_passage) {
    if (!paths_.empty() && sampled_prediction_.lock() == prediction) return paths_;
    sampled_prediction_ = prediction;
    auto incoming = sample_trajectory_paths(atmospheric.incoming, origins, ut);
    paths_ = std::move(incoming.paths);
    const auto &passage = atmospheric.passage;
    if (passage.size() >= 2) {
      auto &path = paths_.emplace_back(
          TrajectoryPath{.origin_id = passage.front().origin_id, .samples = {}, .closed = false}
      );
      path.orbit_epoch = passage.front().epoch;
      path.verified_end_ut = passage.back().epoch;
      path.atmospheric = true;
      path.samples.reserve(passage.size());
      for (const auto &point : passage)
        path.samples.push_back({point.epoch, point.state.position});
      auto outgoing = sample_trajectory_paths(atmospheric.outgoing, origins, passage.back().epoch);
      std::ranges::move(outgoing.paths, std::back_inserter(paths_));
    }
    coverage_.orbit_through =
        paths_.empty() ? -std::numeric_limits<double>::infinity() : paths_.back().verified_end_ut;
    coverage_.orbit_limited = !atmospheric.outgoing.patch_at(request_->end_ut);
    sampled_revision_.reset();
    encounters_.invalidate();
    return paths_;
  }
  sampled_prediction_.reset();
  if (forecast.forecast_revision == sampled_revision_) return paths_;
  auto sampled =
      sample_trajectory_paths(forecast.segments, origins, request_->begin_ut, request_->end_ut);
  paths_ = std::move(sampled.paths);
  encounters_.invalidate();
  request_->reached_solar_limit = sampled.reached_solar_limit;
  sampled_revision_ = forecast.forecast_revision;
  coverage_.orbit_through =
      paths_.empty() ? -std::numeric_limits<double>::infinity() : paths_.back().verified_end_ut;
  coverage_.orbit_limited =
      !request_->reached_solar_limit && !forecast.segments.patch_at(request_->end_ut);
  return paths_;
}

std::span<const MapEncounter> MapTrajectory::encounters(
    const world::Universe &universe, const std::optional<Focus> &target
) {
  const auto subject = request_ ? request_->craft : world::CraftId::invalid;
  auto prediction = sampled_prediction_.lock();
  if (!prediction && request_ && std::ranges::any_of(paths_, &TrajectoryPath::atmospheric))
    prediction =
        universe.predict_atmosphere(subject, forecast_.segments, request_->end_ut, search_steps_);
  const auto passage = prediction ? std::span<const orbit::OrbitState>{prediction->passage}
                                  : std::span<const orbit::OrbitState>{};
  const auto encounters = encounters_.update(
      universe,
      subject,
      target,
      paths_,
      coverage_.orbit_through,
      MapEncounterForecast::default_search_steps,
      passage
  );
  coverage_.encounter_through = encounters_.searched_through();
  coverage_.encounter_limited =
      target && *target != Focus{subject} && coverage_.encounter_through < coverage_.orbit_through;
  return encounters;
}

std::span<const MapEncounter> MapEncounterForecast::update(
    const world::Universe &universe,
    world::CraftId active,
    const std::optional<Focus> &target,
    std::span<const TrajectoryPath> paths,
    double orbit_through,
    std::size_t search_steps,
    std::span<const orbit::OrbitState> passage
) {
  if (target_ != target || craft_ != active) {
    target_ = target;
    craft_ = active;
    target_revision_.reset();
    target_forecast_.reset();
    encounters_.clear();
  }
  if (!target || *target == Focus{active} || paths.empty()) {
    invalidate();
    searched_through_ = -std::numeric_limits<double>::infinity();
    return {};
  }

  const auto &origins = universe.orbital_origins();
  const double now = universe.ut_sec();
  std::vector<world::EncounterInterval> target_intervals;
  std::shared_ptr<const world::AtmosphericPrediction> target_prediction;
  std::optional<orbit::OriginId> body_frame;
  std::uint64_t revision = 0;
  double verified_end = std::numeric_limits<double>::infinity();
  if (const auto *name = std::get_if<std::string>(&*target)) {
    if (universe.find_body_id(*name)) {
      body_frame = universe.origin_id(*name);
    }
  } else {
    const auto craft_id = std::get<world::CraftId>(*target);
    const auto *craft = universe.find_craft(craft_id);
    const auto committed = universe.sample_live_craft(craft_id);
    if (craft && committed && !universe.landed_state(craft_id) &&
        craft->seed_revision() == committed->craft->seed_revision) {
      revision = committed->craft->seed_revision;
      double horizon = now;
      for (const auto &path : paths) {
        if ((path.seed || path.atmospheric) && !path.samples.empty()) {
          horizon = std::max({horizon, path.samples.back().ut_sec, path.verified_end_ut});
        }
      }
      // Forecast the target through the visible paths, even when its live
      // forecast contains only the last physics tick or is still empty.
      if (target_forecast_ && (target_forecast_->seed_revision != revision ||
                               target_forecast_->segments.searched_through < now)) {
        target_forecast_.reset();
      }
      try {
        if (target_forecast_) {
          (void)orbit::extend_patches(origins, target_forecast_->segments, horizon, search_steps);
        } else {
          target_forecast_ = TargetForecast{
              revision,
              orbit::build_patches(origins, craft->orbit_state(), now, horizon, search_steps)
          };
        }
      } catch (const std::domain_error &) {
        // A failed search leaves any previous verified prefix usable.
      } catch (const std::runtime_error &) {
        // A failed search leaves any previous verified prefix usable.
      }
      if (target_forecast_) {
        const auto &coverage = target_forecast_->segments;
        target_prediction = universe.predict_atmosphere(craft_id, coverage, horizon, search_steps);
        target_intervals = target_prediction->encounter_intervals(coverage);
        if (!target_intervals.empty()) verified_end = target_intervals.back().end_ut_sec;
        if (target_prediction->status != world::AtmosphericPredictionStatus::no_passage) {
          if (target_prediction_ != target_prediction) invalidate();
          target_prediction_ = target_prediction;
        } else if (target_prediction_) {
          invalidate();
          target_prediction_.reset();
        }
      }
    }
  }
  if (target_intervals.empty() && !body_frame) {
    target_revision_.reset();
    searched_through_ = -std::numeric_limits<double>::infinity();
    return {};
  }
  std::erase_if(encounters_, [=](const MapEncounter &event) { return event.ut_sec < now; });
  if (target_revision_ != revision) {
    encounters_.clear();
    resume_ut_ = now;
  }
  const double resume = std::max(now, resume_ut_);
  if (resume >= verified_end) {
    target_revision_ = revision;
    searched_through_ = std::min(orbit_through, verified_end);
    return encounters_;
  }
  std::optional<double> continuation;
  std::vector<MapEncounter> batch;
  for (const auto &path : paths) {
    // The path's primary is already represented by the radial apsis markers.
    if ((!path.seed && (!path.atmospheric || passage.empty())) || path.samples.empty() ||
        path.origin_id == body_frame)
      continue;
    const orbit::EncounterArc subject = path.atmospheric
                                            ? orbit::EncounterArc{passage.front(), passage}
                                            : orbit::EncounterArc{*path.seed};

    const auto mu = origins.origin(path.origin_id).gravitational_parameter;
    const double period = path.seed ? orbit::geometry(mu, *path.seed).period : 0;
    const double verified_path_end = std::max(path.samples.back().ut_sec, path.verified_end_ut);
    const auto collect = [&](const orbit::EncounterSearchResult &result,
                             double end,
                             const orbit::OrbitState *target_seed) {
      if (result.searched_through < end) {
        continuation = std::min(continuation.value_or(end), result.searched_through);
      }
      for (const auto &event : result.encounters) {
        batch.push_back(
            {{active, path.origin_id, OrbitMarkerKind::encounter, 0, target},
             event.first.position,
             event.second.position,
             (event.first.position - event.second.position).length(),
             event.ut,
             {path.samples.front().ut_sec, verified_path_end}}
        );
        auto &encounter = batch.back();
        encounter.id.maneuver_source = path.maneuver_source;
        if (std::isfinite(period) && period > 0) encounter.craft_period = period;
        if (target_seed) {
          const auto position =
              target_seed->origin_id == path.origin_id
                  ? event.second.position
                  : orbit::sample_conic(origins, *target_seed, event.ut).state.position;
          encounter.target_orbit_point =
              MapEncounter::TargetOrbitPoint{target_seed->origin_id, target_seed->epoch, position};
        }
      }
    };

    const double path_begin = std::max(resume, path.samples.front().ut_sec);
    const double path_end = std::min(verified_path_end, verified_end);
    if (body_frame) {
      if (path_begin < path_end) {
        const auto &target_orbit = origins.origin(*body_frame).orbit_about_parent;
        collect(
            orbit::search_encounter_arcs(
                origins,
                subject,
                {{path_begin, {}, *body_frame}, {}, 0.0},
                path_begin,
                path_end,
                search_steps
            ),
            path_end,
            target_orbit ? &*target_orbit : nullptr
        );
      }
      continue;
    }
    for (const auto &interval : target_intervals) {
      const double begin = std::max(path_begin, interval.begin_ut_sec);
      const double end = std::min(path_end, interval.end_ut_sec);
      if (begin < end) {
        collect(
            orbit::search_encounter_arcs(origins, subject, interval.arc, begin, end, search_steps),
            end,
            interval.arc.samples.empty() ? &interval.arc.seed : nullptr
        );
      }
    }
  }
  // Commit events through the common frontier so the next slice owns
  // the remaining times without duplicating a comparison's later events.
  if (continuation) {
    std::erase_if(batch, [&](const MapEncounter &event) { return event.ut_sec > *continuation; });
  }
  std::ranges::sort(batch, {}, &MapEncounter::ut_sec);
  encounters_.insert(encounters_.end(), batch.begin(), batch.end());
  target_revision_ = revision;
  // A target can gain coverage without reseeding. Keep the comparison
  // frontier so later updates search only its newly available interval.
  resume_ut_ = continuation.value_or(verified_end);
  searched_through_ = std::min(orbit_through, resume_ut_);
  return encounters_;
}

camera::State make_map_camera(const world::Universe &universe, world::CraftId craft_id) {
  const auto &origins = universe.orbital_origins();
  const auto craft = universe.sample_live_craft(craft_id);
  const auto catalog = origins.origins();
  const auto root = std::ranges::find_if(catalog, [](const auto &frame) { return !frame.parent; });
  const auto &primary = craft ? origins.origin(craft->output_origin_id) : *root;
  camera::State camera{craft ? Focus{craft_id} : Focus{primary.name}};
  const double distance = craft ? craft->state.position.length() : 0.0;
  const double radius = universe.body(primary.name).config().radius_meters;
  // fit the primary and craft with padding on the shorter axis
  camera.lens_span_meters = camera::State::clamp_span(2.5 * (radius + distance), ViewMode::map);
  return camera;
}

MapViewSnapshot build_map_view(const MapBuildInputs &inputs) {
  auto
      [universe,
       subject,
       camera,
       viewport,
       trajectories,
       body_orbits,
       visuals,
       encounters,
       layout,
       maneuver_preview,
       preview_encounters,
       time_edit_paths,
       other_routes] = inputs;
  const double ut = universe.ut_sec();
  auto projection = camera.projection(viewport);
  const auto crop = layout ? layout->source : PixelRect{0, 0, viewport.width, viewport.height};
  if (layout) projection.pixels_per_meter *= layout->projection_scale;
  const Vec2d crop_origin{double(crop.x), double(crop.y)};
  const Viewport crop_extent{crop.width, crop.height};
  MapViewSnapshot result{ut, projection, camera.world_offset(universe), {}, {viewport, {}, {}, {}}};
  const auto &origins = universe.orbital_origins();
  result.samples.reserve(universe.bodies().size() + universe.craft_count());

  for (const auto &body : universe.bodies()) {
    const auto frame = universe.origin_id(body.name());
    const auto sample = universe.sample_live_body(body.id(), frame).value();
    result.samples.push_back(
        {body.name(),
         body.name(),
         sample.ut_sec,
         sample.output_origin_id,
         sample.state,
         origins.origin(frame).parent,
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
         sample.output_origin_id,
         sample.state,
         sample.craft.value().primary_origin_id,
         0.0,
         craft.newtonian().angle_rad()}
    );
  }

  const auto anchor = std::ranges::find(result.samples, camera.anchor(), &MapSample::id);
  if (anchor == result.samples.end()) throw std::invalid_argument("unknown map camera anchor");
  const auto root =
      std::ranges::find_if(result.samples, [](const MapSample &sample) { return !sample.primary; });
  const auto camera_relative = [&](orbit::OriginId frame, Vec2d position, double sample_ut) {
    const auto offset = origins.offset(frame, anchor->origin_id, sample_ut).position;
    return (offset - anchor->state.position) + position - result.camera_position_meters;
  };
  const auto active = std::ranges::find(result.samples, Focus{subject}, &MapSample::id);
  // A route only answers to SOIs it enters, plus the craft's current primary.
  const auto on_route =
      [&](orbit::OriginId frame, const MapSample *owner, std::span<const TrajectoryPath> paths) {
        return (owner && owner->origin_id == frame) ||
               std::ranges::any_of(paths, [&](const auto &path) {
                 return path.origin_id == frame && !path.samples.empty();
               });
      };
  struct SoiContainment {
    orbit::OriginId body;
    double containment;
  };
  std::vector<SoiContainment> containments;
  for (const auto &frame : origins.origins()) {
    if (!frame.parent) continue;
    const double containment = soi_containment(
        result.projection.project(camera_relative(frame.id, {}, ut)) - crop_origin,
        frame.sphere_of_influence_radius * result.projection.pixels_per_meter,
        crop_extent
    );
    if (containment > 0) containments.push_back({frame.id, containment});
  }
  const auto nested_below = [&](orbit::OriginId body, orbit::OriginId ancestor) {
    for (auto parent = origins.origin(body).parent; parent;
         parent = origins.origin(*parent).parent) {
      if (*parent == ancestor) return true;
    }
    return false;
  };
  // Lines placed in a frame fade while the viewport sits inside a smaller SOI
  // nested below it. Zooming in never fades a line in the innermost frame.
  const auto context_visibility = [&](orbit::OriginId attachment,
                                      const MapSample *owner = nullptr,
                                      std::span<const TrajectoryPath> paths = {}) {
    double visibility = 1;
    for (const auto &soi : containments) {
      if ((paths.empty() || on_route(soi.body, owner, paths)) && nested_below(soi.body, attachment))
        visibility *= 1 - soi.containment;
    }
    return static_cast<float>(visibility);
  };
  result.draw.labels.reserve(result.samples.size());
  std::vector<ProjectedSoi> projected_sois;
  projected_sois.reserve(universe.bodies().size());
  for (const auto &sample : result.samples) {
    const auto relative = camera_relative(sample.origin_id, sample.state.position, sample.ut_sec);
    const auto pixels = result.projection.project(relative);
    if (const auto *id = std::get_if<world::CraftId>(&sample.id))
      result.craft_pixels.emplace_back(*id, pixels);
    if (sample.radius_meters > 0.0) {
      const auto &orbit = universe.body(sample.name).config().orbit;
      const double scale = result.projection.pixels_per_meter;
      result.draw.labels.push_back({sample.id, sample.name, pixels, result.draw.bodies.size()});
      const auto visual = std::ranges::find(visuals, sample.name, &config::BodyVisualConfig::name);
      const auto tint = visual == visuals.end() ? std::nullopt : parse_hex_color(visual->color);
      const Color fallback = sample.primary ? Color{0.14f, 0.32f, 0.52f} : Color{1, 0.675f, 0.265f};
      Sunlight sunlight;
      if (sample.primary) {
        const auto offset = origins.offset(root->origin_id, sample.origin_id, ut).position;
        sunlight = compute_sunlight(offset.rotate(-camera.orientation_rad));
      }
      const double spin = universe.body(sample.name).rotation().angle_rad(ut);
      result.draw.bodies.push_back(
          {.center_pixels = pixels,
           .radius_pixels = sample.radius_meters * scale,
           .root = !sample.primary,
           .semimajor_axis_pixels = orbit ? orbit->semimajor_axis_meters * scale : 0.0,
           .color = tint ? tint->srgb_to_linear() : fallback,
           .name = sample.name,
           .sun_direction = {sunlight.direction[0], sunlight.direction[1]},
           .surface_angle_rad = spin - camera.orientation_rad,
           .sun_intensity = sunlight.color[0],
           .radius_meters = sample.radius_meters}
      );
      const double radius =
          sample.primary ? origins.origin(sample.origin_id).sphere_of_influence_radius * scale
                         : 0.0;
      projected_sois.push_back(
          {sample.origin_id, sample.primary, pixels, radius, sample.radius_meters * scale}
      );
      if (sample.primary) {
        const double visibility = soi_visibility(pixels - crop_origin, radius, crop_extent);
        if (visibility > 0.0)
          result.draw.spheres_of_influence.push_back({pixels, radius, visibility});
      }
    } else {
      if (!sample.name.empty()) result.draw.labels.push_back({sample.id, sample.name, pixels});
      result.draw.craft_symbols.push_back({pixels, sample.heading_rad - camera.orientation_rad});
    }
  }
  extract_polar_grids(projected_sois, projection, crop, result.draw.polar_grids);
  result.draw.trajectory_strips.reserve(trajectories.size());
  result.draw.body_orbit_strips.reserve(body_orbits.size());
  std::vector<std::vector<Vec2d>> strips;
  const auto append_strips = [&](std::vector<MapOrbitStripDraw> &draws, Color color) {
    for (auto &strip : strips)
      draws.push_back({std::move(strip), color});
    strips.clear();
  };
  for (const auto &orbit : body_orbits) {
    // Body orbits follow the parent's current position, including when it orbits another body.
    const auto origin = camera_relative(orbit.path.origin_id, {}, ut);
    const auto &name = origins.origin(orbit.body).name;
    const double extent =
        body_orbit_extent_pixels(orbit.path, origins, result.projection.pixels_per_meter);
    const float opacity =
        context_visibility(orbit.path.origin_id) *
        static_cast<float>(
            smoothstep(zoom_out_fade_end_pixels, zoom_out_fade_start_pixels, extent)
        );
    if (opacity == 0) continue;
    (void)draw_trajectory_path(
        orbit.path,
        origins,
        orbit.path.origin_id,
        origin,
        result.projection,
        celestial_line_width_pixels,
        strips
    );
    if (strips.empty()) continue;
    const auto visual = std::ranges::find(visuals, name, &config::BodyVisualConfig::name);
    auto color = Color{0.29f, 0.39f, 0.51f, 1.0f}.srgb_to_linear();
    if (visual != visuals.end()) {
      if (const auto tint = parse_hex_color(visual->color)) color = tint->srgb_to_linear();
    }
    color.a = opacity;
    append_strips(result.draw.body_orbit_strips, color);
  }
  const auto end_opacity = [](const TrajectoryPath &path, double ut) {
    return path.fade_out_begin_ut
               ? static_cast<float>(
                     1 - smoothstep(*path.fade_out_begin_ut, path.samples.back().ut_sec, ut)
                 )
               : 1.0f;
  };
  std::vector<std::vector<double>> strip_times;
  const auto dash_trajectory_strip =
      [&](MapOrbitStripDraw &strip, const TrajectoryPath &path, const std::vector<double> &times) {
        constexpr double dash_length = 12;
        constexpr double gap_length = 6;
        std::vector<Vec2d> vertices;
        std::vector<float> alphas;
        double remaining = dash_length;
        bool in_dash = true;
        bool starts_dash = true;
        for (std::size_t i = 2; i < strip.vertices.size(); i += 2) {
          const auto first = (strip.vertices[i - 2] + strip.vertices[i - 1]) / 2;
          const auto last = (strip.vertices[i] + strip.vertices[i + 1]) / 2;
          const auto length = (last - first).length();
          if (!(length > 0)) continue;
          const auto append_pair = [&](double distance, bool restart) {
            const double fraction = distance / length;
            const auto left =
                strip.vertices[i - 2] + (strip.vertices[i] - strip.vertices[i - 2]) * fraction;
            const auto right =
                strip.vertices[i - 1] + (strip.vertices[i + 1] - strip.vertices[i - 1]) * fraction;
            const auto alpha = end_opacity(path, std::lerp(times[i - 2], times[i], fraction));
            if (restart && !vertices.empty()) {
              vertices.push_back(vertices.back());
              vertices.push_back(left);
              alphas.push_back(alphas.back());
              alphas.push_back(alpha);
            }
            vertices.insert(vertices.end(), {left, right});
            alphas.insert(alphas.end(), 2, alpha);
          };
          double distance = 0;
          while (distance < length) {
            const double step = std::min(remaining, length - distance);
            if (in_dash) {
              append_pair(distance, starts_dash);
              append_pair(distance + step, false);
              starts_dash = false;
            }
            distance += step;
            remaining -= step;
            if (remaining <= 0) {
              in_dash = !in_dash;
              remaining = in_dash ? dash_length : gap_length;
              starts_dash = in_dash;
            }
          }
        }
        strip.vertices = std::move(vertices);
        strip.vertex_opacity = std::move(alphas);
      };
  // Sweep inputs: one patch per path, and the UT of every route strip vertex.
  std::vector<SweepPatch> sweep_patches(trajectories.size(), SweepPatch{0, 0});
  std::vector<std::vector<double>> route_times;
  std::vector<std::size_t> route_patches;
  std::optional<std::size_t> live_patch;
  const auto draw_route = [&](CraftRoute route,
                              std::optional<Color> forecast_color = {},
                              bool pick_only = false) {
    const auto paths = route.paths;
    const bool passive = route.craft != subject;
    const auto sample =
        passive ? std::ranges::find(result.samples, Focus{route.craft}, &MapSample::id) : active;
    const auto *owner = sample == result.samples.end() ? nullptr : &*sample;
    if (passive && !owner) return;
    const bool preview = forecast_color.has_value();
    const bool subject_route = !passive && !preview;
    const auto route_color = passive
                                 ? other_craft_trajectory_color.srgb_to_linear()
                                 : forecast_color.value_or(craft_trajectory_color.srgb_to_linear());
    for (std::size_t i = 0; i < paths.size(); ++i) {
      const auto &path = paths[i];
      if (path.samples.empty()) continue;
      double start_ut = path.samples.front().ut_sec;
      std::optional<TrajectorySample> live_start;
      // An SOI crossing can interrupt even a bound orbit before the craft returns.
      if (!preview && !path.closed && owner && path.origin_id == owner->origin_id &&
          start_ut <= owner->ut_sec) {
        // Keep the verified samples cached and replace the elapsed portion with the live endpoint.
        if (owner->ut_sec >= path.samples.back().ut_sec) continue;
        start_ut = owner->ut_sec;
        live_start = TrajectorySample{start_ut, owner->state.position};
        if (subject_route) live_patch = i;
      }
      if (subject_route)
        sweep_patches[i] = {
            start_ut, path.samples.back().ut_sec, path.closed, {}, path.orbit_epoch
        };

      // The attachment body stays at its current position. Only motion within
      // that body's frame is evaluated at the forecast time.
      const auto draw_path = [&](orbit::OriginId attachment, Vec2d origin, float opacity) {
        if (!pick_only && !passive && !path.atmospheric)
          result.maneuver_placements.push_back(
              {path.origin_id,
               attachment,
               path.orbit_epoch,
               {start_ut, path.samples.back().ut_sec},
               path.maneuver_source}
          );
        if (opacity == 0) return;
        auto intervals = draw_trajectory_path(
            path,
            origins,
            attachment,
            origin,
            result.projection,
            passive ? 2.0 : trajectory_width_pixels,
            strips,
            live_start,
            &strip_times
        );
        if (strips.empty()) return;
        if (subject_route) {
          auto &visible = sweep_patches[i].visible;
          visible.insert(visible.end(), intervals.begin(), intervals.end());
          const auto first_strip = result.draw.trajectory_strips.size();
          result.visible_trajectories.push_back(
              {i, attachment, first_strip, strips.size(), std::move(intervals)}
          );
        }
        const auto first_strip = result.draw.trajectory_strips.size();
        auto color = route_color;
        color.a *= opacity;
        if (!pick_only) append_strips(result.draw.trajectory_strips, color);
        const auto period = !preview && path.closed && attachment == path.origin_id &&
                                    start_ut <= ut && ut < path.samples.back().ut_sec
                                ? std::optional{path.samples.back().ut_sec - start_ut}
                                : std::nullopt;
        for (std::size_t j = 0; j < strip_times.size(); ++j) {
          auto &times = strip_times[j];
          if (!preview && path.fade_out_begin_ut) {
            auto &opacities = result.draw.trajectory_strips[first_strip + j].vertex_opacity;
            opacities.reserve(times.size());
            for (const double time : times) {
              opacities.push_back(end_opacity(path, time));
            }
          }
          if (passive || path.atmospheric) continue;
          const auto &vertices =
              pick_only ? strips[j] : result.draw.trajectory_strips[first_strip + j].vertices;
          auto &picks = pick_only ? result.maneuver.time_edit_arcs : result.maneuver.arcs;
          auto &pick = picks.emplace_back(
              MapArcPick{
                  path.origin_id,
                  attachment,
                  {},
                  path.orbit_epoch,
                  color,
                  period,
                  path.maneuver_source
              }
          );
          pick.points.reserve(times.size() / 2);
          for (std::size_t vertex = 1; vertex < times.size(); vertex += 2) {
            if (!pick.points.empty() && times[vertex] == pick.points.back().ut) continue;
            pick.points.push_back({(vertices[vertex - 1] + vertices[vertex]) / 2.0, times[vertex]});
          }
          if (pick_only) continue;
          if (preview) {
            dash_trajectory_strip(result.draw.trajectory_strips[first_strip + j], path, times);
            continue;
          }
          route_times.push_back(std::move(times));
          route_patches.push_back(i);
        }
        strip_times.clear();
        strips.clear();
      };
      // Route lines never fade with zoom-out, so short patches leave no gap.
      const auto &primary = origins.origin(path.origin_id);
      for (auto parent = primary.parent; parent; parent = origins.origin(*parent).parent) {
        if (std::ranges::any_of(paths, [&](const auto &other) {
              return other.origin_id == *parent && !other.samples.empty();
            }))
          draw_path(
              *parent, camera_relative(*parent, {}, ut), context_visibility(*parent, owner, paths)
          );
      }
      const auto origin = camera_relative(path.origin_id, {}, ut);
      const float native_opacity = context_visibility(path.origin_id, owner, paths);
      draw_path(path.origin_id, origin, native_opacity);
      if (pick_only || passive) continue;

      const auto add_marker = [&](const TrajectoryMarker &marker, const TrajectorySample &sample) {
        const bool apsis =
            marker.kind == OrbitMarkerKind::periapsis || marker.kind == OrbitMarkerKind::apoapsis;
        const auto relative = origin + sample.position_meters;
        auto &draw = result.draw.orbit_markers.emplace_back(
            MapOrbitMarkerDraw{
                marker.kind,
                result.projection.project(relative),
                path.apsis_fade_size_meters * result.projection.pixels_per_meter,
                sample.position_meters.length() -
                    universe.body(primary.name).config().radius_meters,
                sample.ut_sec,
                {subject, path.origin_id, marker.kind, apsis ? path.orbit_epoch : sample.ut_sec}
            }
        );
        draw.id.crossing = marker.crossing;
        if (marker.crossing) {
          const auto body = marker.kind == OrbitMarkerKind::soi_capture ? marker.crossing->to
                                                                        : marker.crossing->from;
          draw.crossing_body = origins.origin(body).name;
        }
        draw.id.preview = preview;
        draw.id.maneuver_source = path.maneuver_source;
        draw.forecast_color = forecast_color;
        draw.forecast_interval = {path.samples.front().ut_sec, path.samples.back().ut_sec};
        draw.recurring = apsis && path.closed;
        if (draw.recurring && !preview) draw.periodic_epoch = path.orbit_epoch;
        draw.trajectory_opacity = native_opacity;
      };

      // A crossing has one event time but an endpoint on each attached conic.
      if (i > 0 && paths[i - 1].maneuver_source == path.maneuver_source) {
        const auto &previous = paths[i - 1];
        if (!previous.samples.empty() && previous.samples.back().ut_sec == start_ut) {
          for (const auto &marker : previous.markers) {
            if (marker.sample.ut_sec == start_ut && (marker.kind == OrbitMarkerKind::soi_capture ||
                                                     marker.kind == OrbitMarkerKind::soi_escape))
              add_marker(marker, path.samples.front());
          }
        }
      }
      for (const auto &marker : path.markers) {
        const auto &sample = marker.sample;
        if (sample.ut_sec < start_ut) continue;
        const double radius = sample.position_meters.length();
        if (marker.kind == OrbitMarkerKind::periapsis && radius > 0 &&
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
  };
  // Draw other craft underneath. Only the subject contributes to the sweep and editing.
  for (const auto &route : other_routes) {
    if (route.craft != subject) draw_route(route);
  }
  const auto subject_begin = result.draw.trajectory_strips.size();
  draw_route({subject, trajectories});
  const auto timeline = SweepTimeline::make(sweep_patches);
  if (!timeline.empty()) {
    result.draw.sweep.active = true;
    for (std::size_t k = 0; k < route_times.size(); ++k) {
      auto &strip = result.draw.trajectory_strips[subject_begin + k];
      const auto &times = route_times[k];
      if (times.size() != strip.vertices.size()) continue;
      strip.sweep.reserve(times.size());
      for (const double time : times) {
        const auto position = timeline.position(route_patches[k], time);
        if (!position) break;
        strip.sweep.push_back(static_cast<float>(*position));
      }
      if (strip.sweep.size() != times.size()) strip.sweep.clear();
    }
  }
  if (active != result.samples.end()) {
    const auto sweep_position = live_patch ? timeline.position(*live_patch, ut) : std::nullopt;
    append_lookback(
        origins,
        {active->ut_sec, active->state, active->origin_id},
        camera_relative(active->origin_id, {}, ut),
        result.projection,
        context_visibility(active->origin_id, &*active, trajectories),
        sweep_position,
        result.draw.trajectory_strips
    );
  }

  std::vector<std::pair<std::optional<ManeuverTrajectorySource>, Color>> forecast_colors;
  while (!maneuver_preview.empty()) {
    const auto next = std::ranges::find_if(maneuver_preview, [&](const auto &path) {
      return path.maneuver_source != maneuver_preview.front().maneuver_source;
    });
    const auto count = static_cast<std::size_t>(next - maneuver_preview.begin());
    const auto slot = (forecast_colors.size() + 1) % maneuver_trajectory_palette.size();
    const auto color = maneuver_trajectory_palette[slot].srgb_to_linear();
    forecast_colors.emplace_back(maneuver_preview.front().maneuver_source, color);
    draw_route({subject, maneuver_preview.first(count)}, color);
    maneuver_preview = maneuver_preview.subspan(count);
  }
  draw_route({subject, time_edit_paths}, Color{}, true);
  const auto draw_encounter = [&](const MapEncounter &event,
                                  unsigned number,
                                  bool preview,
                                  const MapEncounter *repeat = nullptr) {
    const auto origin = camera_relative(event.id.origin_id, {}, ut);
    const auto craft = result.projection.project(origin + event.position_meters);
    const auto target = result.projection.project(origin + event.target_position_meters);
    std::optional<Color> forecast_color;
    if (preview) {
      const auto entry = std::ranges::find_if(forecast_colors, [&](const auto &route) {
        return route.first == event.id.maneuver_source;
      });
      forecast_color = entry != forecast_colors.end()
                           ? entry->second
                           : maneuver_trajectory_palette[1].srgb_to_linear();
    }
    result.draw.approach_connectors.push_back({craft, target, number, forecast_color});
    const auto eta = format_approach_eta(event.ut_sec - ut);
    const auto repeat_eta = repeat ? format_approach_eta(repeat->ut_sec - ut) : std::string{};
    const auto marker = [&](Vec2d position, bool target_endpoint) {
      auto id = event.id;
      id.target_endpoint = target_endpoint;
      id.preview = preview;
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
      auto &draw = result.draw.orbit_markers.back();
      draw.forecast_color = forecast_color;
      draw.approach_eta = eta;
      draw.repeated_approach_eta = repeat_eta;
    };
    marker(craft, false);
    marker(target, true);
  };

  const auto upcoming = [ut](std::span<const MapEncounter> events) {
    const auto first = std::ranges::lower_bound(events, ut, {}, &MapEncounter::ut_sec);
    return std::span{first, events.end()};
  };
  encounters = upcoming(encounters);
  preview_encounters = upcoming(preview_encounters);
  struct UpcomingApproach {
    const MapEncounter *event{};
    bool preview{};
  };
  const auto take_next = [&]() -> UpcomingApproach {
    if (encounters.empty() && preview_encounters.empty()) return {};
    const bool preview =
        encounters.empty() || (!preview_encounters.empty() &&
                               preview_encounters.front().ut_sec < encounters.front().ut_sec);
    auto &events = preview ? preview_encounters : encounters;
    const auto &event = events.front();
    events = events.subspan(1);
    return {&event, preview};
  };
  const auto first = take_next();
  const auto second = take_next();
  if (!first.event) return result;
  const auto display = second.event && first.preview == second.preview
                           ? approach_display(*first.event, *second.event)
                           : ApproachDisplay::separate;
  draw_encounter(
      *first.event, 1, first.preview, display == ApproachDisplay::group ? second.event : nullptr
  );
  if (second.event && display == ApproachDisplay::separate)
    draw_encounter(*second.event, 2, second.preview);
  return result;
}

} // namespace flop::view
