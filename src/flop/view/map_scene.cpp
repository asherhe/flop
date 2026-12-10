#include "flop/view/map_scene.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <utility>

#include "flop/view/trajectory_mesh.hpp"

namespace flop::view {
namespace {

constexpr double trajectory_width_pixels = 2.0;
constexpr double celestial_line_width_pixels = 1.0;
constexpr double open_orbit_lookahead_sec = 3600.0;

std::vector<Vec2d> build_soi_boundary(
    Vec2d relative_center, double radius_meters, const OrthographicProjection &projection
) {
  const double radius = radius_meters * projection.pixels_per_meter;
  const auto center = projection.project(relative_center);
  if (!is_finite(center) || !std::isfinite(radius) || radius < 1.0) return {};

  const double w = projection.viewport.width;
  const double h = projection.viewport.height;
  if (w <= 0 || h <= 0) return {};
  const Vec2d nearest{std::clamp(center.x, 0.0, w), std::clamp(center.y, 0.0, h)};
  const Vec2d farthest{
      std::max(std::abs(center.x), std::abs(center.x - w)),
      std::max(std::abs(center.y), std::abs(center.y - h))
  };
  if ((nearest - center).length() > radius + 1.0 || farthest.length() < radius - 1.0) return {};

  const auto point_at = [&](double angle) {
    return relative_center + Vec2d{std::cos(angle), std::sin(angle)} * radius_meters;
  };
  // Refine arcs near the viewport. The far side of a large SOI stays coarse.
  constexpr int segments = 24;
  std::vector<Vec2d> circle;
  circle.reserve(segments);
  circle.push_back(point_at(0));
  const auto append_arc =
      [&](auto &&self, double first, double last, Vec2d end, int depth) -> void {
    const double sine = std::sin((last - first) * 0.25);
    const double error = radius * (2 * sine * sine);
    if (depth > 0 && error > 0.25) {
      const auto start_pixel = projection.project(circle.back());
      const auto end_pixel = projection.project(end);
      if (std::min(start_pixel.x, end_pixel.x) <= w + error &&
          std::max(start_pixel.x, end_pixel.x) >= -error &&
          std::min(start_pixel.y, end_pixel.y) <= h + error &&
          std::max(start_pixel.y, end_pixel.y) >= -error) {
        const double middle = std::midpoint(first, last);
        self(self, first, middle, point_at(middle), depth - 1);
        self(self, middle, last, end, depth - 1);
        return;
      }
    }
    circle.push_back(end);
  };
  for (int i = 0; i < segments; ++i) {
    const double first = 2.0 * std::numbers::pi * i / segments;
    const double last = 2.0 * std::numbers::pi * (i + 1) / segments;
    append_arc(append_arc, first, last, i + 1 == segments ? circle.front() : point_at(last), 18);
  }
  return build_trajectory_mesh(circle, projection, celestial_line_width_pixels, true);
}

} // namespace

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
    return {};
  }

  auto &craft = *active;
  const double ut = committed->ut_sec;
  const auto &frames = universe.reference_frames();
  if (!request_ || request_->craft != id || request_->seed_revision != craft.seed_revision() ||
      ut >= std::midpoint(request_->begin_ut, request_->end_ut)) {
    const auto &seed = craft.orbit_state();
    const double mu = frames.frame(seed.frame_id).gravitational_parameter;
    const double period = orbit::geometry(mu, seed).period;
    const double end_ut = ut + (std::isfinite(period) ? period : open_orbit_lookahead_sec);
    request_ = Request{id, craft.seed_revision(), ut, end_ut};
    sampled_revision_.reset();
    paths_.clear();
    if (!std::isfinite(end_ut) || end_ut <= ut) {
      request_.reset();
      return {};
    }
  }

  const auto &forecast = craft.predict_patches(ut, request_->end_ut, search_steps);
  if (forecast.forecast_revision != sampled_revision_) {
    paths_ = sample_trajectory_paths(forecast.segments, frames, request_->begin_ut);
    sampled_revision_ = forecast.forecast_revision;
  }
  return paths_;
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
    std::span<const BodyOrbitPath> body_orbits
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
         0.0}
    );
  }

  const auto anchor = std::ranges::find(result.samples, camera.anchor(), &MapSample::id);
  if (anchor == result.samples.end()) throw std::invalid_argument("unknown map camera anchor");
  const auto camera_relative = [&](orbit::FrameId frame, Vec2d position, double sample_ut) {
    const auto offset = frames.offset(frame, anchor->frame, sample_ut).position;
    return (offset - anchor->state.position) + position - camera.position_meters;
  };
  for (const auto &sample : result.samples) {
    const auto relative = camera_relative(sample.frame, sample.state.position, sample.ut_sec);
    const auto pixels = result.projection.project(relative);
    if (sample.radius_meters > 0.0) {
      result.draw.bodies.push_back(
          {pixels, sample.radius_meters * result.projection.pixels_per_meter, !sample.primary}
      );
      if (sample.primary) {
        auto mesh = build_soi_boundary(
            relative, frames.frame(sample.frame).sphere_of_influence_radius, result.projection
        );
        if (!mesh.empty()) result.draw.soi_boundary_strips.push_back(std::move(mesh));
      }
    } else {
      result.draw.craft_symbols.push_back(pixels);
    }
  }
  result.draw.trajectory_strips.reserve(trajectories.size());
  std::vector<Vec2d> relative_path;
  result.draw.body_orbit_strips.reserve(body_orbits.size());
  for (const auto &orbit : body_orbits) {
    // Body orbits follow the parent's current position, including when it orbits another body.
    const auto origin = camera_relative(orbit.path.frame, {}, ut);
    build_body_orbit_centerline(orbit, frames, origin, result.projection, relative_path);
    auto mesh = build_trajectory_mesh(
        relative_path, result.projection, celestial_line_width_pixels, orbit.path.closed
    );
    if (!mesh.empty()) result.draw.body_orbit_strips.push_back(std::move(mesh));
  }
  for (const auto &path : trajectories) {
    relative_path.clear();
    relative_path.reserve(path.samples.size());
    for (const auto &sample : path.samples) {
      relative_path.push_back(camera_relative(path.frame, sample.position_meters, sample.ut_sec));
    }
    // a closed local orbit can have separate endpoints in a moving reference frame
    const bool closed = path.closed && path.frame == anchor->frame;
    auto mesh =
        build_trajectory_mesh(relative_path, result.projection, trajectory_width_pixels, closed);
    if (mesh.empty()) continue;
    result.draw.trajectory_strips.push_back(std::move(mesh));
    const auto &primary = frames.frame(path.frame);
    for (const auto &marker : path.markers) {
      const auto &sample = marker.sample;
      const double radius = sample.position_meters.length();
      if (marker.kind == OrbitMarkerKind::periapsis &&
          radius < universe.body(primary.name).config().radius_meters) {
        continue;
      }
      if (marker.kind == OrbitMarkerKind::apoapsis && primary.parent &&
          radius > primary.sphere_of_influence_radius) {
        continue;
      }
      const auto relative = camera_relative(path.frame, sample.position_meters, sample.ut_sec);
      result.draw.orbit_markers.push_back({marker.kind, result.projection.project(relative)});
    }
  }
  return result;
}

} // namespace flop::view
