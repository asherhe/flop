#include "flop/view/map_scene.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "flop/view/trajectory_mesh.hpp"

namespace flop::view {
namespace {

constexpr double trajectory_width_pixels = 2.0;

} // namespace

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
    std::span<const TrajectoryPath> trajectories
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
    } else {
      result.draw.craft_symbols.push_back(pixels);
    }
  }
  result.draw.trajectory_strips.reserve(trajectories.size());
  std::vector<Vec2d> relative_path;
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
    if (!mesh.empty()) result.draw.trajectory_strips.push_back(std::move(mesh));
  }
  return result;
}

} // namespace flop::view
