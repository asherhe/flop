#include "flop/view/map_scene.hpp"

#include <algorithm>
#include <stdexcept>

namespace flop::view {

CameraState make_map_camera(const world::Universe &universe, Viewport viewport) {
  const auto &frames = universe.reference_frames();
  const auto craft_id = universe.controls().active_craft_id();
  const auto *craft = universe.find_craft(craft_id);
  const auto catalog = frames.frames();
  const auto root = std::ranges::find_if(catalog, [](const auto &frame) { return !frame.parent; });
  const auto &primary = craft ? frames.frame(craft->frame_id()) : *root;
  CameraState camera{craft ? Focus{craft_id} : Focus{primary.name}};
  const double distance = craft ? craft->state_at(universe.ut_sec()).position.length() : 0.0;
  const double radius = universe.body(primary.name).config().radius_meters;
  const int short_side = std::min(viewport.width, viewport.height);
  const double pixels = short_side > 0 ? short_side : 720;
  // fit the primary and craft with padding on the shorter axis
  camera.lens_span_meters *=
      camera.projection(viewport).pixels_per_meter * (2.5 * (radius + distance) / pixels);
  return camera;
}

MapFrame build_map_frame(
    const world::Universe &universe, const CameraState &camera, Viewport viewport
) {
  const double ut = universe.ut_sec();
  MapFrame result{
      ut, camera.projection(viewport), camera.position_meters, {}, {viewport, {}, {}, {}}
  };
  const auto &frames = universe.reference_frames();
  const auto craft_ids = universe.craft_ids();
  result.samples.reserve(universe.bodies().size() + craft_ids.size());

  for (const auto &body : universe.bodies()) {
    const auto frame = universe.frame_id(body.name());
    result.samples.push_back(
        {body.name(),
         body.name(),
         ut,
         frame,
         {},
         frames.frame(frame).parent,
         body.config().radius_meters}
    );
  }
  for (const auto id : craft_ids) {
    const auto &craft = universe.craft(id);
    const auto frame = craft.frame_id();
    result.samples.push_back(
        {id, std::string(craft.name()), ut, frame, craft.state_at(ut), frame, 0.0}
    );
  }

  const auto anchor = std::ranges::find(result.samples, camera.anchor(), &MapSample::id);
  if (anchor == result.samples.end()) throw std::invalid_argument("unknown map camera anchor");
  for (const auto &sample : result.samples) {
    const auto offset = frames.offset(sample.frame, anchor->frame, ut).position;
    const auto relative =
        (offset - anchor->state.position) + sample.state.position - camera.position_meters;
    const auto pixels = result.projection.project(relative);
    if (sample.radius_meters > 0.0) {
      result.draw.bodies.push_back(
          {pixels, sample.radius_meters * result.projection.pixels_per_meter, !sample.primary}
      );
    } else {
      result.draw.craft_symbols.push_back(pixels);
    }
  }
  return result;
}

} // namespace flop::view
