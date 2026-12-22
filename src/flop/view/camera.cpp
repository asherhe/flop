#include "flop/view/camera.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/view/screen_shake.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::view::camera {
namespace {

constexpr double LENS_REFERENCE_HEIGHT = 720.0;
constexpr double FOCUS_TWEEN_SEC = 0.25;

Vec2d drawable_pixels(Vec2d pixels, Viewport logical, Viewport drawable) {
  const double sx = logical.width > 0 ? static_cast<double>(drawable.width) / logical.width : 1.0;
  const double sy =
      logical.height > 0 ? static_cast<double>(drawable.height) / logical.height : 1.0;
  return {pixels.x * sx, pixels.y * sy};
}

} // namespace

FocusState focus_position(const world::Universe &world, const Focus &focus) {
  return std::visit(
      [&](const auto &id) -> FocusState {
        using T = std::decay_t<decltype(id)>;
        if constexpr (std::is_same_v<T, std::string>) {
          return {world.origin_id(id), {}};
        } else {
          const auto sample = world.sample_live_craft(id);
          if (!sample) {
            throw std::out_of_range(
                "Unknown craft id: " + std::to_string(static_cast<std::uint64_t>(id))
            );
          }
          return {sample->output_origin_id, sample->state.position, sample->state.velocity};
        }
      },
      focus
  );
}

double State::clamp_span(double span) const {
  // Unity's orthographic size is half the vertical span at the reference height.
  return zoom_ == CameraZoom::flight ? std::clamp(span, 0.2, 200.0) : std::clamp(span, 20.0, 2e12);
}

bool State::frame_focus(
    const Focus &object, const world::Universe &universe, Viewport viewport, bool preserve_span
) {
  const auto &origins = universe.orbital_origins();
  FocusState target;
  double radius_meters;
  if (const auto *body = std::get_if<std::string>(&object)) {
    if (!universe.find_body_id(*body)) return false;
    target = {universe.origin_id(*body), {}};
    radius_meters = universe.body(*body).config().radius_meters;
  } else {
    const auto craft = universe.sample_live_craft(std::get<world::CraftId>(object));
    if (!craft) return false;
    target = {craft->output_origin_id, craft->state.position};
    const auto &primary = origins.origin(target.origin_id);
    radius_meters = universe.body(primary.name).config().radius_meters + target.position.length();
    const auto shape = orbit::geometry(
        primary.gravitational_parameter, {craft->ut_sec, craft->state, target.origin_id}
    );
    if (std::isfinite(shape.apoapsis) && shape.apoapsis <= primary.sphere_of_influence_radius) {
      // The camera follows the craft, so allow for two opposite points on the orbit.
      radius_meters = std::max(radius_meters, 2.0 * shape.apoapsis);
    }
  }

  if (object != anchor_) {
    const auto current = focus_position(universe, anchor_);
    const auto offset =
        origins.offset(current.origin_id, target.origin_id, universe.ut_sec()).position;
    position_meters += offset + (current.position - target.position);
    anchor_ = object;
  }

  const int short_side = std::min(viewport.width, viewport.height);
  const double pixels = short_side > 0 ? short_side : LENS_REFERENCE_HEIGHT;
  const double span = LENS_REFERENCE_HEIGHT * (2.5 * radius_meters / pixels);
  focus_tween_ = {
      position_meters, lens_span_meters, preserve_span ? lens_span_meters : clamp_span(span)
  };
  return true;
}

void State::advance_focus(double real_elapsed) {
  if (!focus_tween_) return;
  auto &tween = *focus_tween_;
  tween.elapsed_sec += std::max(0.0, real_elapsed);
  if (tween.elapsed_sec >= FOCUS_TWEEN_SEC) {
    position_meters = {};
    lens_span_meters = tween.target_span_meters;
    focus_tween_.reset();
    return;
  }

  const double t = tween.elapsed_sec / FOCUS_TWEEN_SEC;
  const double progress = t * t * (3.0 - 2.0 * t);
  lens_span_meters = tween.start_span_meters *
                     std::pow(tween.target_span_meters / tween.start_span_meters, progress);
  // As we zoom in, bring the target closer in screen space as well as world space.
  const double scale = std::min(1.0, lens_span_meters / tween.start_span_meters);
  position_meters = tween.start_position_meters * ((1.0 - progress) * scale);
}

void State::update(
    const platform::CameraInput &input,
    int logical_width,
    int logical_height,
    int pixel_width,
    int pixel_height
) {
  if (input.pan_x != 0.0 || input.pan_y != 0.0 || input.zoom != 0.0) focus_tween_.reset();
  const Viewport logical{logical_width, logical_height};
  const Viewport drawable{pixel_width, pixel_height};
  const auto delta = drawable_pixels({input.pan_x, input.pan_y}, logical, drawable);
  const auto transform = projection(drawable);
  position_meters +=
      transform.to_anchor_axes(Vec2d{-delta.x, delta.y} / transform.pixels_per_meter);
  const double next_span = clamp_span(lens_span_meters / std::exp(input.zoom * 0.15));
  if (input.zoom_pivot && next_span != lens_span_meters) {
    const auto pivot = drawable_pixels(*input.zoom_pivot, logical, drawable);
    position_meters +=
        transform.unproject(pivot) * ((lens_span_meters - next_span) / lens_span_meters);
  }
  lens_span_meters = next_span;
}

OrthographicProjection State::projection(Viewport drawable) const {
  return {
      drawable, LENS_REFERENCE_HEIGHT / lens_span_meters, orientation_rad, shake_offset_pixels_
  };
}

void State::advance_shake(const world::Universe &universe, Viewport drawable, double real_elapsed) {
  if (std::isfinite(real_elapsed) && real_elapsed > 0.0) shake_time_sec_ += real_elapsed;
  const auto focus = focus_position(universe, anchor_);
  const world::CoordFrameSnapshot camera_frame = world::FixedFrame{{position_meters, 0}}.snapshot(
      {{universe.ut_sec(), {focus.position, focus.velocity}, focus.origin_id}}
  );
  std::vector<ScreenShakeSource> sources;
  for (const auto &craft : universe.crafts()) {
    for (const auto &part : craft.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        const auto *engine = dynamic_cast<const craft::plugin::EnginePlugin *>(plugin.get());
        if (!engine || !engine->enabled() || !(engine->output_fraction() > 0)) continue;
        const auto nozzle = engine->nozzle_frame().lock();
        if (!nozzle) continue;
        const auto transform = world::CoordTransform::between(
            universe.orbital_origins(), nozzle->snapshot(), camera_frame
        );
        auto seed = noise_seed(14695981039346656037ULL ^ craft.runtime_id(), part.id);
        seed = noise_seed(seed, plugin->id().value());
        sources.push_back(
            {transform.transform_point({}),
             engine->output_fraction(),
             engine->config().screen_shake_factor,
             engine->config().screen_shake_frequency_hz,
             seed}
        );
      }
    }
  }
  shake_offset_pixels_ = screen_shake_offset(
      sources, drawable, LENS_REFERENCE_HEIGHT / lens_span_meters, shake_time_sec_
  );
}

std::optional<Vec2d> State::pick(Vec2d pixels, Viewport logical, Viewport drawable) const {
  if (logical.width <= 0 || logical.height <= 0 || drawable.width <= 0 || drawable.height <= 0)
    return std::nullopt;
  return position_meters +
         projection(drawable).unproject(drawable_pixels(pixels, logical, drawable));
}

Vec2d State::offset_to_sun(const world::Universe &universe) const {
  const auto sun = universe.find_body_id("Sun");
  if (!sun) return {};
  const auto focus = focus_position(universe, anchor_);
  const auto sample = universe.sample_live_body(*sun, focus.origin_id).value();
  return sample.state.position - focus.position;
}

} // namespace flop::view::camera
