#include "flop/view/camera.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <type_traits>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/view/screen_shake.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::view::camera {
namespace {

constexpr double tween_sec = 0.25;

double offset_axes_rad(const State &state, const world::Universe &universe) {
  const auto *craft = std::get_if<world::CraftId>(&state.anchor());
  switch (state.reference()) {
  case Reference::free: return 0;
  case Reference::surface:
    if (craft) {
      const auto sample = universe.sample_live_craft(*craft);
      const auto radial = sample ? sample->state.position : Vec2d{};
      return radial == Vec2d{} ? 0 : std::atan2(radial.y, radial.x) - std::numbers::pi / 2;
    }
    if (const auto &name = std::get<std::string>(state.anchor()); universe.find_body_id(name))
      return universe.body(name).rotation().angle_rad(universe.ut_sec());
    return 0;
  case Reference::craft:
    if (const auto *anchor = craft ? universe.find_craft(*craft) : nullptr)
      return anchor->newtonian().angle_rad();
    return 0;
  }
  return 0;
}

std::optional<double> angle_rad(const State &state, const world::Universe &universe) {
  switch (state.reference()) {
  case Reference::free: return 0;
  case Reference::surface: {
    const auto *name = std::get_if<std::string>(&state.anchor());
    Vec2d radial = state.world_offset(universe);
    if (!name) {
      const auto sample = universe.sample_live_craft(std::get<world::CraftId>(state.anchor()));
      if (!sample) return std::nullopt;
      name = &universe.orbital_origins().origin(sample->output_origin_id).name;
      radial += sample->state.position;
    }
    if (radial == Vec2d{} || !universe.find_body_id(*name)) return std::nullopt;
    const double spin = universe.body(*name).rotation().angle_rad(universe.ut_sec());
    radial = radial.rotate(-spin);
    const double longitude_rad = std::atan2(radial.y, radial.x);
    return shortest_angle_delta(0, longitude_rad + spin - std::numbers::pi / 2);
  }
  case Reference::craft: return offset_axes_rad(state, universe);
  }
  return 0;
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

bool available(Reference reference, ViewMode view) {
  return reference != Reference::craft || view == ViewMode::flight;
}

double State::clamp_span(double span, ViewMode view) {
  return view == ViewMode::flight ? std::clamp(span, 0.2, 2000.0) : std::clamp(span, 20.0, 2e12);
}

Vec2d State::world_offset(const world::Universe &universe) const {
  if (offset == Vec2d{}) return offset;
  const double turn =
      shortest_angle_delta(offset_axes_at_epoch_rad_, offset_axes_rad(*this, universe));
  return turn == 0 ? offset : offset.rotate(turn);
}

void State::focus_on(const Focus &object) {
  angle_transition_pending_ |= object != anchor_ && reference_ != Reference::free;
  anchor_ = object;
  offset = {};
  focus_tween_.reset();
}

void State::convert_reference(Reference reference, const world::Universe &universe) {
  if (reference == reference_) return;
  advance_angle(0, universe);
  // rebase the axes at this epoch so conversion retains the exact offset
  offset = world_offset(universe);
  reference_ = reference;
  offset_axes_at_epoch_rad_ = offset_axes_rad(*this, universe);
  angle_transition_pending_ = true;
  advance_angle(0, universe);
  focus_tween_.reset();
}

void State::cycle_reference(ViewMode view, const world::Universe &universe) {
  constexpr Reference references[]{Reference::free, Reference::surface, Reference::craft};
  auto index = static_cast<unsigned>(std::ranges::find(references, reference_) - references);
  do {
    index = (index + 1) % std::size(references);
  } while (!available(references[index], view));
  convert_reference(references[index], universe);
}

bool State::frame_focus(
    const Focus &object, const world::Universe &universe, ViewMode view, bool preserve_span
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
    offset = world_offset(universe) +
             (origins.offset(current.origin_id, target.origin_id, universe.ut_sec()).position +
              (current.position - target.position));
    anchor_ = object;
    offset_axes_at_epoch_rad_ = offset_axes_rad(*this, universe);
    angle_transition_pending_ = reference_ != Reference::free;
  }

  const double span = 2.5 * radius_meters;
  focus_tween_ = {
      offset, lens_span_meters, preserve_span ? lens_span_meters : clamp_span(span, view)
  };
  return true;
}

void State::advance_angle(double real_elapsed, const world::Universe &universe) {
  const auto target = angle_rad(*this, universe);
  const bool transition = std::exchange(angle_transition_pending_, false);
  if (!target) {
    angle_tween_.reset();
    return;
  }
  if (transition) angle_tween_ = Tween{orientation_rad, *target};
  if (angle_tween_) {
    auto &tween = *angle_tween_;
    tween.elapsed_sec += std::max(0.0, real_elapsed);
    if (tween.elapsed_sec < tween_sec) {
      const double t = tween.elapsed_sec / tween_sec;
      const double progress = t * t * (3.0 - 2.0 * t);
      orientation_rad =
          tween.start_angle_rad +
          shortest_angle_delta(tween.start_angle_rad, tween.target_angle_rad) * progress +
          shortest_angle_delta(tween.target_angle_rad, *target);
      return;
    }
    angle_tween_.reset();
  }
  orientation_rad = *target;
}

void State::advance_focus(double real_elapsed, const world::Universe &universe) {
  if (angle_transition_pending_) advance_angle(0, universe);
  if (focus_tween_) {
    auto &tween = *focus_tween_;
    tween.elapsed_sec += std::max(0.0, real_elapsed);
    if (tween.elapsed_sec >= tween_sec) {
      offset = {};
      lens_span_meters = tween.target_span_meters;
      focus_tween_.reset();
    } else {
      const double t = tween.elapsed_sec / tween_sec;
      const double progress = t * t * (3.0 - 2.0 * t);
      lens_span_meters = tween.start_span_meters *
                         std::pow(tween.target_span_meters / tween.start_span_meters, progress);
      // as we zoom in, bring the target closer in screen space as well as world space
      const double scale = std::min(1.0, lens_span_meters / tween.start_span_meters);
      offset = tween.start_offset * ((1.0 - progress) * scale);
    }
  }
  advance_angle(real_elapsed, universe);
}

void State::update(
    const platform::CameraInput &input,
    Viewport logical,
    Viewport drawable,
    ViewMode view,
    const world::Universe &universe
) {
  if (std::min({logical.width, logical.height, drawable.width, drawable.height}) <= 0) return;
  if (input.pan_x != 0.0 || input.pan_y != 0.0 || input.zoom != 0.0) focus_tween_.reset();
  advance_angle(0, universe);
  const auto transform = projection(drawable);
  const auto pan = drawable_pixels({input.pan_x, input.pan_y}, logical, drawable);
  const double next_span = clamp_span(lens_span_meters / std::exp(input.zoom * 0.15), view);
  auto shift = -transform.unproject_direction(pan) / transform.pixels_per_meter;
  if (input.zoom_pivot && next_span != lens_span_meters) {
    const auto pivot = drawable_pixels(*input.zoom_pivot, logical, drawable);
    shift += transform.unproject(pivot) * ((lens_span_meters - next_span) / lens_span_meters);
  }
  if (shift != Vec2d{}) {
    offset = world_offset(universe) + shift;
    offset_axes_at_epoch_rad_ = offset_axes_rad(*this, universe);
  }
  lens_span_meters = next_span;
  advance_angle(0, universe);
}

OrthographicProjection State::projection(Viewport drawable) const {
  return {
      drawable,
      std::min(drawable.width, drawable.height) / lens_span_meters,
      orientation_rad,
      shake_offset_pixels_
  };
}

void State::advance_shake(const world::Universe &universe, Viewport drawable, double real_elapsed) {
  if (std::isfinite(real_elapsed) && real_elapsed > 0.0) shake_time_sec_ += real_elapsed;
  const auto focus = focus_position(universe, anchor_);
  const world::CoordFrameSnapshot camera_frame =
      world::FixedFrame{{world_offset(universe), 0}}.snapshot(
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
      sources, drawable, projection(drawable).pixels_per_meter, shake_time_sec_
  );
}

std::optional<Vec2d> State::pick(
    Vec2d pixels, Viewport logical, Viewport drawable, const world::Universe &universe
) const {
  if (logical.width <= 0 || logical.height <= 0 || drawable.width <= 0 || drawable.height <= 0)
    return std::nullopt;
  return world_offset(universe) +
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
