#include "flop/view/flight_view.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <string_view>
#include <type_traits>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/view/screen_shake.hpp"
#include "flop/view/text_format.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::view {
namespace {
constexpr double LENS_REFERENCE_HEIGHT = 720.0;
constexpr double FOCUS_TWEEN_SEC = 0.25;

Vec2d drawable_pixels(Vec2d pixels, Viewport logical, Viewport drawable) {
  const double sx = logical.width > 0 ? static_cast<double>(drawable.width) / logical.width : 1.0;
  const double sy =
      logical.height > 0 ? static_cast<double>(drawable.height) / logical.height : 1.0;
  return {pixels.x * sx, pixels.y * sy};
}

// A focus can be a craft or a body. Its position is relative to an orbital origin.
struct FocusState {
  orbit::OriginId origin_id;
  Vec2d position;
  Vec2d velocity{};
};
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

void append_resource_rows(
    ResourceTableDraw &table, const craft::Craft &craft, const craft::ResourceRegistry &registry
) {
  struct Total {
    std::string_view id;
    double amount{};
    double capacity{};
  };
  std::vector<Total> totals;
  for (const auto &part : craft.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      const auto *container = dynamic_cast<const craft::plugin::ResourcePlugin *>(plugin.get());
      if (!container) continue;
      for (const auto &slot : container->slots()) {
        auto total = std::ranges::find(totals, slot.resource_id, &Total::id);
        if (total == totals.end()) {
          totals.push_back({slot.resource_id, slot.amount_units, slot.max_amount_units});
        } else {
          total->amount += slot.amount_units;
          total->capacity += slot.max_amount_units;
        }
      }
    }
  }

  for (const auto &total : totals) {
    const int digits = total.capacity > 0 && total.capacity < 100
                           ? 2 - static_cast<int>(std::floor(std::log10(total.capacity)))
                           : 0;
    const auto format = [digits](double quantity) {
      // Unity's Mono fixed-point formatter rounds midpoints away from zero.
      const double scale = std::pow(10.0, digits);
      const double scaled = quantity * scale;
      if (std::isfinite(scaled)) quantity = std::round(scaled) / scale;
      return std::format("{:.{}f}", quantity == 0 ? 0.0 : quantity, digits);
    };
    table.rows.push_back(
        {registry.at(total.id).name, format(total.amount) + "/" + format(total.capacity)}
    );
  }
}

std::optional<AutoSteerDraw> auto_steer_draw(
    const craft::Craft &craft,
    const world::LiveOrbitSample &sample,
    double camera_orientation_rad,
    Vec2d center,
    AutoSteerPlacement placement,
    std::optional<Vec2d> maneuver_direction = {},
    std::optional<double> target_override_rad = {},
    bool actuation_permitted = true
) {
  const auto *command = craft.find_auto_steer_command();
  if (!command || !sample.craft) return std::nullopt;

  const auto directions =
      craft::auto_steer_directions(sample.state.velocity, sample.craft->orbital_orientation);
  const auto to_screen = [camera_orientation_rad](Vec2d direction) {
    const auto rotated = direction.rotate(-camera_orientation_rad);
    return Vec2d{rotated.x, -rotated.y};
  };
  const double target_rad = target_override_rad.value_or(command->auto_steer_target_rad());
  return AutoSteerDraw{
      static_cast<world::CraftId>(craft.runtime_id()),
      center,
      camera_orientation_rad,
      command->auto_steer_enabled(),
      command->auto_steer_mode(),
      to_screen(Vec2d{0, 1}.rotate(target_rad)),
      to_screen(directions.prograde),
      to_screen(directions.radial_out),
      placement,
      maneuver_direction ? std::optional{to_screen(*maneuver_direction)} : std::nullopt,
      actuation_permitted,
  };
}

void append_auto_steer_status(HudDrawData &hud, HudAnchor anchor, Vec2d offset) {
  const bool enabled = hud.auto_steer && hud.auto_steer->enabled;
  const bool suspended = enabled && !hud.auto_steer->actuation_permitted;
  hud.text.push_back({
      suspended ? "AUTO\nSUSP" : enabled ? "AUTO\nON" : "AUTO\nOFF",
      anchor,
      offset,
      enabled && !suspended ? std::array{0.0f, 1.0f, 0.0f, 1.0f}
                            : std::array{0.216f, 0.216f, 0.216f, 1.0f},
  });
}

void append_flight_hud(FlightDrawData &frame, const world::Universe &world, world::CraftId id) {
  auto &hud = frame.hud;
  // FlightScene anchors.
  constexpr double inset = 8;
  const auto add = [&](std::string text, HudAnchor anchor, Vec2d offset) {
    hud.text.push_back({std::move(text), anchor, offset});
  };
  const auto *craft = world.find_craft(id);
  auto &table = frame.resource_table.emplace();
  if (craft) append_resource_rows(table, *craft, world.resources());
  const auto sample = world.sample_live_craft(id);
  if (!craft || !sample) return;

  const auto &primary = world.orbital_origins().origin(sample->output_origin_id);
  const double radius = world.body(primary.name).config().radius_meters;
  const auto conic =
      orbit::geometry(primary.gravitational_parameter, {sample->ut_sec, sample->state, primary.id});
  double apsis_y = inset;
  if (std::isfinite(conic.apoapsis)) {
    add("Ap " + format_distance(conic.apoapsis - radius), HudAnchor::top_left, {inset, apsis_y});
    apsis_y += 11;
  }
  if (std::isfinite(conic.periapsis) && conic.periapsis > 0)
    add("Pe " + format_distance(conic.periapsis - radius), HudAnchor::top_left, {inset, apsis_y});

  const auto &control = craft->control();
  const auto throttle = std::lround(control.throttle() * 10);
  const auto steer = std::lround(control.steering() * 6);
  const auto left = std::max(0L, steer);
  const auto right = std::max(0L, -steer);
  add(std::format(
          "STEER:[{}{}+{}{}]",
          std::string(6 - left, '-'),
          std::string(left, '='),
          std::string(right, '='),
          std::string(6 - right, '-')
      ),
      HudAnchor::bottom_center,
      {0, -inset - 12});
  add(std::format("THROTTLE:[{}{}]", std::string(throttle, '='), std::string(10 - throttle, ' ')),
      HudAnchor::bottom_center,
      {0, -inset});

  add("ALT " + format_distance(sample->state.position.length() - radius),
      HudAnchor::bottom_right,
      {-inset, -inset - 11});
  add(std::format("ORB {:.1f} m/s", sample->state.velocity.length()),
      HudAnchor::bottom_right,
      {-inset, -inset});
  append_auto_steer_status(hud, HudAnchor::bottom_center, {116, -inset});
}
} // namespace

float PostProcessSettings::effective_exposure_stops() const {
  float stops = std::isfinite(exposure_stops) ? exposure_stops : 0.0f;
  if (std::isfinite(view_exposure_stops)) stops += view_exposure_stops;
  if (std::isfinite(solar_exposure_stops)) stops += solar_exposure_stops;
  if (tonemapping && match_middle_gray) {
    // Solve curve(0.18 * exp2(offset)) = 0.18 for each preview curve.
    switch (tone_mapper) {
    case ToneMapper::hable: stops += 1.549680f; break; // white point 11.2
    case ToneMapper::reinhard: stops += 0.286304f; break;
    case ToneMapper::aces_fitted: stops -= 0.467592f; break;
    }
  }
  return std::clamp(stops, -16.0f, 16.0f);
}

HudDrawData build_map_hud(
    const world::Universe &world,
    world::CraftId id,
    double camera_orientation_rad,
    std::optional<Vec2d> maneuver_direction,
    std::optional<double> auto_steer_target_rad
) {
  HudDrawData hud;
  const auto *craft = world.find_craft(id);
  const auto sample = world.sample_live_craft(id);
  if (craft && sample) {
    hud.auto_steer = auto_steer_draw(
        *craft,
        *sample,
        camera_orientation_rad,
        {},
        AutoSteerPlacement::bottom_right,
        maneuver_direction,
        auto_steer_target_rad,
        world.autosteer_actuation_permitted(id)
    );
    append_auto_steer_status(hud, HudAnchor::bottom_right, {-8, -8});
  }
  return hud;
}

double CameraState::clamp_span(double span) const {
  // Unity's orthographic size is half the vertical span at the reference height.
  return zoom_ == CameraZoom::flight ? std::clamp(span, 0.2, 200.0) : std::clamp(span, 20.0, 2e12);
}

bool CameraState::frame_focus(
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

void CameraState::advance_focus(double real_elapsed) {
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

void CameraState::update(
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

OrthographicProjection CameraState::projection(Viewport drawable) const {
  return {
      drawable, LENS_REFERENCE_HEIGHT / lens_span_meters, orientation_rad, shake_offset_pixels_
  };
}

void CameraState::advance_shake(
    const world::Universe &universe, Viewport drawable, double real_elapsed
) {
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

std::optional<Vec2d> CameraState::pick(Vec2d pixels, Viewport logical, Viewport drawable) const {
  if (logical.width <= 0 || logical.height <= 0 || drawable.width <= 0 || drawable.height <= 0)
    return std::nullopt;
  return position_meters +
         projection(drawable).unproject(drawable_pixels(pixels, logical, drawable));
}

Vec2d CameraState::offset_to_sun(const world::Universe &universe) const {
  const auto sun = universe.find_body_id("Sun");
  if (!sun) return {};
  const auto focus = focus_position(universe, anchor_);
  const auto sample = universe.sample_live_body(*sun, focus.origin_id).value();
  return sample.state.position - focus.position;
}

SceneMaterials collect_materials(const world::Universe &universe) {
  SceneMaterials materials;
  for (const auto &craft : universe.crafts())
    for (const auto &part : craft.parts())
      for (const auto &plugin : part.installed_plugins()) {
        if (const auto *sprite = dynamic_cast<const craft::plugin::SpritePlugin *>(plugin.get()))
          materials.sprites.push_back(sprite->visual());
        else if (
            const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get())
        )
          materials.particles.push_back(particle->emitter_config());
      }
  return materials;
}

bool collision_visible(
    const world::Universe &universe,
    const CameraState &camera,
    Viewport viewport,
    const world::PartCollision &collision
) {
  if (viewport.width <= 0 || viewport.height <= 0) return false;
  FocusState focus;
  try {
    focus = focus_position(universe, camera.anchor());
  } catch (const std::out_of_range &) {
    return false;
  }
  const world::FixedFrame mount{{camera.position_meters, 0.0}};
  const auto camera_frame =
      mount.snapshot({{universe.ut_sec(), {focus.position, focus.velocity}, focus.origin_id}});
  const auto projection = camera.projection(viewport);
  const auto overlaps = [&](double left, double top, double right, double bottom) {
    return right >= 0 && bottom >= 0 && left < viewport.width && top < viewport.height;
  };
  for (const auto id : {collision.first.craft, collision.second.craft}) {
    const auto *craft = universe.find_craft(id);
    const auto sample = universe.sample_live_craft(id);
    if (!craft || !sample) continue;
    const orbit::OrbitState state{sample->ut_sec, sample->state, sample->output_origin_id};
    const auto center =
        projection.project(camera_frame.to_local(universe.orbital_origins(), state).position);
    const double radius =
        universe.craft_interaction_radius_meters(id).value_or(0.0) * projection.pixels_per_meter;
    if (is_finite(center) &&
        overlaps(center.x - radius, center.y - radius, center.x + radius, center.y + radius))
      return true;

    // Sprite geometry can extend beyond the craft's collision bounds.
    const auto states = universe.sample_craft_parts(id, camera_frame);
    const auto parts = craft->parts();
    for (std::size_t i = 0; i < parts.size(); ++i) {
      for (const auto &plugin : parts[i].installed_plugins()) {
        const auto *sprite = dynamic_cast<const craft::plugin::SpritePlugin *>(plugin.get());
        if (!sprite || !sprite->enabled()) continue;
        const auto size = sprite->config().size_meters;
        const auto pivot = sprite->config().pivot;
        const std::array<Vec2d, 4> corners{{
            {-pivot.x * size.x, -pivot.y * size.y},
            {(1.0 - pivot.x) * size.x, -pivot.y * size.y},
            {(1.0 - pivot.x) * size.x, (1.0 - pivot.y) * size.y},
            {-pivot.x * size.x, (1.0 - pivot.y) * size.y},
        }};
        std::array<Vec2d, 4> pixels;
        for (std::size_t j = 0; j < corners.size(); ++j)
          pixels[j] = projection.project(
              states[i].pose.position_meters + corners[j].rotate(states[i].pose.angle_rad)
          );
        const auto [left, right] = std::ranges::minmax(pixels, {}, &Vec2d::x);
        const auto [top, bottom] = std::ranges::minmax(pixels, {}, &Vec2d::y);
        if (overlaps(left.x, top.y, right.x, bottom.y)) return true;
      }
    }
  }
  return false;
}

FlightDrawData build_flight(const CameraState &camera, const FlightBuildInputs &context) {
  const auto &universe = context.universe;
  const auto &visuals = context.body_visuals;
  const auto projection = camera.projection(context.viewport);
  const double pixels_per_meter = projection.pixels_per_meter;
  const auto project = [&projection](Vec2d position) {
    const Vec2d pixels = projection.project(position);
    return PointF{static_cast<float>(pixels.x), static_cast<float>(pixels.y)};
  };
  FlightDrawData result;
  result.ut_sec = universe.ut_sec();
  result.viewport = projection.viewport;

  const auto sun = std::ranges::find_if(universe.bodies(), [](const auto &body) {
    return body.name() == "Sun";
  });
  const FocusState focus = focus_position(universe, camera.anchor());
  const world::FixedFrame camera_mount{{camera.position_meters, 0.0}};
  const auto view_frame =
      camera_mount.snapshot({{result.ut_sec, {focus.position, focus.velocity}, focus.origin_id}});

  for (const auto &body : universe.bodies()) {
    const auto visual =
        std::ranges::find_if(visuals, [&](const auto &v) { return v.name == body.name(); });
    if (visual == visuals.end())
      throw std::invalid_argument("missing visual for body " + body.name());
    const auto sample = universe.sample_live_body(body.id(), focus.origin_id).value();
    const Vec2d pos = sample.state.position - focus.position - camera.position_meters;
    result.planets.push_back({
        body.name(),
        pos,
        project(pos),
        body.config().radius_meters,
        static_cast<float>(body.config().radius_meters * pixels_per_meter),
        *visual,
    });
    if (context.terrain_views && projection.viewport.width > 0 && projection.viewport.height > 0) {
      const auto color = parse_hex_color(visual->color);
      if (color) {
        auto entry = context.terrain_views
                         ->try_emplace(body.name(), body.name(), body.config().radius_meters)
                         .first;
        const auto visible =
            entry->second.visible(-pos, body.rotation().angle_rad(result.ut_sec), projection);
        if (visible.solid_viewport || !visible.surface.empty()) {
          TerrainDraw draw{color->srgb_to_linear(), {}};
          draw.color.a = 1;
          if (visible.solid_viewport) {
            const float w = static_cast<float>(projection.viewport.width);
            const float h = static_cast<float>(projection.viewport.height);
            draw.vertices = {{0, 0}, {0, h}, {w, 0}, {w, h}};
          } else {
            const auto &v = projection.viewport;
            const double view_radius = std::max({
                projection.unproject({0, 0}).length(),
                projection.unproject({static_cast<double>(v.width), 0}).length(),
                projection.unproject({0, static_cast<double>(v.height)}).length(),
                projection.unproject({static_cast<double>(v.width), static_cast<double>(v.height)})
                    .length(),
            });
            const double depth = 4 * view_radius + 4 * world::TerrainProfile::maximum_elevation_m;
            draw.vertices.reserve(2 * visible.surface.size());
            for (const auto &vertex : visible.surface) {
              draw.vertices.push_back(project(vertex.camera_relative_meters));
              draw.vertices.push_back(
                  project(vertex.camera_relative_meters + depth * vertex.inward)
              );
            }
          }
          result.terrain.push_back(std::move(draw));
        }
      }
    }
  }

  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto sample = universe.sample_live_craft(id).value();
    const auto primary = sample.output_origin_id;
    const Vec2d craft_position = sample.state.position;
    const orbit::OrbitState craft_center{sample.ut_sec, sample.state, primary};
    const Vec2d center = view_frame.to_local(universe.orbital_origins(), craft_center).position;
    result.craft_pixels.emplace_back(id, projection.project(center));
    if (id == context.subject) {
      result.hud.auto_steer = auto_steer_draw(
          craft,
          sample,
          camera.orientation_rad,
          projection.project(center),
          AutoSteerPlacement::craft_center,
          context.maneuver_direction,
          context.auto_steer_target_rad,
          universe.autosteer_actuation_permitted(id)
      );
    }
    const auto craft_radius = universe.craft_interaction_radius_meters(id);
    const bool draw_sprites = !craft_radius || *craft_radius * pixels_per_meter >= 1.0;

    // assume position within craft has negligible effect
    Vec2d body_to_sun{};
    Vec2d to_sun{};
    if (sun != universe.bodies().end()) {
      // subtract positions in double before the lighting calculation narrows to float
      body_to_sun = universe.sample_live_body(sun->id(), primary).value().state.position;
      to_sun = body_to_sun - craft_position;
    }

    auto sunlight = compute_sunlight(to_sun);
    PlanetShine shine;
    std::array<float, 3> shine_rgb{};
    const auto &parent = universe.orbital_origins().origin(primary);
    if (sun != universe.bodies().end() && parent.parent) {
      const float visibility = sun_visibility(
          to_sun,
          craft_position,
          static_cast<float>(sun->config().radius_meters),
          static_cast<float>(universe.body(parent.name).config().radius_meters)
      );
      for (std::size_t i = 0; i < 3; ++i)
        sunlight.color[i] *= visibility;
    }
    if (sun != universe.bodies().end() && parent.parent) {
      const auto visual =
          std::ranges::find_if(visuals, [&](const auto &v) { return v.name == parent.name; });
      if (visual != visuals.end() && visual->planet_shine) {
        const auto &body = universe.body(parent.name);
        shine = compute_planet_shine(
            {static_cast<float>(body_to_sun.x), static_cast<float>(body_to_sun.y)},
            {static_cast<float>(craft_position.x), static_cast<float>(craft_position.y)},
            static_cast<float>(body.config().radius_meters),
            static_cast<float>(visual->planet_shine->intensity * visual->albedo_gain)
        );
        const auto color = visual->planet_shine->color;
        shine_rgb = {color.r, color.g, color.b};
      }
    }
    const auto states = universe.sample_craft_parts(id, view_frame);
    const auto parts = craft.parts();
    for (std::size_t index = 0; index < parts.size(); ++index) {
      const auto &part = parts[index];
      const auto &pose = states[index].pose;
      const Vec2d part_position = pose.position_meters;
      for (const auto &plugin : part.installed_plugins()) {
        if (!plugin->enabled()) continue;
        if (const auto *sprite = dynamic_cast<const craft::plugin::SpritePlugin *>(plugin.get())) {
          if (!draw_sprites) continue;
          const double sprite_angle = pose.angle_rad;
          // A sprite may extend beyond its collider. Test its projected quad independently
          // of the craft center and the reach of any mounted lights.
          const auto size = sprite->config().size_meters;
          const auto pivot = sprite->config().pivot;
          const std::array<Vec2d, 4> corners{{
              {-pivot.x * size.x, -pivot.y * size.y},
              {(1.0 - pivot.x) * size.x, -pivot.y * size.y},
              {(1.0 - pivot.x) * size.x, (1.0 - pivot.y) * size.y},
              {-pivot.x * size.x, (1.0 - pivot.y) * size.y},
          }};
          std::array<PointF, 4> pixels;
          for (std::size_t i = 0; i < corners.size(); ++i)
            pixels[i] = project(part_position + corners[i].rotate(sprite_angle));
          const auto [left, right] = std::ranges::minmax(pixels, {}, &PointF::x);
          const auto [top, bottom] = std::ranges::minmax(pixels, {}, &PointF::y);
          if (right.x < 0 || left.x > result.viewport.width || bottom.y < 0 ||
              top.y > result.viewport.height)
            continue;

          result.sprites.push_back({
              id,
              part.part_id(),
              plugin->id(),
              part_position,
              project(part_position),
              sprite_angle - camera.orientation_rad,
              sprite->visual(),
              pixels,
          });

          result.sprites.back().sun = to_sprite_local(sunlight, sprite_angle);
          const float a = static_cast<float>(sprite_angle);
          const float c = std::cos(a), s = std::sin(a);
          auto &sprite_shine = result.sprites.back().planet_shine;
          sprite_shine.direction_and_spread = {
              c * shine.direction[0] + s * shine.direction[1],
              -s * shine.direction[0] + c * shine.direction[1],
              0,
              shine.spread
          };
          sprite_shine.color = {
              shine_rgb[0] * shine.intensity,
              shine_rgb[1] * shine.intensity,
              shine_rgb[2] * shine.intensity,
              0
          };
        } else if (
            const auto *light = dynamic_cast<const craft::plugin::LightPlugin *>(plugin.get())
        ) {
          const auto &visual = light->config();
          if (!(visual.outer_radius_meters > 0.0) || result.viewport.width <= 0 ||
              result.viewport.height <= 0 || !(pixels_per_meter > 0.0) ||
              !std::isfinite(pixels_per_meter))
            continue;

          const Vec2d pos = part_position + visual.light_position_meters.rotate(pose.angle_rad);
          const auto [x, y] = projection.project(pos);
          const double radius = visual.outer_radius_meters * pixels_per_meter;
          const double closest_x = std::clamp(x, 0.0, static_cast<double>(result.viewport.width));
          const double closest_y = std::clamp(y, 0.0, static_cast<double>(result.viewport.height));
          if (std::hypot(x - closest_x, y - closest_y) > radius) continue;

          const auto rgb =
              visual.color.srgb_to_linear().scale_rgb(visual.intensity * light->strength());
          result.lights.push_back(
              {id,
               part.part_id(),
               plugin->id(),
               pos,
               {static_cast<float>(x), static_cast<float>(y)},
               static_cast<float>(visual.inner_radius_meters * pixels_per_meter),
               static_cast<float>(radius),
               static_cast<float>(visual.falloff),
               {rgb.r, rgb.g, rgb.b},
               static_cast<float>(visual.z_offset_meters * pixels_per_meter)}
          );
        }
      }
    }
  }

  if (context.particles) {
    append_particle_draw_data(
        *context.particles,
        result,
        projection,
        universe.orbital_origins(),
        {universe.ut_sec(), {focus.position, {}}, focus.origin_id},
        camera.position_meters
    );
  }

  append_flight_hud(result, universe, context.subject);
  return result;
}
} // namespace flop::view
