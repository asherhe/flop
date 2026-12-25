#include "flop/view/flight_view.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <stdexcept>
#include <string_view>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/plugins/resource.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/particle_scene.hpp"
#include "flop/view/text_format.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::view {
namespace {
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

  const auto state = craft.reference_state(sample.output_origin_id, sample.state);
  const int orientation = craft.velocity_reference() == craft::VelocityReference::surface
                              ? orbit::orbital_orientation(state)
                              : sample.craft->orbital_orientation;
  const auto directions = craft::auto_steer_directions(state.velocity, orientation);
  const OrthographicProjection projection{{}, 1, camera_orientation_rad};
  const auto to_screen = [&projection](Vec2d direction) {
    return projection.project_direction(direction);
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
  hud.auto_steer_status_text = hud.text.size();
  hud.text.push_back({
      suspended ? "AUTO\nSUSP"
      : enabled ? "AUTO\nON"
                : "AUTO\nOFF",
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
  const auto &body = world.body(primary.name);
  const double radius = body.config().radius_meters;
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

  double altitude = sample->state.position.length() - radius;
  if (craft->altitude_reference() == craft::AltitudeReference::terrain) {
    const auto &position = sample->state.position;
    const double longitude =
        std::atan2(position.y, position.x) - body.rotation().angle_rad(sample->ut_sec);
    const world::TerrainProfile terrain{body.name(), radius};
    altitude -= terrain.elevation(longitude);
  }
  const auto altitude_text = format_distance(altitude);
  add(altitude_text, HudAnchor::bottom_right, {-inset, -inset - 11});
  static const auto altitude_color =
      Color{113 / 255.0f, 224 / 255.0f, 39 / 255.0f}.srgb_to_linear();
  hud.altitude_reference_text = hud.text.size();
  hud.text.push_back({
      craft->altitude_reference() == craft::AltitudeReference::terrain ? "AGL" : "ASL",
      HudAnchor::bottom_right,
      {-inset - font7x9::layout(altitude_text).extent.x - font7x9::advance, -inset - 11},
      {altitude_color.r, altitude_color.g, altitude_color.b, altitude_color.a},
  });
  const auto velocity = craft->reference_state(sample->output_origin_id, sample->state).velocity;
  const auto speed = std::format("{:.1f} m/s", velocity.length());
  add(speed, HudAnchor::bottom_right, {-inset, -inset});
  static const auto reference_color =
      Color{28 / 255.0f, 171 / 255.0f, 243 / 255.0f}.srgb_to_linear();
  hud.velocity_reference_text = hud.text.size();
  hud.text.push_back({
      craft->velocity_reference() == craft::VelocityReference::orbital ? "ORB" : "SURF",
      HudAnchor::bottom_right,
      {-inset - font7x9::layout(speed).extent.x - font7x9::advance, -inset},
      {reference_color.r, reference_color.g, reference_color.b, reference_color.a},
  });
  append_auto_steer_status(hud, HudAnchor::bottom_center, {116, -inset});
}
const PlanetDraw *lighting_body(
    std::span<const PlanetDraw> planets,
    const OrthographicProjection &projection,
    std::string_view focus_body
) {
  const PlanetDraw *visible = nullptr;
  const PlanetDraw *focused = nullptr;
  double closest_surface = std::numeric_limits<double>::infinity();
  for (const auto &planet : planets) {
    if (planet.name == "Sun") continue;
    if (planet.name == focus_body) focused = &planet;
    const auto [x, y] = planet.center_pixels;
    const Vec2d nearest{
        std::clamp(x, 0.0, static_cast<double>(projection.viewport.width)),
        std::clamp(y, 0.0, static_cast<double>(projection.viewport.height))
    };
    const double air = planet.visual.atmosphere ? planet.visual.atmosphere->height_meters : 0.0;
    if ((planet.center_pixels - nearest).length() >
        planet.radius_pixels + air * projection.pixels_per_meter)
      continue;
    const double surface_distance = planet.camera_relative_meters.length() - planet.radius_meters;
    if (surface_distance < closest_surface) {
      closest_surface = surface_distance;
      visible = &planet;
    }
  }
  return visible ? visible : focused;
}

FlightLighting build_flight_lighting(
    const world::Universe &universe,
    const OrthographicProjection &projection,
    orbit::OriginId focus_origin,
    std::span<const PlanetDraw> planets,
    const PlanetDraw *terrain_body,
    const world::CelestialBody &sun,
    Vec2d camera_to_sun
) {
  const Vec2d pixels{
      static_cast<double>(projection.viewport.width),
      static_cast<double>(projection.viewport.height)
  };
  if (!(pixels.x > 0 && pixels.y > 0 && projection.pixels_per_meter > 0)) return {};
  const auto center = projection.unproject(pixels * 0.5);
  const auto to_view = [&](Vec2d camera_relative) {
    return (camera_relative - center).rotate(-projection.orientation_rad);
  };
  FlightLighting lighting{
      .view_size = pixels / projection.pixels_per_meter,
      .sun_center = to_view(camera_to_sun),
      .sun_radius = sun.config().radius_meters
  };
  const auto &origins = universe.orbital_origins();
  const auto *environment =
      terrain_body ? terrain_body
                   : lighting_body(planets, projection, origins.origin(focus_origin).name);
  if (!environment) return lighting;
  lighting.body_center = to_view(environment->camera_relative_meters);
  lighting.environment = sun_atmosphere(environment->visual, environment->radius_meters)
                             .value_or(SunAtmosphere{environment->radius_meters});

  const auto &current = origins.origin(universe.origin_id(environment->name));
  double strongest = 0.0;
  for (const auto &planet : planets) {
    if (planet.name == sun.name() || !planet.visual.planet_shine) continue;
    const auto &source = origins.origin(universe.origin_id(planet.name));
    if (source.id != current.id && current.parent != source.id && source.parent != current.id)
      continue;
    const auto position = to_view(planet.camera_relative_meters);
    const auto to_sun = universe.sample_live_body(sun.id(), source.id).value().state.position;
    const auto sunlight = compute_sunlight(to_sun);
    const auto &shine = *planet.visual.planet_shine;
    const auto color =
        shine.color.scale_rgb(shine.intensity * planet.visual.albedo_gain * sunlight.color[0]);
    // choose by potential brightness at the view center, so crossing the
    // source's terminator cannot switch contributors within a stationary scene
    const double ratio = planet.radius_meters / std::max(planet.radius_meters, position.length());
    const double strength = std::max({color.r, color.g, color.b}) * ratio * ratio;
    if (strength > strongest) {
      strongest = strength;
      lighting.shine = {
          position,
          planet.radius_meters,
          Vec2d{sunlight.direction[0], sunlight.direction[1]}.rotate(-projection.orientation_rad),
          {color.r, color.g, color.b}
      };
    }
  }
  return lighting;
}

} // namespace

Vec2d hud_text_position(const TextDraw &draw, const UiGrid &grid) {
  const auto extent = font7x9::layout(draw.text).extent;
  auto position = draw.offset_texels;
  switch (draw.anchor) {
  case HudAnchor::top_left: break;
  case HudAnchor::bottom_center:
    position.x += (grid.extent.width - extent.x) * 0.5;
    position.y += grid.extent.height - extent.y;
    break;
  case HudAnchor::bottom_right:
    position.x += grid.extent.width - extent.x;
    position.y += grid.extent.height - extent.y;
    break;
  }
  return {std::round(position.x), std::round(position.y)};
}

std::optional<HudControl> PresentedHudControls::button_at(Vec2d logical_pixels) const {
  if (logical.width <= 0 || logical.height <= 0) return {};
  const auto texels = grid.to_ui({
      logical_pixels.x * drawable.width / logical.width,
      logical_pixels.y * drawable.height / logical.height,
  });
  const auto contains = [&](const std::optional<HudControlButton> &button) {
    if (!button) return false;
    const auto offset = texels - button->position;
    return offset.x >= 0 && offset.y >= 0 && offset.x < button->extent.x &&
           offset.y < button->extent.y;
  };
  if (contains(velocity_reference)) return HudControl::velocity_reference;
  if (contains(altitude_reference)) return HudControl::altitude_reference;
  if (contains(auto_steer)) return HudControl::auto_steer;
  return {};
}

std::optional<PresentedHudControls> layout_hud_controls(
    const HudDrawData &hud, world::CraftId craft, Viewport logical, Viewport drawable
) {
  const auto grid = UiGrid::make(drawable);
  if (!grid || logical.width <= 0 || logical.height <= 0) return {};
  PresentedHudControls result{craft, logical, drawable, *grid, {}, {}, {}};
  const auto button = [&](std::optional<std::size_t> index,
                          HudControl control) -> std::optional<HudControlButton> {
    if (!index || *index >= hud.text.size()) return {};
    const auto &draw = hud.text[*index];
    return HudControlButton{
        control, hud_text_position(draw, *grid), font7x9::layout(draw.text).extent
    };
  };
  result.velocity_reference = button(hud.velocity_reference_text, HudControl::velocity_reference);
  result.altitude_reference = button(hud.altitude_reference_text, HudControl::altitude_reference);
  // the instrument rows are 11 texels apart, so their hit regions must not overlap
  if (result.velocity_reference) result.velocity_reference->extent.y = 11;
  if (result.altitude_reference) result.altitude_reference->extent.y = 11;
  result.auto_steer = button(hud.auto_steer_status_text, HudControl::auto_steer);
  return result;
}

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
    const camera::State &camera,
    Viewport viewport,
    std::span<const world::CraftId> craft_ids
) {
  if (viewport.width <= 0 || viewport.height <= 0) return false;
  camera::FocusState focus;
  try {
    focus = camera::focus_position(universe, camera.anchor());
  } catch (const std::out_of_range &) {
    return false;
  }
  const world::FixedFrame mount{{camera.world_offset(universe), 0.0}};
  const auto camera_frame =
      mount.snapshot({{universe.ut_sec(), {focus.position, focus.velocity}, focus.origin_id}});
  const auto projection = camera.projection(viewport);
  const auto overlaps = [&](double left, double top, double right, double bottom) {
    return right >= 0 && bottom >= 0 && left < viewport.width && top < viewport.height;
  };
  for (const auto id : craft_ids) {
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
        const auto corners = sprite->corners();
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

FlightDrawData build_flight(const camera::State &camera, const FlightBuildInputs &context) {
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
  result.orientation_rad = projection.orientation_rad;

  const auto sun = std::ranges::find_if(universe.bodies(), [](const auto &body) {
    return body.name() == "Sun";
  });
  const camera::FocusState focus = camera::focus_position(universe, camera.anchor());
  const auto camera_offset = camera.world_offset(universe);
  const world::FixedFrame camera_mount{{camera_offset, 0.0}};
  const auto view_frame =
      camera_mount.snapshot({{result.ut_sec, {focus.position, focus.velocity}, focus.origin_id}});

  const auto sun_position =
      sun != universe.bodies().end()
          ? universe.sample_live_body(sun->id(), focus.origin_id).value().state.position
          : Vec2d{};
  std::optional<std::size_t> terrain_body;

  for (const auto &body : universe.bodies()) {
    const auto visual =
        std::ranges::find_if(visuals, [&](const auto &v) { return v.name == body.name(); });
    if (visual == visuals.end())
      throw std::invalid_argument("missing visual for body " + body.name());
    const auto sample = universe.sample_live_body(body.id(), focus.origin_id).value();
    const Vec2d pos = sample.state.position - focus.position - camera_offset;
    const auto to_sun =
        sun != universe.bodies().end() ? sun_position - sample.state.position : Vec2d{};
    const auto sun_distance = to_sun.length();
    const auto insolation = compute_sunlight(to_sun);
    result.planets.push_back({
        body.name(),
        pos,
        projection.project(pos),
        body.config().radius_meters,
        body.config().radius_meters * pixels_per_meter,
        *visual,
        sun_distance > 0 ? (to_sun / sun_distance).rotate(-projection.orientation_rad) : Vec2d{},
        body.rotation().angle_rad(result.ut_sec) - projection.orientation_rad,
        insolation.color[0],
        !universe.orbital_origins().origin(universe.origin_id(body.name())).parent,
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
            const double camera_distance = pos.length();
            const Vec2d up = camera_distance > 0 ? -pos / camera_distance : Vec2d{0, 1};
            draw.up_normals.assign(4, {static_cast<float>(up.x), static_cast<float>(up.y)});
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
            draw.up_normals.reserve(2 * visible.surface.size());
            for (const auto &vertex : visible.surface) {
              const PointF up{
                  static_cast<float>(-vertex.inward.x), static_cast<float>(-vertex.inward.y)
              };
              draw.vertices.push_back(project(vertex.camera_relative_meters));
              draw.up_normals.push_back(up);
              draw.vertices.push_back(
                  project(vertex.camera_relative_meters + depth * vertex.inward)
              );
              draw.up_normals.push_back(up);
            }
          }
          result.terrain.push_back(std::move(draw));
          if (body.name() != "Sun") terrain_body = result.planets.size() - 1;
        }
      }
    }
  }

  if (sun != universe.bodies().end()) {
    result.lighting = build_flight_lighting(
        universe,
        projection,
        focus.origin_id,
        result.planets,
        terrain_body ? &result.planets[*terrain_body] : nullptr,
        *sun,
        sun_position - focus.position - camera_offset
    );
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
          result.orientation_rad,
          projection.project(center),
          AutoSteerPlacement::craft_center,
          context.maneuver_direction,
          context.auto_steer_target_rad,
          universe.autosteer_actuation_permitted(id)
      );
    }
    const auto craft_radius = universe.craft_interaction_radius_meters(id);
    const bool draw_sprites = !craft_radius || *craft_radius * pixels_per_meter >= 1.0;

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
          // a gimbaled nozzle sprite rotates its whole quad about the engine's
          // pivot, matching the physics and particle direction
          Vec2d pivot_meters{};
          double pivot_rotation_rad = 0.0;
          for (const auto &other : part.installed_plugins()) {
            const auto *engine =
                dynamic_cast<const craft::plugin::EnginePlugin *>(other.get());
            if (!engine) continue;
            if (const auto drive = engine->nozzle_sprite_drive(plugin->id())) {
              pivot_meters = drive->pivot_meters;
              pivot_rotation_rad = drive->angle_rad;
              break;
            }
          }
          // A sprite may extend beyond its collider. Test its projected quad independently
          // of the craft center and the reach of any mounted lights.
          const auto corners = sprite->corners(pivot_meters, pivot_rotation_rad);
          std::array<PointF, 4> pixels;
          for (std::size_t i = 0; i < corners.size(); ++i)
            pixels[i] = project(part_position + corners[i].rotate(pose.angle_rad));
          const auto [left, right] = std::ranges::minmax(pixels, {}, &PointF::x);
          const auto [top, bottom] = std::ranges::minmax(pixels, {}, &PointF::y);
          if (right.x < 0 || left.x > result.viewport.width || bottom.y < 0 ||
              top.y > result.viewport.height)
            continue;

          // the quad centroid in part axes, rotated about the pivot when gimbaled
          const Vec2d centroid =
              sprite->config().quad.center_meters.rotate_around(pivot_meters, pivot_rotation_rad);
          const Vec2d centroid_world = part_position + centroid.rotate(pose.angle_rad);
          const double sprite_angle =
              pose.angle_rad + sprite->config().quad.angle_rad + pivot_rotation_rad;
          result.sprites.push_back({
              id,
              part.part_id(),
              plugin->id(),
              centroid_world,
              project(centroid_world),
              sprite_angle - result.orientation_rad,
              sprite->config().quad.z_layer,
              sprite->visual(),
              pixels,
          });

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
        camera_offset
    );
  }

  // order sprites scene-wide by layer: larger z sits further behind, so it is
  // drawn first. keep the installation order within a layer.
  std::ranges::stable_sort(result.sprites, std::ranges::greater{}, &SpriteDraw::z_layer);

  append_flight_hud(result, universe, context.subject);
  return result;
}
} // namespace flop::view
