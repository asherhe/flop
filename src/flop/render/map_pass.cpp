#include "flop/render/map_pass.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "flop/render/background_pass.hpp"
#include "flop/render/pipeline_cache.hpp"
#include "flop/render/planet_pass.hpp"
#include "flop/render/shader/binding.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"
#include "flop/render/ui_pass.hpp"
#include "flop/view/font7x9.hpp"
#include "flop/view/map_draw_data.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/text_format.hpp"
#include "flop/view/trajectory_mesh.hpp"

namespace flop::render {
namespace {

constexpr auto scene_format = SDL_GPU_TEXTUREFORMAT_R16G16B16A16_FLOAT;
constexpr auto polar_grid_format = SDL_GPU_TEXTUREFORMAT_R8_UNORM;
constexpr material::BlendState opaque{{}, {}, false};
constexpr material::BlendState alpha{
    {material::BlendFactor::src_alpha, material::BlendFactor::one_minus_src_alpha},
    {material::BlendFactor::one, material::BlendFactor::one_minus_src_alpha}
};
constexpr material::BlendState add_grid{
    {material::BlendFactor::one, material::BlendFactor::one},
    {material::BlendFactor::zero, material::BlendFactor::one}
};
constexpr float soi_opacity = 5.0f / 255.0f;
constexpr shader::Float4 craft_marker_color{
    view::craft_trajectory_color.r,
    view::craft_trajectory_color.g,
    view::craft_trajectory_color.b,
    1.0f
};
constexpr float icon_tile_size = 16.0f;
constexpr float icon_atlas_size = 256.0f;
// RGB from Unity's Encounter Group prefab. Visibility supplies the alpha.
constexpr std::array encounter_colors_srgb{
    Color{0.21792093f, 0.62489283f, 0.90943396f},
    Color{0.61625f, 0.21960786f, 0.9098039f},
    Color{0.21960786f, 0.9098039f, 0.2854317f},
};

struct MapComposite {
  shader::Float4 source_rect;
  shader::Float4 extents;
};

struct PolarGridUniforms {
  shader::Float4 reference;
  shader::Float4 radial;
  shader::Float4 spacing;
  shader::Float4 next_spacing;
  shader::Float4 major_rings;
  shader::Float4 major_spokes;
  std::array<float, 4> blend;
};

shader::Float4 radial_reference(Vec2d offset) {
  const double radius = offset.length();
  const auto outward = radius > 0 ? offset / radius : Vec2d{1, 0};
  return {float(outward.x), float(outward.y), float(radius), 0};
}

PolarGridUniforms polar_grid_uniforms(
    const view::PolarGrid &grid,
    Vec2d reference,
    int texel_scale,
    float clip_texel_width,
    std::size_t clip_index
) {
  const auto offset = reference - grid.center_pixels;
  const double radius = offset.length();
  auto radial = radial_reference(offset);
  const double direction =
      (radius > 0 ? std::atan2(-offset.y, offset.x) : 0) + grid.orientation_rad;
  const double angle_step = 2 * std::numbers::pi / grid.spoke_count;
  const double next_angle_step = 2 * std::numbers::pi / grid.next_spoke_count;
  const double major_angle_step = 2 * std::numbers::pi / grid.major_spoke_count;
  const double next_major_angle_step = 2 * std::numbers::pi / grid.next_major_spoke_count;
  const auto ring_phase = [&](double spacing) {
    return float(view::polar_ring_phase(radius, grid.surface_radius_pixels, spacing));
  };
  radial[3] = ring_phase(grid.ring_spacing_pixels);
  return {
      {float(reference.x), float(reference.y), float(texel_scale), clip_texel_width},
      radial,
      {float(grid.ring_spacing_pixels),
       float(angle_step),
       float(std::remainder(direction, angle_step)),
       float(clip_index)},
      {float(grid.next_ring_spacing_pixels),
       ring_phase(grid.next_ring_spacing_pixels),
       float(next_angle_step),
       float(std::remainder(direction, next_angle_step))},
      {float(grid.major_ring_spacing_pixels),
       ring_phase(grid.major_ring_spacing_pixels),
       float(grid.next_major_ring_spacing_pixels),
       ring_phase(grid.next_major_ring_spacing_pixels)},
      {float(major_angle_step),
       float(std::remainder(direction, major_angle_step)),
       float(next_major_angle_step),
       float(std::remainder(direction, next_major_angle_step))},
      {grid.ring_blend,
       grid.spoke_blend,
       grid.major_spoke_blend,
       float(radius - grid.surface_radius_pixels)},
  };
}

struct Shape {
  shader::Float4 bounds;
  std::array<float, 3> silhouette;
  shader::Float4 color;
};

std::runtime_error failure(const char *operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

struct GridClipTexture {
  explicit GridClipTexture(SDL_GPUDevice *device) : device(device) {}
  GridClipTexture(const GridClipTexture &) = delete;
  GridClipTexture &operator=(const GridClipTexture &) = delete;
  ~GridClipTexture() {
    if (texture) SDL_ReleaseGPUTexture(device, texture);
    if (transfer) SDL_ReleaseGPUTransferBuffer(device, transfer);
  }

  void reserve(Uint32 texels) {
    if (width >= texels) return;
    GridClipTexture replacement(device);
    // a full row of four-float texels keeps the D3D12 upload pitch aligned
    replacement.width = std::bit_ceil(std::max(16u, texels));
    SDL_GPUTextureCreateInfo info{};
    info.type = SDL_GPU_TEXTURETYPE_2D;
    info.format = SDL_GPU_TEXTUREFORMAT_R32G32B32A32_FLOAT;
    info.usage = SDL_GPU_TEXTUREUSAGE_SAMPLER;
    info.width = replacement.width;
    info.height = info.layer_count_or_depth = info.num_levels = 1;
    info.sample_count = SDL_GPU_SAMPLECOUNT_1;
    replacement.texture = SDL_CreateGPUTexture(device, &info);
    if (!replacement.texture) throw failure("create map grid clip texture");
    const SDL_GPUTransferBufferCreateInfo upload{
        SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD,
        static_cast<Uint32>(replacement.width * sizeof(shader::Float4)),
        0,
    };
    replacement.transfer = SDL_CreateGPUTransferBuffer(device, &upload);
    if (!replacement.transfer) throw failure("create map grid clip transfer buffer");
    std::swap(texture, replacement.texture);
    std::swap(transfer, replacement.transfer);
    std::swap(width, replacement.width);
  }

  void upload(
      SDL_GPUCommandBuffer *commands, std::span<const view::PolarGridRegion> grids, Vec2d reference
  ) {
    const auto texels = static_cast<Uint32>(2 * grids.size());
    reserve(texels);
    auto *out = static_cast<shader::Float4 *>(SDL_MapGPUTransferBuffer(device, transfer, true));
    if (!out) throw failure("map grid clip transfer buffer");
    for (const auto &region : grids) {
      const auto offset = reference - region.grid.center_pixels;
      auto circle = radial_reference(offset);
      circle[3] = float(offset.length() - region.soi_radius_pixels);
      *out++ = circle;
      *out++ = {float(region.parent.value_or(0)), 0, 0, 0};
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);

    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy) throw failure("begin map grid clip upload");
    const SDL_GPUTextureTransferInfo source{transfer, 0, width, 1};
    SDL_GPUTextureRegion destination{};
    destination.texture = texture;
    destination.w = texels;
    destination.h = destination.d = 1;
    SDL_UploadToGPUTexture(copy, &source, &destination, true);
    SDL_EndGPUCopyPass(copy);
  }

  SDL_GPUDevice *device;
  SDL_GPUTexture *texture{};
  SDL_GPUTransferBuffer *transfer{};
  Uint32 width{};
};

shader::CameraUniforms camera_uniforms(view::Viewport pixels) {
  return {
      {2.0f / static_cast<float>(pixels.width),
       -2.0f / static_cast<float>(pixels.height),
       -1.0f,
       1.0f}
  };
}

double icon_width_pixels(const view::MapViewport &viewport, const view::UiGrid &grid) {
  // Express the displayed tile width in the same map pixels as the projected orbit.
  return icon_tile_size * grid.scale * double(viewport.source.width) / viewport.destination.width;
}

std::optional<Vec2d> map_ui_anchor(
    const view::MapViewport &viewport, const view::UiGrid &grid, Vec2d point
) {
  // Include the footprint of a rotated heading pointer at the crop edge.
  const auto display = viewport.to_drawable(point, 2 * int(icon_tile_size) * grid.scale);
  if (display) return grid.to_ui(*display);
  return std::nullopt;
}

view::PixelRect clip_label(Vec2d origin, Vec2d size, const view::UiGrid &grid) {
  const auto extent = grid.drawable_extent();
  const auto top_left = grid.to_drawable(origin);
  const auto bottom_right = grid.to_drawable(origin + size);
  const double left = std::max(grid.origin.x, top_left.x);
  const double top = std::max(grid.origin.y, top_left.y);
  const double right = std::min(bottom_right.x, grid.origin.x + extent.width);
  const double bottom = std::min(bottom_right.y, grid.origin.y + extent.height);
  if (left >= right || top >= bottom) return {};
  return {
      static_cast<int>(left),
      static_cast<int>(top),
      static_cast<int>(right - left),
      static_cast<int>(bottom - top)
  };
}

struct MapText {
  std::size_t index;
  view::PixelRect footprint;
  view::MapNameState state;
  shader::Float4 tint;
  std::string text;
  unsigned encounter_number{};
};

std::string format_ut(double ut) {
  const double magnitude = std::abs(ut);
  const auto days = std::floor(magnitude / 86400);
  const auto hours = static_cast<int>(std::fmod(magnitude, 86400) / 3600);
  const auto minutes = static_cast<int>(std::fmod(magnitude, 3600) / 60);
  const auto seconds = static_cast<int>(std::fmod(magnitude, 60));
  const auto day_prefix = days > 0 ? std::format("{:.0f}d ", days) : std::string{};
  return std::format(
      "{}{}{:02}:{:02}:{:02}s", ut < 0 ? "-" : "", day_prefix, hours, minutes, seconds
  );
}

Color encounter_color(unsigned number) {
  const auto index = (std::max(number, 1u) - 1) % encounter_colors_srgb.size();
  return encounter_colors_srgb[index].srgb_to_linear();
}

std::vector<UiSprite> map_sprites(
    const view::MapDrawData &map,
    const view::MapViewport &viewport,
    const view::UiGrid &grid,
    SDL_GPUTexture *atlas,
    SDL_GPUTexture *font,
    std::vector<view::PresentedMapLabel> &presented,
    std::vector<MapText> &names
) {
  std::vector<UiSprite> sprites;
  const auto add_icon = [&](float x, float y, float tile_x, float tile_y, shader::Float4 tint) {
    constexpr float span = icon_tile_size / icon_atlas_size;
    sprites.push_back(
        {atlas,
         {x, y, icon_tile_size, icon_tile_size},
         {tile_x / icon_atlas_size, tile_y / icon_atlas_size, span, span},
         tint}
    );
  };
  struct MarkerIcon {
    const view::MapOrbitMarkerDraw *marker;
    Vec2d texel;
    float alpha;
  };
  std::vector<MarkerIcon> markers;
  markers.reserve(map.orbit_markers.size());
  for (const auto &marker : map.orbit_markers) {
    const float alpha =
        marker.trajectory_opacity * marker.label_alpha(icon_width_pixels(viewport, grid));
    if (alpha == 0) continue;
    const auto anchor = map_ui_anchor(viewport, grid, marker.anchor_pixels);
    if (!anchor) continue;
    const Vec2d texel{std::round(anchor->x), std::round(anchor->y)};
    const auto duplicate = std::ranges::find_if(markers, [&](const MarkerIcon &icon) {
      return view::coincident_soi_markers(marker.id, texel, icon.marker->id, icon.texel);
    });
    if (duplicate == markers.end()) markers.push_back({&marker, texel, alpha});
    else if (
        marker.state > duplicate->marker->state ||
        (marker.state == duplicate->marker->state && alpha >= duplicate->alpha)
    )
      *duplicate = {&marker, texel, alpha};
  }

  // Paint selectable symbols above orbit markers, in the same order as the hit rectangles.
  for (std::size_t index = 0; index < markers.size(); ++index) {
    const auto &[source, texel, alpha] = markers[index];
    const auto &marker = *source;
    double center_x = texel.x;
    if (marker.id.crossing || marker.kind == view::OrbitMarkerKind::encounter) {
      // Repeated conjunctions and instantaneous SOI chains can land on the
      // same pixel. Keep every marker separately selectable at that anchor.
      const auto shares_anchor = [&](const MarkerIcon &other) {
        if (other.texel != texel || other.marker->id.craft != marker.id.craft) return false;
        if (marker.kind == view::OrbitMarkerKind::encounter)
          return other.marker->kind == marker.kind;
        return other.marker->id.crossing && other.marker->ut_sec == marker.ut_sec &&
               other.marker->id.maneuver_source == marker.id.maneuver_source;
      };
      const auto count = std::ranges::count_if(markers, shares_anchor);
      const auto before = std::ranges::count_if(std::span{markers}.first(index), shares_anchor);
      center_x +=
          (static_cast<double>(before) - (static_cast<double>(count) - 1) / 2) * icon_tile_size;
    }
    const float left = static_cast<float>(center_x) - icon_tile_size * 0.5f;
    const float y = static_cast<float>(texel.y);
    shader::Float4 text_tint{1, 1, 1, alpha};
    const auto orbit_color = marker.forecast_color.value_or(view::craft_trajectory_color);
    switch (marker.kind) {
    case view::OrbitMarkerKind::periapsis:
    case view::OrbitMarkerKind::apoapsis: {
      const float top = y - icon_tile_size;
      const float tile_x = marker.kind == view::OrbitMarkerKind::periapsis ? 16.0f : 32.0f;
      const auto apsis_color =
          marker.forecast_color.value_or(view::craft_trajectory_color.srgb_to_linear());
      const auto color = shader::Float4{apsis_color.r, apsis_color.g, apsis_color.b, alpha};

      add_icon(left, top, 0.0f, 32, color);
      add_icon(left, top, tile_x, 32, {1, 1, 1, alpha});
      break;
    }
    case view::OrbitMarkerKind::soi_capture:
      add_icon(
          left,
          y - icon_tile_size * 0.5f,
          48.0f,
          32,
          {orbit_color.r, orbit_color.g, orbit_color.b, alpha}
      );
      break;
    case view::OrbitMarkerKind::soi_escape:
      add_icon(
          left,
          y - icon_tile_size * 0.5f,
          64.0f,
          32,
          {orbit_color.r, orbit_color.g, orbit_color.b, alpha}
      );
      break;
    case view::OrbitMarkerKind::encounter: {
      const auto color = marker.forecast_color.value_or(encounter_color(marker.encounter_number));
      text_tint = {color.r, color.g, color.b, alpha};
      add_icon(left, y - icon_tile_size, 0, 32, text_tint);
      break;
    }
    }
    const auto [x, top, w, h] = sprites.back().bounds;
    double hit_left = x;
    double hit_right = x + w;
    if (marker.kind == view::OrbitMarkerKind::encounter) {
      const auto run = view::font7x9::layout(std::to_string(marker.encounter_number));
      const Vec2d origin{std::floor(x + (w - run.extent.x) / 2), top + 2};
      if (run.extent.x > w) {
        append_text_sprites(
            sprites, font, run, origin + Vec2d{1, 1}, grid.extent, {0, 0, 0, alpha}
        );
      }
      append_text_sprites(sprites, font, run, origin, grid.extent, {1, 1, 1, alpha});
      hit_left = std::min(hit_left, origin.x);
      hit_right = std::max(hit_right, origin.x + run.extent.x);
    }
    const auto symbol = clip_label({hit_left, top}, {hit_right - hit_left, h}, grid);
    if (!symbol.width) continue;
    presented.push_back({marker.id, symbol, {}});
    if (marker.text_alpha == 0) continue;
    text_tint[3] *= marker.text_alpha;
    const bool apsis = marker.kind == view::OrbitMarkerKind::periapsis ||
                       marker.kind == view::OrbitMarkerKind::apoapsis;
    std::string text;
    if (apsis) text = view::format_distance(marker.distance_meters);
    else if (marker.kind == view::OrbitMarkerKind::encounter) {
      text = view::format_distance(marker.distance_meters);
      if (!marker.approach_eta.empty()) text = marker.approach_eta + "\n" + text;
      if (!marker.repeated_approach_eta.empty()) text += "\nAgain " + marker.repeated_approach_eta;
    } else
      text = std::format(
          "{}{}{}\nUT {}",
          marker.kind == view::OrbitMarkerKind::soi_capture ? "SOI capture" : "SOI escape",
          marker.crossing_body.empty() ? "" : " ",
          marker.crossing_body,
          format_ut(marker.ut_sec)
      );
    names.push_back(
        {presented.size() - 1,
         {int(hit_left), int(top), int(hit_right - hit_left), int(h)},
         marker.state,
         text_tint,
         std::move(text),
         marker.encounter_number}
    );
  }
  for (const auto &body : map.bodies) {
    const auto center = map_ui_anchor(viewport, grid, body.center_pixels);
    if (!center) continue;
    const float alpha = body.label_alpha(icon_width_pixels(viewport, grid));
    if (alpha == 0) continue;
    const float x = static_cast<float>(std::round(center->x)) - icon_tile_size * 0.5f;
    const float y = static_cast<float>(std::round(center->y)) - icon_tile_size * 0.5f;
    const float tile_x = body.root ? 0.0f : icon_tile_size;
    add_icon(x + 1, y + 1, tile_x, 0, {0, 0, 0, 0.85f * alpha});
    add_icon(x, y, tile_x, 0, {body.color.r, body.color.g, body.color.b, alpha});
  }
  for (const auto &symbol : map.craft_symbols) {
    const auto center = map_ui_anchor(viewport, grid, symbol.center_pixels);
    if (!center) continue;
    const float x = static_cast<float>(std::round(center->x));
    const float y = static_cast<float>(std::round(center->y));

    // The atlas pointer starts at 45 degrees clockwise from the craft's forward axis.
    const double rotation = -(symbol.heading_rad + std::numbers::pi / 4.0);
    const float c = static_cast<float>(std::cos(rotation));
    const float s = static_cast<float>(std::sin(rotation));
    constexpr float heading_span = 32.0f / icon_atlas_size;
    sprites.push_back(
        {atlas,
         {x - 16, y - 16, 32, 32},
         {80.0f / icon_atlas_size, 0, heading_span, heading_span},
         {1, 1, 1, 1},
         {c, s, -s, c}}
    );
    add_icon(x - 8, y - 8, 0, 16, {1, 1, 1, 1});
  }
  return sprites;
}

struct MapNamePosition {
  view::MapLabelId id;
  view::MapNameMotion motion;
};

void append_map_labels(
    const view::MapDrawData &map,
    const view::MapViewport &viewport,
    const view::UiGrid &grid,
    SDL_GPUTexture *font,
    std::vector<view::PresentedMapLabel> &presented,
    std::vector<MapText> &names,
    std::vector<UiSprite> &sprites,
    std::vector<MapNamePosition> &positions
) {
  using namespace view::font7x9;
  for (const auto &label : map.labels) {
    const auto *body = label.body_index ? &map.bodies[*label.body_index] : nullptr;
    const auto disc =
        body ? std::optional{view::MapBodyDisc{body->center_pixels, body->radius_pixels}}
             : std::nullopt;
    const bool menu_anchor =
        map.context_menu && map.context_menu->label == view::MapLabelId{label.id};
    const auto anchor = map_ui_anchor(viewport, grid, label.anchor_pixels);
    if (!anchor) {
      if (menu_anchor || disc) {
        if (const auto point = viewport.to_drawable_unclipped(label.anchor_pixels))
          presented.push_back({label.id, {}, {}, *point, disc});
      }
      continue;
    }
    const float alpha = body ? body->label_alpha(icon_width_pixels(viewport, grid)) : 1.0f;
    const Vec2d center{std::round(anchor->x), std::round(anchor->y)};
    constexpr double half_icon = icon_tile_size * 0.5;
    const auto symbol =
        alpha == 0
            ? view::PixelRect{}
            : clip_label(
                  center - Vec2d{half_icon, half_icon}, {icon_tile_size, icon_tile_size}, grid
              );
    // A body disc can open a menu even when its icon has faded.
    if (!symbol.width && !menu_anchor && !disc) continue;
    presented.push_back({label.id, symbol, {}, grid.to_drawable(center), disc});
    if (!symbol.width || label.text_alpha == 0) continue;
    // Keep the craft's heading pointer clear without expanding its click area.
    const int half = std::holds_alternative<world::CraftId>(label.id) ? 16 : 8;
    names.push_back(
        {presented.size() - 1,
         {int(center.x) - half, int(center.y) - half, 2 * half, 2 * half},
         label.state,
         {1, 1, 1, alpha * label.text_alpha},
         label.name}
    );
  }
  if (map.reset_label_positions || names.empty()) positions.clear();
  if (names.empty()) return;
  std::vector<MapNamePosition> placed;
  placed.reserve(names.size());

  const auto is_target_endpoint = [&](const MapText &name) {
    const auto *id = std::get_if<view::OrbitMarkerId>(&presented[name.index].id);
    return id && id->target_endpoint;
  };
  // Give the craft-side readout first choice. Preserve symbol order for picking.
  std::ranges::stable_sort(names, std::greater{}, [&](const MapText &name) {
    return std::tuple{name.state, !is_target_endpoint(name)};
  });
  std::vector<view::PixelRect> occupied;
  occupied.reserve(sprites.size() + names.size());
  for (const auto &sprite : sprites) {
    const auto &[x, y, w, h] = sprite.bounds;
    occupied.push_back({int(x), int(y), int(w), int(h)});
  }
  const view::PixelRect bounds{0, 0, grid.extent.width, grid.extent.height};
  for (const auto &name : names) {
    auto &label = presented[name.index];
    auto run = layout(name.text);
    if (is_target_endpoint(name)) {
      const auto event_id = view::pin_id(label.id);
      const bool craft_readout = std::ranges::any_of(presented, [&](const auto &other) {
        return other.name.width > 0 && view::pin_id(other.id) == event_id;
      });
      // Use the target endpoint for the readout if the craft label could not fit.
      if (craft_readout) run = layout(std::format("Approach {}: Target", name.encounter_number));
    }
    if (run.glyphs.empty()) continue;
    const auto rect = view::place_map_name(
        name.footprint, {int(run.extent.x), int(run.extent.y)}, bounds, occupied
    );
    if (!rect.width) continue;
    occupied.push_back(rect);
    // Tween only the offset so the text still follows its projected anchor immediately.
    const Vec2d anchor{double(name.footprint.x), double(name.footprint.y)};
    const Vec2d destination{double(rect.x), double(rect.y)};
    const auto previous = std::ranges::find(positions, label.id, &MapNamePosition::id);
    auto motion =
        previous == positions.end() ? view::MapNameMotion(destination - anchor) : previous->motion;
    const auto position = anchor + motion.move_to(destination - anchor, map.label_elapsed_sec);
    placed.push_back({label.id, motion});
    const Vec2d origin{std::round(position.x), std::round(position.y)};
    label.name = clip_label(origin, run.extent, grid);
    append_text_sprites(
        sprites, font, run, origin + Vec2d{1, 1}, grid.extent, {0, 0, 0, 0.85f * name.tint[3]}
    );
    append_text_sprites(sprites, font, run, origin, grid.extent, name.tint);
  }
  positions = std::move(placed);
}

// Lengths are in UI texels. Degenerate triangles join the dash strips.
std::vector<Vec2d> dashed_line(
    Vec2d from, Vec2d to, const view::UiGrid &grid, double dash, double gap, double width
) {
  from = grid.to_ui(from);
  to = grid.to_ui(to);
  const auto delta = to - from;
  const auto length = delta.length();
  if (!std::isfinite(length) || length <= 0) return {};
  const auto range = view::clip_chord(from, to, grid.extent, width);
  if (!range) return {};
  const auto start = from + delta * range->first;
  const auto direction = delta / length;
  const Vec2d normal{-direction.y * width * 0.5, direction.x * width * 0.5};
  const double pitch = dash + gap;
  const double visible = std::min(
      (range->last - range->first) * length,
      std::hypot(grid.extent.width + 2 * width, grid.extent.height + 2 * width)
  );
  std::vector<Vec2d> strip;
  for (double d = -std::fmod(range->first * length, pitch); d < visible; d += pitch) {
    if (d + dash <= 0) continue;
    const auto head = start + direction * std::max(d, 0.0);
    const auto tail = start + direction * std::min(d + dash, visible);
    const auto first = grid.to_drawable(head + normal);
    if (!strip.empty()) {
      strip.push_back(strip.back());
      strip.push_back(first);
    }
    strip.insert(
        strip.end(),
        {first,
         grid.to_drawable(head - normal),
         grid.to_drawable(tail + normal),
         grid.to_drawable(tail - normal)}
    );
  }
  return strip;
}

// Pixel position, sweep position, and opacity multiplier.
using TrajectoryVertex = std::array<float, 4>;

using OrbitStrips = std::span<const view::MapOrbitStripDraw>;

struct TrajectoryStyle {
  shader::Float4 color;
  float sweep_phase;
};

struct TrajectoryBuffers {
  explicit TrajectoryBuffers(SDL_GPUDevice *device) : device(device) {}
  TrajectoryBuffers(const TrajectoryBuffers &) = delete;
  TrajectoryBuffers &operator=(const TrajectoryBuffers &) = delete;
  ~TrajectoryBuffers() {
    if (vertices) SDL_ReleaseGPUBuffer(device, vertices);
    if (transfer) SDL_ReleaseGPUTransferBuffer(device, transfer);
  }

  void reserve(Uint32 bytes) {
    if (bytes <= capacity) return;
    TrajectoryBuffers replacement(device);
    const SDL_GPUBufferCreateInfo buffer_info{SDL_GPU_BUFFERUSAGE_VERTEX, bytes, 0};
    replacement.vertices = SDL_CreateGPUBuffer(device, &buffer_info);
    if (!replacement.vertices) throw failure("create trajectory vertex buffer");
    const SDL_GPUTransferBufferCreateInfo transfer_info{
        SDL_GPU_TRANSFERBUFFERUSAGE_UPLOAD, bytes, 0
    };
    replacement.transfer = SDL_CreateGPUTransferBuffer(device, &transfer_info);
    if (!replacement.transfer) throw failure("create trajectory transfer buffer");
    std::swap(vertices, replacement.vertices);
    std::swap(transfer, replacement.transfer);
    capacity = bytes;
  }

  bool upload(SDL_GPUCommandBuffer *commands, std::span<const OrbitStrips> layers) {
    constexpr auto max_vertices = std::numeric_limits<Uint32>::max() / sizeof(TrajectoryVertex);
    std::size_t count = 0;
    for (const auto &layer : layers) {
      for (const auto &strip : layer) {
        if (strip.vertices.size() < 3) continue;
        if (strip.vertices.size() > max_vertices - count)
          throw std::length_error("trajectory vertex buffer");
        count += strip.vertices.size();
      }
    }
    if (count == 0) return false;
    const auto bytes = static_cast<Uint32>(count * sizeof(TrajectoryVertex));
    reserve(bytes);

    auto *vertex =
        static_cast<TrajectoryVertex *>(SDL_MapGPUTransferBuffer(device, transfer, true));
    if (!vertex) throw failure("map trajectory transfer buffer");
    for (const auto &layer : layers) {
      for (const auto &strip : layer) {
        if (strip.vertices.size() < 3) continue;
        const bool swept = strip.sweep.size() == strip.vertices.size();
        const bool has_opacity = strip.vertex_opacity.size() == strip.vertices.size();
        for (std::size_t i = 0; i < strip.vertices.size(); ++i) {
          const auto point = strip.vertices[i];
          *vertex++ = {
              static_cast<float>(point.x),
              static_cast<float>(point.y),
              swept ? strip.sweep[i] : -1.0f,
              has_opacity ? strip.vertex_opacity[i] : 1.0f,
          };
        }
      }
    }
    SDL_UnmapGPUTransferBuffer(device, transfer);
    auto *copy = SDL_BeginGPUCopyPass(commands);
    if (!copy) throw failure("begin trajectory upload");
    const SDL_GPUTransferBufferLocation source{transfer, 0};
    const SDL_GPUBufferRegion destination{vertices, 0, bytes};
    SDL_UploadToGPUBuffer(copy, &source, &destination, true);
    SDL_EndGPUCopyPass(copy);
    return true;
  }

  SDL_GPUDevice *device;
  SDL_GPUBuffer *vertices{};
  SDL_GPUTransferBuffer *transfer{};
  Uint32 capacity{};
};

} // namespace

struct MapPass::Drawing {
  SDL_GPUGraphicsPipeline *body_pipeline;
  SDL_GPUGraphicsPipeline *soi_pipeline;
  SDL_GPUGraphicsPipeline *trajectory_pipeline;
  shader::UniformBuffer<shader::CameraUniforms> camera;
  shader::UniformBuffer<shader::CameraUniforms> trajectory_projection;
  shader::UniformBuffer<TrajectoryStyle> trajectory_style;
  shader::UniformBuffer<Shape> shape;
  SDL_GPUTexture *icon_atlas;
  SDL_GPUTexture *font_atlas{};
  std::unique_ptr<TrajectoryBuffers> trajectory;
  std::vector<std::byte> scratch;
  std::vector<MapNamePosition> name_positions{};
  SDL_GPUGraphicsPipeline *composite_pipeline;
  shader::UniformBuffer<MapComposite> composite;
  shader::TextureSlot world;
  shader::TextureSlot orbits;
  shader::TextureSlot coverage;
  shader::TextureSlot trajectories;
  shader::TextureSlot planet_coverage;
  SDL_GPUSampler *sampler;
  SDL_GPUGraphicsPipeline *polar_grid_overlay_pipeline;
  shader::TextureSlot polar_grid_texture;
  SDL_GPUGraphicsPipeline *polar_grid_pipeline;
  shader::UniformBuffer<PolarGridUniforms> polar_grid;
  shader::TextureSlot polar_grid_clip_slot;
  std::unique_ptr<GridClipTexture> polar_grid_clips;
  SDL_GPUTexture *solid{};
  SDL_GPUTexture *symbols_atlas{};

  void draw_trajectories(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      const shader::CameraUniforms &projection,
      std::span<const OrbitStrips> layers,
      const view::MapSweep &sweep
  ) {
    SDL_BindGPUGraphicsPipeline(pass, trajectory_pipeline);
    shader::push_uniforms(commands, trajectory_projection, projection, scratch);
    const SDL_GPUBufferBinding binding{trajectory->vertices, 0};
    SDL_BindGPUVertexBuffers(pass, 0, &binding, 1);
    Uint32 first = 0;
    std::optional<shader::Float4> previous_color;
    const float sweep_phase = sweep.active ? sweep.phase : -1.0f;
    for (const auto &layer : layers) {
      for (const auto &strip : layer) {
        if (strip.vertices.size() < 3) continue;
        const auto tint = strip.color;
        const shader::Float4 color{tint.r, tint.g, tint.b, tint.a};
        if (color != previous_color) {
          shader::push_uniforms(
              commands, trajectory_style, TrajectoryStyle{color, sweep_phase}, scratch
          );
          previous_color = color;
        }
        const auto count = static_cast<Uint32>(strip.vertices.size());
        SDL_DrawGPUPrimitives(pass, count, 1, first, 0);
        first += count;
      }
    }
  }

  void draw(
      SDL_GPUCommandBuffer *commands,
      SDL_GPURenderPass *pass,
      view::Viewport viewport,
      Vec2d center,
      double radius,
      shader::Float4 color
  ) {
    if (!is_finite(center) || !std::isfinite(radius) || radius <= 0) return;
    // clip the quad while the projected geometry is still in double
    const double left = std::max(0.0, center.x - radius);
    const double top = std::max(0.0, center.y - radius);
    const double right = std::min(static_cast<double>(viewport.width), center.x + radius);
    const double bottom = std::min(static_cast<double>(viewport.height), center.y + radius);
    if (right <= left || bottom <= top) return;
    const Shape inputs{
        {static_cast<float>(left),
         static_cast<float>(top),
         static_cast<float>(right - left),
         static_cast<float>(bottom - top)},
        {static_cast<float>(center.x), static_cast<float>(center.y), static_cast<float>(radius)},
        color
    };
    shader::push_uniforms(commands, shape, inputs, scratch);
    SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
  }
};

MapPass::MapPass(
    SDL_GPUDevice *device,
    const shader::ShaderRegistry &shaders,
    shader::ShaderFormat format,
    PipelineCache &pipelines,
    SDL_GPUTextureFormat output_format,
    SDL_GPUSampler *nearest_sampler
) :
    device_(device), planets_(
                         std::make_unique<PlanetPass>(
                             device, shaders, format, pipelines, scene_format, nearest_sampler
                         )
                     ),
    post_process_(device, shaders, pipelines, scene_format, nearest_sampler) {
  const auto &shader = shaders.find("shader:map/shape");
  const auto &trajectory = shaders.find("shader:map/trajectory");
  const auto &composite = shaders.find("shader:map/composite");
  const auto &grid = shaders.find("shader:map/polar_grid");
  const auto &grid_overlay = shaders.find("shader:map/polar_grid_overlay");
  const auto camera_binding = [format](const shader::Shader &program) {
    return shader::prepare_uniform_buffer<shader::CameraUniforms>(
        program,
        format,
        "Camera",
        {{"pixel_to_clip",
          shader::uniform_source<shader::CameraUniforms, &shader::CameraUniforms::pixel_to_clip>()}}
    );
  };
  drawing_ = std::make_unique<Drawing>(Drawing{
      pipelines.get(shader, opaque, scene_format),
      pipelines.get(shader, alpha, scene_format),
      pipelines.get(trajectory, alpha, scene_format, PipelineCache::VertexLayout::trajectory),
      camera_binding(shader),
      camera_binding(trajectory),
      shader::prepare_uniform_buffer<TrajectoryStyle>(
          trajectory,
          format,
          "TrajectoryStyle",
          {{"trajectory_color", shader::uniform_source<TrajectoryStyle, &TrajectoryStyle::color>()},
           {"sweep_phase",
            shader::uniform_source<TrajectoryStyle, &TrajectoryStyle::sweep_phase>()}}
      ),
      shader::prepare_uniform_buffer<Shape>(
          shader,
          format,
          "MapShape",
          {{"bounds", shader::uniform_source<Shape, &Shape::bounds>()},
           {"silhouette", shader::uniform_source<Shape, &Shape::silhouette>()},
           {"shape_color", shader::uniform_source<Shape, &Shape::color>()}}
      ),
      nullptr,
      nullptr,
      std::make_unique<TrajectoryBuffers>(device),
      {},
      {},
      pipelines.get(composite, opaque, output_format),
      shader::prepare_uniform_buffer<MapComposite>(
          composite,
          format,
          "MapComposite",
          {{"source_rect", shader::uniform_source<MapComposite, &MapComposite::source_rect>()},
           {"extents", shader::uniform_source<MapComposite, &MapComposite::extents>()}}
      ),
      shader::find_texture_slot(composite, format, "world"),
      shader::find_texture_slot(composite, format, "orbits"),
      shader::find_texture_slot(composite, format, "coverage"),
      shader::find_texture_slot(composite, format, "trajectories"),
      shader::find_texture_slot(composite, format, "planet_coverage"),
      nearest_sampler,
      pipelines.get(grid_overlay, add_grid, scene_format),
      shader::find_texture_slot(grid_overlay, format, "grid"),
      pipelines.get(grid, opaque, polar_grid_format),
      shader::prepare_uniform_buffer<PolarGridUniforms>(
          grid,
          format,
          "PolarGrid",
          {{"reference_pixel",
            shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::reference>()},
           {"radial", shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::radial>()},
           {"spacing", shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::spacing>()},
           {"next_spacing",
            shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::next_spacing>()},
           {"major_rings",
            shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::major_rings>()},
           {"major_spokes",
            shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::major_spokes>()},
           {"lod_blend", shader::uniform_source<PolarGridUniforms, &PolarGridUniforms::blend>()}}
      ),
      shader::find_texture_slot(grid, format, "grid_clips"),
      std::make_unique<GridClipTexture>(device)
  });
}

MapPass::~MapPass() {
  if (display_) SDL_ReleaseGPUTexture(device_, display_);
  if (scene_) SDL_ReleaseGPUTexture(device_, scene_);
  if (orbits_) SDL_ReleaseGPUTexture(device_, orbits_);
  if (trajectories_) SDL_ReleaseGPUTexture(device_, trajectories_);
  if (planet_coverage_) SDL_ReleaseGPUTexture(device_, planet_coverage_);
  if (polar_grid_) SDL_ReleaseGPUTexture(device_, polar_grid_);
}

void MapPass::prepare(
    TextureCache &textures,
    const view::MapDrawData &map,
    std::span<const config::BodyVisualConfig> visuals
) {
  post_process_.prepare(textures);
  if (!drawing_->solid) drawing_->solid = textures.get_solid({1, 1, 1, 1}, ColorSpace::linear);
  planets_->prepare(textures, map, visuals);
  if (!drawing_->icon_atlas)
    drawing_->icon_atlas = textures.get("assets/shared/ui/icons.png", ColorSpace::srgb);
  if (!drawing_->font_atlas)
    drawing_->font_atlas = textures.get("assets/shared/ui/font7x9.png", ColorSpace::srgb);
  if (!drawing_->symbols_atlas)
    drawing_->symbols_atlas = textures.get("assets/shared/ui/symbols.png", ColorSpace::srgb);
}

void MapPass::resize(view::Viewport viewport) {
  if (scene_ && extent_.width == viewport.width && extent_.height == viewport.height) return;
  SDL_GPUTextureCreateInfo info{};
  info.type = SDL_GPU_TEXTURETYPE_2D;
  info.format = scene_format;
  info.usage = SDL_GPU_TEXTUREUSAGE_COLOR_TARGET | SDL_GPU_TEXTUREUSAGE_SAMPLER;
  info.width = static_cast<Uint32>(viewport.width);
  info.height = static_cast<Uint32>(viewport.height);
  info.layer_count_or_depth = info.num_levels = 1;
  info.sample_count = SDL_GPU_SAMPLECOUNT_1;
  const auto release = [this](SDL_GPUTexture *texture) { SDL_ReleaseGPUTexture(device_, texture); };
  const auto create = [&](const char *operation) {
    std::unique_ptr<SDL_GPUTexture, decltype(release)> texture{
        SDL_CreateGPUTexture(device_, &info), release
    };
    if (!texture) throw failure(operation);
    return texture;
  };
  auto scene = create("create map scene texture");
  auto display = create("create map display texture");
  auto planet_coverage = create("create map planet coverage texture");
  const auto grid = view::UiGrid::make(viewport);
  info.width = grid ? static_cast<Uint32>(grid->extent.width) : 1;
  info.height = grid ? static_cast<Uint32>(grid->extent.height) : 1;
  auto orbits = create("create map orbit texture");
  auto trajectories = create("create map trajectories texture");
  info.format = polar_grid_format;
  auto polar_grid = create("create map polar grid texture");
  if (scene_) release(scene_);
  if (display_) release(display_);
  if (orbits_) release(orbits_);
  if (trajectories_) release(trajectories_);
  if (planet_coverage_) release(planet_coverage_);
  if (polar_grid_) release(polar_grid_);
  scene_ = scene.release();
  display_ = display.release();
  orbits_ = orbits.release();
  trajectories_ = trajectories.release();
  planet_coverage_ = planet_coverage.release();
  polar_grid_ = polar_grid.release();
  extent_ = viewport;
}

std::vector<view::PresentedMapLabel> MapPass::record(
    SDL_GPUCommandBuffer *commands,
    SDL_GPUTexture *output,
    const view::MapDrawData &map,
    const view::MapViewport &viewport,
    const view::PostProcessSettings &settings,
    UiPass &ui,
    const view::ManeuverEditorLayout *editor,
    BackgroundPass *background,
    view::BackgroundFraming background_framing
) {
  resize(map.viewport);
  std::vector<view::MapOrbitStripDraw> connectors;
  const auto world_grid = view::UiGrid::make(map.viewport);
  if (world_grid) {
    for (const auto &connector : map.approach_connectors) {
      connectors.push_back(
          {dashed_line(connector.craft_pixels, connector.target_pixels, *world_grid, 5, 3, 1.25),
           connector.forecast_color.value_or(encounter_color(connector.number))}
      );
    }
  }
  const std::array<OrbitStrips, 3> layers{map.body_orbit_strips, map.trajectory_strips, connectors};
  const bool has_trajectory = world_grid && drawing_->trajectory->upload(commands, layers);
  const bool has_polar_grid = world_grid && !map.polar_grids.empty();
  const Vec2d grid_reference{map.viewport.width * 0.5, map.viewport.height * 0.5};
  if (has_polar_grid) drawing_->polar_grid_clips->upload(commands, map.polar_grids, grid_reference);

  SDL_GPUColorTargetInfo target{};
  target.load_op = SDL_GPU_LOADOP_CLEAR;
  target.store_op = SDL_GPU_STOREOP_STORE;
  if (world_grid) {
    const auto projection = camera_uniforms(world_grid->drawable_extent());
    if (has_polar_grid) {
      // children replace the grid through their SOI, including the gaps between their lines
      target.texture = polar_grid_;
      auto *grid_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
      if (!grid_pass) throw failure("begin map polar grid pass");
      const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> grid{
          grid_pass, SDL_EndGPURenderPass
      };
      const auto &clips = *drawing_->polar_grid_clips;
      SDL_BindGPUGraphicsPipeline(grid_pass, drawing_->polar_grid_pipeline);
      shader::bind_texture(
          grid_pass, drawing_->polar_grid_clip_slot, clips.texture, drawing_->sampler
      );
      for (std::size_t index = 0; index < map.polar_grids.size(); ++index) {
        const auto &region = map.polar_grids[index];
        const auto [x, y, width, height] = region.bounds;
        const int scale = world_grid->scale;
        const int right = std::min(world_grid->extent.width, (x + width + scale - 1) / scale);
        const int bottom = std::min(world_grid->extent.height, (y + height + scale - 1) / scale);
        const SDL_Rect scissor{
            x / scale,
            y / scale,
            right - x / scale,
            bottom - y / scale,
        };
        if (scissor.w <= 0 || scissor.h <= 0) continue;
        SDL_SetGPUScissor(grid_pass, &scissor);
        shader::push_uniforms(
            commands,
            drawing_->polar_grid,
            polar_grid_uniforms(
                region.grid, grid_reference, scale, 1.0f / float(clips.width), index
            ),
            drawing_->scratch
        );
        SDL_DrawGPUPrimitives(grid_pass, 4, 1, 0, 0);
      }
    }
    target.texture = orbits_;
    auto *orbit_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!orbit_pass) throw failure("begin map orbit pass");
    std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> orbits{
        orbit_pass, SDL_EndGPURenderPass
    };
    if (!map.spheres_of_influence.empty()) {
      SDL_BindGPUGraphicsPipeline(orbit_pass, drawing_->soi_pipeline);
      shader::push_uniforms(commands, drawing_->camera, projection, drawing_->scratch);
      for (const auto &soi : map.spheres_of_influence) {
        drawing_->draw(
            commands,
            orbit_pass,
            map.viewport,
            soi.center_pixels,
            soi.radius_pixels,
            {1.0f, 1.0f, 1.0f, soi_opacity * static_cast<float>(soi.visibility)}
        );
      }
    }
    if (has_polar_grid) {
      SDL_BindGPUGraphicsPipeline(orbit_pass, drawing_->polar_grid_overlay_pipeline);
      shader::bind_texture(
          orbit_pass, drawing_->polar_grid_texture, polar_grid_, drawing_->sampler
      );
      SDL_DrawGPUPrimitives(orbit_pass, 4, 1, 0, 0);
    }
    orbits.reset();
    target.texture = trajectories_;
    auto *trajectory_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!trajectory_pass) throw failure("begin map trajectory pass");
    const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> trajectory{
        trajectory_pass, SDL_EndGPURenderPass
    };
    if (has_trajectory)
      drawing_->draw_trajectories(commands, trajectory_pass, projection, layers, map.sweep);
  }
  target.texture = scene_;
  // World alpha carries accumulated foreground coverage. The post-processor reads RGB.
  target.clear_color = {0.0005f, 0.0005f, 0.0005f, 0.0f};
  auto *body_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!body_pass) throw failure("begin map body pass");
  std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> bodies{
      body_pass, SDL_EndGPURenderPass
  };
  // draw the star field first so map bodies and orbits draw over it; the map's own
  // post-process exposure then fades or reveals it just as in flight view.
  if (background && background_framing.viewport.width > 0 &&
      background_framing.viewport.height > 0 && background_framing.tiles_per_pixel > 0.0)
    background->record(commands, body_pass, background_framing);
  SDL_BindGPUGraphicsPipeline(body_pass, drawing_->body_pipeline);
  shader::push_uniforms(
      commands, drawing_->camera, camera_uniforms(map.viewport), drawing_->scratch
  );
  for (const auto &body : map.bodies) {
    if (planets_->can_draw(body)) continue;
    const auto tint = body.color.scale_rgb(body.root ? 2.0 : 1.0);
    const shader::Float4 color{tint.r, tint.g, tint.b, 1.0f};
    drawing_->draw(
        commands, body_pass, map.viewport, body.center_pixels, body.radius_pixels, color
    );
  }
  bodies.reset();
  planets_->record(commands, scene_, map);

  if (world_grid) {
    target.texture = planet_coverage_;
    target.clear_color = {0, 0, 0, 0};
    auto *pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!pass) throw failure("begin map planet coverage pass");
    const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> coverage{
        pass, SDL_EndGPURenderPass
    };
    SDL_BindGPUGraphicsPipeline(pass, drawing_->body_pipeline);
    shader::push_uniforms(
        commands, drawing_->camera, camera_uniforms(map.viewport), drawing_->scratch
    );
    for (const auto &body : map.bodies)
      drawing_->draw(
          commands, pass, map.viewport, body.center_pixels, body.radius_pixels, {0, 0, 0, 1}
      );
  }

  post_process_.record(
      commands,
      scene_,
      display_,
      static_cast<Uint32>(extent_.width),
      static_cast<Uint32>(extent_.height),
      settings
  );

  const auto &destination = viewport.destination;
  const auto &source = viewport.source;
  const auto covered = world_grid ? world_grid->drawable_extent() : view::Viewport{};
  const MapComposite composite{
      {float(source.x), float(source.y), float(source.width), float(source.height)},
      {float(extent_.width), float(extent_.height), float(covered.width), float(covered.height)},
  };
  target.texture = output;
  target.load_op = viewport.covers_drawable() ? SDL_GPU_LOADOP_DONT_CARE : SDL_GPU_LOADOP_LOAD;
  {
    auto *pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
    if (!pass) throw failure("begin map composite pass");
    const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> composition{
        pass, SDL_EndGPURenderPass
    };
    const SDL_GPUViewport region{
        float(destination.x),
        float(destination.y),
        float(destination.width),
        float(destination.height),
        0,
        1
    };
    SDL_SetGPUViewport(pass, &region);
    SDL_BindGPUGraphicsPipeline(pass, drawing_->composite_pipeline);
    shader::push_uniforms(commands, drawing_->composite, composite, drawing_->scratch);
    shader::bind_texture(pass, drawing_->world, display_, drawing_->sampler);
    shader::bind_texture(
        pass, drawing_->orbits, world_grid ? orbits_ : display_, drawing_->sampler
    );
    shader::bind_texture(pass, drawing_->coverage, scene_, drawing_->sampler);
    shader::bind_texture(
        pass, drawing_->trajectories, world_grid ? trajectories_ : display_, drawing_->sampler
    );
    shader::bind_texture(
        pass, drawing_->planet_coverage, world_grid ? planet_coverage_ : scene_, drawing_->sampler
    );
    SDL_DrawGPUPrimitives(pass, 4, 1, 0, 0);
  }

  const auto grid = view::map_ui_grid(viewport);
  if (!grid) return {};
  std::vector<view::PresentedMapLabel> labels;
  std::vector<MapText> names;
  auto sprites =
      map_sprites(map, viewport, *grid, drawing_->icon_atlas, drawing_->font_atlas, labels, names);
  append_map_labels(
      map, viewport, *grid, drawing_->font_atlas, labels, names, sprites, drawing_->name_positions
  );
  const auto primitive = [&](Vec2d first, Vec2d last, double width, Color color) {
    first = grid->to_ui(first);
    last = grid->to_ui(last);
    const auto center = (first + last) / 2.0;
    const auto delta = last - first;
    const double length = delta.length();
    const auto direction = length > 0 ? delta / length : Vec2d{1, 0};
    const float height = static_cast<float>(width / grid->scale);
    const float span = length > 0 ? static_cast<float>(length) : height;
    sprites.push_back(
        {drawing_->solid,
         {static_cast<float>(center.x) - span / 2,
          static_cast<float>(center.y) - height / 2,
          span,
          height},
         {0, 0, 1, 1},
         {color.r, color.g, color.b, color.a},
         {static_cast<float>(direction.x),
          static_cast<float>(direction.y),
          static_cast<float>(-direction.y),
          static_cast<float>(direction.x)}}
    );
  };
  for (const auto &shape : map.maneuver_shapes)
    primitive(shape.start, shape.end, shape.width, shape.color);
  if (editor) {
    const auto rectangle = [&](view::PixelRect rect, shader::Float4 tint) {
      const auto origin = grid->to_ui({double(rect.x), double(rect.y)});
      sprites.push_back(
          {drawing_->solid,
           {static_cast<float>(origin.x),
            static_cast<float>(origin.y),
            static_cast<float>(rect.width) / grid->scale,
            static_cast<float>(rect.height) / grid->scale},
           {0, 0, 1, 1},
           tint}
      );
    };
    rectangle(editor->panel, {0.012f, 0.018f, 0.027f, 0.96f});
    if (editor->progress_panel) rectangle(*editor->progress_panel, {0.012f, 0.018f, 0.027f, 0.96f});
    for (const auto &label : editor->labels) {
      append_text_sprites(
          sprites,
          drawing_->font_atlas,
          view::font7x9::layout(label.text),
          grid->to_ui(label.origin + Vec2d{0, 2}),
          grid->extent,
          {0.78f, 0.83f, 0.90f, 1},
          drawing_->symbols_atlas
      );
    }
    for (const auto &control : editor->controls) {
      const auto rect = control.rect;
      const auto color = control.caret ? shader::Float4{0.15f, 0.25f, 0.40f, 1}
                                       : shader::Float4{0.033f, 0.046f, 0.067f, 1};
      if (control.emphasized) rectangle(rect, {0.24f, 0.095f, 0.035f, 1});
      else rectangle(rect, color);
      const auto run = view::font7x9::layout(control.text);
      const bool value = control.step == 0 && control.field != view::ManeuverField::erase &&
                         control.field != view::ManeuverField::done;
      const auto left = grid->to_ui({double(rect.x), double(rect.y)});
      const double offset = value ? 3.0 : (double(rect.width) / grid->scale - run.extent.x) * 0.5;
      const auto origin = left + Vec2d{offset, 1};
      const float brightness = control.enabled ? 0.94f : 0.30f;
      append_text_sprites(
          sprites,
          drawing_->font_atlas,
          run,
          origin,
          grid->extent,
          {brightness, brightness, brightness, 1},
          drawing_->symbols_atlas
      );
      if (control.caret) {
        const auto cursor =
            grid->to_drawable(origin + Vec2d{double(*control.caret * view::font7x9::advance), 1});
        rectangle(
            {static_cast<int>(cursor.x), static_cast<int>(cursor.y), grid->scale, 20},
            {0.94f, 0.94f, 0.94f, 1}
        );
      }
    }
  }
  if (map.context_menu) {
    if (const auto menu = map.context_menu->layout(*grid, labels)) {
      const auto [x, y, width, height] = menu->bounds;
      sprites.push_back(
          {drawing_->solid,
           {float(x), float(y), float(width), float(height)},
           {0, 0, 1, 1},
           {0.025f, 0.035f, 0.055f, 1}}
      );
      Vec2d origin{
          double(x + view::ContextMenuLayout::padding_x),
          double(y + view::ContextMenuLayout::padding_y)
      };
      for (std::size_t i = 0; i < menu->rows.size(); ++i) {
        const auto &run = menu->rows[i];
        const float brightness = map.context_menu->rows[i].enabled ? 1.0f : 0.30f;
        append_text_sprites(
            sprites,
            drawing_->font_atlas,
            run,
            origin,
            grid->extent,
            {brightness, brightness, brightness, 1}
        );
        origin.y += run.extent.y + 2 * view::ContextMenuLayout::padding_y;
      }
    }
  }
  if (sprites.empty()) return labels;

  ui.rasterize(commands, *grid, viewport.drawable, sprites);

  target.texture = output;
  target.load_op = SDL_GPU_LOADOP_LOAD;
  auto *overlay_pass = SDL_BeginGPURenderPass(commands, &target, 1, nullptr);
  if (!overlay_pass) throw failure("begin map overlay pass");
  const std::unique_ptr<SDL_GPURenderPass, decltype(&SDL_EndGPURenderPass)> overlay{
      overlay_pass, SDL_EndGPURenderPass
  };
  const SDL_Rect clip{destination.x, destination.y, destination.width, destination.height};
  SDL_SetGPUScissor(overlay_pass, &clip);
  ui.composite(commands, overlay_pass, *grid, viewport.drawable);
  return labels;
}

} // namespace flop::render
