#include "flop/view/auto_steer.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "flop/math/utils.hpp"
#include "flop/view/font7x9.hpp"

namespace flop::view {
namespace {

constexpr double transition_sec = 0.25;
constexpr double handle_radius = 64.0;
constexpr double hold_radius = 40.0;
constexpr double sprite_size = 16.0;

double back_out(double t) {
  constexpr double overshoot = 1.70158;
  const double offset = t - 1.0;
  return 1.0 + (overshoot + 1.0) * offset * offset * offset + overshoot * offset * offset;
}

} // namespace

AutoSteerAppearance AutoSteerPresentation::advance(
    bool enabled, std::optional<craft::AutoSteerMode> hovered, bool dragging, double real_dt_sec
) {
  if (enabled_ != enabled) {
    enabled_ = enabled;
    start_scale_ = scale_;
    elapsed_sec_ = 0.0;
  }

  elapsed_sec_ = std::min(elapsed_sec_ + real_dt_sec, transition_sec);
  const double t = elapsed_sec_ / transition_sec;
  const double ease = enabled ? back_out(t) : t * t * t;
  scale_ = std::lerp(start_scale_, enabled ? 1.0 : 0.0, ease);

  return {scale_, hovered, dragging};
}

double AutoSteerMarker::advance(
    double committed_target_rad, craft::AutoSteerMode mode, bool dragging, double real_dt_sec
) {
  const double committed = wrap_angle(committed_target_rad);
  if (dragging) {
    mode_ = mode;
    displayed_rad_ = committed;
    start_rad_ = committed;
    target_rad_ = committed;
    elapsed_sec_ = sweep_sec;
    seeded_ = true;
    return committed;
  }
  if (!seeded_) {
    seeded_ = true;
    mode_ = mode;
    displayed_rad_ = committed;
    start_rad_ = committed;
    target_rad_ = committed;
    return displayed_rad_;
  }
  if (mode != mode_) {
    start_rad_ = displayed_rad_;
    elapsed_sec_ = mode == craft::AutoSteerMode::manual ? sweep_sec : 0.0;
    mode_ = mode;
  }
  target_rad_ = committed;
  elapsed_sec_ = std::min(elapsed_sec_ + std::max(0.0, real_dt_sec), sweep_sec);
  const double t = sweep_sec > 0.0 ? elapsed_sec_ / sweep_sec : 1.0;
  const double ease = t * t * (3.0 - 2.0 * t);
  displayed_rad_ = wrap_angle(start_rad_ + shortest_angle_delta(start_rad_, target_rad_) * ease);
  return displayed_rad_;
}

std::optional<std::size_t> AutoSteerLayout::button_at(Vec2d texels) const {
  for (const auto i : auto_steer_front_to_back) {
    const auto &button = buttons[i];
    if (button.size <= 0) continue;
    const Vec2d offset = texels - button.center;
    const double half = button.size * 0.5;
    if (offset.x >= -half && offset.x < half && offset.y >= -half && offset.y < half) return i;
  }
  return std::nullopt;
}

double AutoSteerLayout::attitude_for(Vec2d screen_direction) const {
  const OrthographicProjection projection{drawable, 1, camera_orientation_rad};
  const auto aim = projection.unproject_direction(screen_direction);
  return std::atan2(aim.y, aim.x) - std::numbers::pi / 2;
}

Vec2d PresentedAutoSteer::to_ui(Vec2d logical_pixels) const {
  return layout.grid.to_ui({
      logical_pixels.x * layout.drawable.width / logical.width,
      logical_pixels.y * layout.drawable.height / logical.height,
  });
}

std::optional<AutoSteerLayout> layout_auto_steer(
    const AutoSteerDraw &draw,
    const AutoSteerAppearance &appearance,
    Viewport drawable,
    const UiGrid &grid
) {
  if (!(appearance.scale > 0.0)) return std::nullopt;

  auto ui_center = grid.to_ui(draw.center_pixels);
  if (draw.placement == AutoSteerPlacement::bottom_right) {
    // Keep clearance for the reveal overshoot and the two-line status below.
    constexpr double margin = 8.0;
    constexpr double corner_padding = handle_radius + sprite_size + margin;
    constexpr double status_height = 2 * font7x9::line_height;
    ui_center = {
        std::max(grid.extent.width * 0.5, grid.extent.width - corner_padding),
        std::max(grid.extent.height * 0.5, grid.extent.height - corner_padding - status_height),
    };
  }
  if (!is_finite(ui_center)) return std::nullopt;
  const double reach = (handle_radius + sprite_size) * appearance.scale;
  if (ui_center.x + reach < 0 || ui_center.y + reach < 0 ||
      ui_center.x - reach >= grid.extent.width || ui_center.y - reach >= grid.extent.height)
    return std::nullopt;
  const Vec2d center{std::round(ui_center.x), std::round(ui_center.y)};
  const std::array directions{
      draw.target,
      draw.prograde,
      -draw.prograde,
      draw.radial_out,
      -draw.radial_out,
      draw.maneuver.value_or(Vec2d{}),
  };
  AutoSteerLayout result{
      draw.craft,
      drawable,
      grid,
      center,
      draw.camera_orientation_rad,
      appearance.scale,
      draw.enabled && draw.actuation_permitted,
      {},
  };
  for (std::size_t i = 0; i < auto_steer_controls.size(); ++i) {
    const auto mode = auto_steer_controls[i];
    const bool handle = mode == craft::AutoSteerMode::manual;
    const bool maneuver = mode == craft::AutoSteerMode::maneuver;
    if (maneuver && !draw.maneuver) continue;
    const double radius = handle ? handle_radius : hold_radius;
    const auto button_center = center + directions[i] * (radius * appearance.scale);
    result.buttons[i] = {
        auto_steer_controls[i],
        {std::round(button_center.x), std::round(button_center.y)},
        directions[i],
        sprite_size * appearance.scale,
        handle ? draw.actuation_permitted && appearance.dragging : auto_steer_controls[i] == draw.mode,
        draw.enabled && draw.actuation_permitted && auto_steer_controls[i] == appearance.hovered,
    };
  }
  return result;
}

} // namespace flop::view
