#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include "flop/craft/autosteer.hpp"
#include "flop/view/ui_grid.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::view {

enum class AutoSteerPlacement { craft_center, bottom_right };

struct AutoSteerDraw {
  world::CraftId craft;
  Vec2d center_pixels;
  double camera_orientation_rad;
  bool enabled;
  craft::AutoSteerMode mode;
  // Unit directions in drawable axes (+X right, +Y down).
  Vec2d target;
  Vec2d prograde;
  Vec2d radial_out;
  AutoSteerPlacement placement{AutoSteerPlacement::craft_center};
  std::optional<Vec2d> maneuver{};
  bool actuation_permitted{true};
};

inline constexpr std::array auto_steer_controls{
    craft::AutoSteerMode::manual,
    craft::AutoSteerMode::prograde,
    craft::AutoSteerMode::retrograde,
    craft::AutoSteerMode::radial_out,
    craft::AutoSteerMode::radial_in,
    craft::AutoSteerMode::maneuver,
};

// Match hit priority to paint order when markers share a bearing.
inline constexpr std::array<std::size_t, auto_steer_controls.size()> auto_steer_front_to_back{
    0, 5, 1, 2, 3, 4
};

struct AutoSteerAppearance {
  double scale{};
  std::optional<craft::AutoSteerMode> hovered;
  bool dragging{};
};

class AutoSteerPresentation {
public:
  [[nodiscard]] AutoSteerAppearance advance(
      bool enabled, std::optional<craft::AutoSteerMode> hovered, bool dragging, double real_dt_sec
  );

private:
  bool enabled_{};
  double scale_{};
  double start_scale_{};
  double elapsed_sec_{};
};

// Eases the drawn autosteer target marker between committed angles, and follows it while dragging.
// The simulation switches targets immediately; this is presentation only and never writes back.
// Returns the angle to draw this frame.
class AutoSteerMarker {
public:
  static constexpr double sweep_sec = 0.1;
  [[nodiscard]] double advance(
      double committed_target_rad, craft::AutoSteerMode mode, bool dragging, double real_dt_sec
  );

private:
  bool seeded_{};
  craft::AutoSteerMode mode_{craft::AutoSteerMode::manual};
  double displayed_rad_{};
  double start_rad_{};
  double target_rad_{};
  double elapsed_sec_{sweep_sec};
};

struct AutoSteerButton {
  craft::AutoSteerMode mode;
  Vec2d center;
  Vec2d direction;
  double size;
  bool active;
  bool hovered;
};

struct AutoSteerLayout {
  world::CraftId craft;
  Viewport drawable;
  UiGrid grid;
  Vec2d center;
  double camera_orientation_rad;
  double scale;
  bool interactive;
  std::array<AutoSteerButton, auto_steer_controls.size()> buttons;

  [[nodiscard]] std::optional<std::size_t> button_at(Vec2d texels) const;
  [[nodiscard]] double attitude_for(Vec2d screen_direction) const;
};

struct PresentedAutoSteer {
  Viewport logical;
  AutoSteerLayout layout;

  [[nodiscard]] Vec2d to_ui(Vec2d logical_pixels) const;
};

[[nodiscard]] std::optional<AutoSteerLayout> layout_auto_steer(
    const AutoSteerDraw &draw,
    const AutoSteerAppearance &appearance,
    Viewport drawable,
    const UiGrid &grid
);

} // namespace flop::view
