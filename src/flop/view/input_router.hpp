#pragma once

#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

#include "flop/input/gesture.hpp"
#include "flop/input/pilot_action.hpp"
#include "flop/input/pilot_controller.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/view/maneuver_map.hpp"
#include "flop/view/view_state.hpp"
#include "flop/world/command_router.hpp"

namespace flop::view {

struct InputRouteContext {
  ViewMode active{ViewMode::flight};
  Viewport logical{};
  Viewport drawable{};
  const PresentedMap *presented_map{};
  bool field_focused{};
  MapSelection selection{};
  bool tonemap_preview{};
  const PresentedAutoSteer *presented_auto_steer{};
  const PresentedHudControls *presented_hud_controls{};
  ManeuverMap *maneuver_map{};
  std::optional<app::ManeuverInput> maneuvers{};
  const world::Universe *universe{};
  world::CraftId pilot{world::CraftId::invalid};
  double real_elapsed{};
  std::optional<Vec2d> pilot_pixels{};
  double camera_orientation_rad{};
  std::optional<Vec2d> pointer_position{};

  [[nodiscard]] bool can_edit_maneuvers() const {
    return maneuver_map && maneuvers && universe && pilot != world::CraftId::invalid &&
           pilot == maneuver_map->subject();
  }
};

struct CameraGesture {
  ViewMode view;
  platform::CameraInput input;
  Viewport logical;
  Viewport drawable;
  std::optional<Focus> focus{};
  bool preserve_span{};
  bool cycle_view{};

  bool apply_focus(camera::State &camera, const world::Universe &universe) const;
  [[nodiscard]] std::optional<std::string_view> apply_reference(
      camera::State &camera, const world::Universe &universe
  ) const;
};

struct TonemapGesture {
  enum class Action { cycle, match_gray, decrease, increase, reset };
  ViewMode view;
  Action action;

  void apply(ViewState &views) const;
};

struct PickIntent {
  ViewMode view;
  Vec2d logical_pixels;
  std::optional<Vec2d> map_position_meters;
};

using FieldInput = std::variant<platform::KeyInput, platform::TextInput>;

struct ShowAutoSteerAim {};
struct BeginAutoSteerAim {
  double angle_rad;
};
struct SetAutoSteerAimDirection {
  double angle_rad;
};
struct CancelAutoSteerAim {};
using AutoSteerAimAction = std::variant<
    ShowAutoSteerAim,
    BeginAutoSteerAim,
    SetAutoSteerAimDirection,
    world::CommitAutoSteerAim,
    CancelAutoSteerAim>;

struct RoutedInput {
  ViewMode active{ViewMode::flight};
  std::vector<input::PilotAction> pilot;
  bool clear_pilot_input{};
  bool toggle_pause{};
  std::vector<world::SimulationCommand> commands;
  std::vector<AutoSteerAimAction> auto_steer_aim;
  std::vector<CameraGesture> camera;
  std::vector<TonemapGesture> tonemap;
  std::vector<PickIntent> picks;
  std::vector<FieldInput> field;
  bool invalidate_map{};
  MapSelection selection{};
  bool inset_hovered{};
  std::optional<craft::AutoSteerMode> auto_steer_hovered;
  std::optional<HudControl> hud_control_hovered;
  bool auto_steer_dragging{};
  std::optional<ContextMenu> context_menu{};
  // Resolve at the end of the frame. Commands in this batch still address the current pilot.
  std::optional<world::CraftId> switch_to{};
};

class InputRouter {
public:
  [[nodiscard]] RoutedInput route(
      std::span<const platform::InputEvent> events, const InputRouteContext &context
  );

private:
  struct PilotKeys {
    bool throttle_up{}, throttle_down{}, steer_ccw{}, steer_cw{};
  };
  struct Capture {
    ViewMode view;
    Vec2d start;
    Vec2d last;
    bool dragging{};
  };

  struct AutoSteerCapture {
    world::CraftId craft;
    craft::AutoSteerMode mode;
    Vec2d start;
    bool dragging{};
  };

  struct HudControlCapture {
    world::CraftId craft;
    HudControl control;
    Vec2d start;
    bool dragging{};
  };

  struct OpenContextMenu {
    ContextMenu menu;
    std::function<bool(platform::InputKey, const InputRouteContext &, RoutedInput &)> invoke;
    std::function<bool(platform::InputKey, const InputRouteContext &)> available{};
    std::optional<std::size_t> pressed_row{};
  };

  void game_key(const platform::KeyInput &key, ViewMode camera_view, RoutedInput &result);

  input::GestureRecognizer gestures_;
  bool gesture_captured_{};
  std::optional<ViewMode> gesture_view_;
  bool aiming_{};
  bool aim_started_{};
  std::optional<double> aim_direction_;
  std::optional<Vec2d> pointer_;
  PilotKeys held_;
  world::CraftId pilot_{world::CraftId::invalid};
  std::optional<Capture> capture_;
  std::optional<AutoSteerCapture> auto_steer_capture_;
  std::optional<HudControlCapture> hud_control_capture_;
  std::optional<OpenContextMenu> context_menu_;
  bool menu_captured_left_{};
  bool inset_hovered_{};
  bool field_focused_{};
  bool window_focused_{true};
  bool pointer_inside_{true};
};

} // namespace flop::view
