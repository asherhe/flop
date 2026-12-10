#pragma once

#include <optional>
#include <span>
#include <variant>
#include <vector>

#include "flop/app/tick_scheduler.hpp"
#include "flop/input/pilot_control.hpp"
#include "flop/platform/frame_input.hpp"
#include "flop/view/view_state.hpp"
#include "flop/world/control_manager.hpp"

namespace flop::view {

struct InputRouteContext {
  ViewMode active{ViewMode::flight};
  Viewport logical{};
  Viewport drawable{};
  const PresentedMap *presented_map{};
  bool field_focused{};
};

struct CameraGesture {
  ViewMode view;
  platform::CameraInput input;
  Viewport logical;
  Viewport drawable;
};

struct PickIntent {
  ViewMode view;
  Vec2d logical_pixels;
  std::optional<Vec2d> map_position_meters;
};

using FieldInput = std::variant<platform::KeyInput, platform::TextInput>;

struct RoutedInput {
  ViewMode active{ViewMode::flight};
  input::PilotActions pilot{};
  app::FrameActions scheduler{};
  std::vector<world::ControlManager::Command> commands;
  std::vector<CameraGesture> camera;
  std::vector<PickIntent> picks;
  std::vector<FieldInput> field;
  bool invalidate_map{};
  bool switch_planet_grid_preview{};
  int planet_preview_size_steps{};
  bool toggle_planet_preview_smaa{};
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
    Vec2d start;
    Vec2d last;
    bool dragging{};
  };

  void game_key(const platform::KeyInput &key, RoutedInput &result);

  PilotKeys held_;
  std::optional<Capture> capture_;
  std::optional<ViewMode> previous_view_;
  bool field_focused_{};
  bool window_focused_{true};
  bool pointer_inside_{true};
};

} // namespace flop::view
