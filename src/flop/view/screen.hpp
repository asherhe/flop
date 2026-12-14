#pragma once
#include "flop/view/input_router.hpp"

namespace flop::view {

// one screen can contain a flight background and an inset, or a full map
struct ScreenDrawData {
  std::optional<FlightDrawData> flight;
  std::optional<MapViewport> viewport;
  std::optional<MapViewSnapshot> map;
  HudDrawData map_hud;
};

[[nodiscard]] ScreenDrawData build_screen(
    ViewState &views,
    const RoutedInput &input,
    Viewport logical,
    Viewport drawable,
    double real_elapsed,
    const world::Universe &universe,
    const std::vector<config::BodyVisualConfig> &visuals,
    const app::ManeuverPlanner &planner
);
} // namespace flop::view
