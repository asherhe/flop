#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "flop/platform/input_event.hpp"
#include "flop/view/map_viewport.hpp"

namespace flop::view {

class ManeuverEditor {
public:
  void select(std::optional<app::ManeuverId> node);
  void cancel_input();
  void clear_time_request();
  [[nodiscard]] bool typing() const { return edit_.has_value(); }

  bool route(
      const platform::InputEvent &event,
      const PresentedMap &map,
      app::ManeuverPlanner &planner,
      world::Universe &universe,
      const std::optional<orbit::OrbitState> &source
  );

  [[nodiscard]] std::optional<double> requested_time() const;
  void update(
      app::ManeuverNode &node,
      app::ManeuverNeighbors neighbors,
      world::Universe &universe,
      const orbit::OrbitPatchSegments *incoming,
      bool forecast_progress
  );

  [[nodiscard]] std::optional<ManeuverEditorLayout> layout(
      const app::ManeuverNode &node,
      app::ManeuverNeighbors neighbors,
      const world::Universe &universe,
      Viewport drawable,
      const std::optional<orbit::OrbitState> &source,
      std::string_view forecast_status = {}
  ) const;

private:
  struct Edit {
    ManeuverField field;
    std::string text;
    std::size_t caret;
    bool replace;
  };

  struct TimeRequest {
    double ut;
    std::optional<orbit::OrbitState> source;
  };

  void begin(ManeuverField field, const app::ManeuverNode &node);
  bool key(const platform::KeyInput &key, app::ManeuverNode &node, const world::Universe &universe);
  void text(std::string_view text);
  void step(
      ManeuverField field,
      int steps,
      app::ManeuverNode &node,
      const world::Universe &universe,
      const std::optional<orbit::OrbitState> &source
  );
  bool apply(
      ManeuverField field,
      double value,
      app::ManeuverNode &node,
      const world::Universe &universe,
      std::optional<orbit::OrbitState> source = {}
  );

  std::optional<app::ManeuverId> node_;
  std::optional<Edit> edit_;
  std::optional<TimeRequest> pending_;
  std::string status_;
  std::optional<std::pair<ManeuverField, int>> pressed_;
  std::optional<ManeuverField> wheel_field_;
  double wheel_remainder_{};
  std::size_t time_step_{1};
  std::size_t delta_v_step_{1};
};

} // namespace flop::view
