#pragma once

#include <optional>
#include <span>

#include "flop/app/maneuver_planner.hpp"
#include "flop/platform/input_event.hpp"
#include "flop/view/maneuver_editor.hpp"
#include "flop/view/map_scene.hpp"

namespace flop::view {

class CameraState;
struct MapFrame;
struct MapViewport;
struct PresentedMap;

class ManeuverMap {
public:
  bool route(
      const platform::InputEvent &event,
      const PresentedMap *map,
      std::optional<Vec2d> pointer,
      bool map_accessible,
      app::ManeuverPlanner &planner,
      world::Universe &universe,
      bool editor_available = true
  );

  [[nodiscard]] std::span<const TrajectoryPath> update_preview(
      app::ManeuverPlanner &planner, world::Universe &universe
  );

  void draw(
      MapFrame &frame,
      const MapViewport &viewport,
      const CameraState &camera,
      const app::ManeuverPlanner &planner,
      const world::Universe &universe,
      const std::optional<Focus> &target,
      bool show_editor = false
  );

  std::span<const MapEncounter> preview_encounters(
      const world::Universe &universe, const std::optional<Focus> &target
  );
  void advance_drag(double real_dt_sec);
  void cancel_drag() { drag_.reset(); }
  void clear_hover() { pointer_.reset(); }
  void cancel_editor_input() { editor_.cancel_input(); }
  [[nodiscard]] bool typing() const { return editor_.typing(); }
  [[nodiscard]] bool dragging() const { return drag_.has_value(); }

private:
  struct Drag {
    app::ManeuverNode draft;
    orbit::FrameId attachment;
    Vec2d start;
    Vec2d direction;
    unsigned axis;
    std::optional<double> epoch;
    double arm_sign{1};
    double displacement{};
  };

  std::optional<app::ManeuverId> focus_;
  ManeuverEditor editor_;
  std::optional<Drag> drag_;
  std::optional<Vec2d> pointer_;
  std::size_t candidate_index_{};
  struct PreviewForecast {
    ManeuverTrajectorySource source;
    orbit::OrbitState seed;
    orbit::OrbitPatchSegments coverage;
    double end_ut;
    std::optional<double> cutoff;
    std::vector<TrajectoryPath> paths;
    bool may_extend_arrival{true};
    bool complete{};
  };

  std::vector<PreviewForecast> previews_;
  std::uint64_t next_preview_revision_{};
  std::vector<TrajectoryPath> preview_paths_;
  MapEncounterForecast preview_encounters_;
};

} // namespace flop::view
