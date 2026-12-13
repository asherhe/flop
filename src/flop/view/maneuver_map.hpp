#pragma once

#include <optional>
#include <span>
#include <variant>

#include "flop/app/maneuver_planner.hpp"
#include "flop/platform/input_event.hpp"
#include "flop/view/maneuver_editor.hpp"
#include "flop/view/map_scene.hpp"

namespace flop::view {

class CameraState;
struct MapFrame;
struct MapViewport;
struct PresentedMap;

inline constexpr auto add_maneuver_shortcut = platform::InputKey::n;

struct ManeuverPlacement {
  world::CraftId craft;
  double ut;
  orbit::FrameId frame;
  std::optional<double> periodic_epoch{};
  std::optional<ManeuverTrajectorySource> source{};
};

struct ManeuverContextPick {
  Vec2d target_pixels;
  std::variant<app::ManeuverId, ManeuverPlacement> action;
};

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

  [[nodiscard]] std::optional<ManeuverContextPick> context_pick(
      const PresentedMap &map,
      Vec2d pointer,
      const app::ManeuverPlanner &planner,
      const world::Universe &universe
  ) const;
  [[nodiscard]] bool context_action_available(
      const ManeuverContextPick &pick,
      const app::ManeuverPlanner &planner,
      world::Universe &universe
  ) const;
  bool invoke_context_action(
      const ManeuverContextPick &pick, app::ManeuverPlanner &planner, world::Universe &universe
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

  [[nodiscard]] std::span<const TrajectoryPath> time_edit_paths() const {
    if (time_edit_) return time_edit_->paths;
    return {};
  }

  std::span<const MapEncounter> preview_encounters(
      const world::Universe &universe, const std::optional<Focus> &target
  );
  void advance_drag(double real_dt_sec);
  void cancel_drag() { drag_.reset(); }
  void clear_hover() { pointer_.reset(); }
  void cancel_editor_input() { editor_.cancel_input(); }
  [[nodiscard]] bool typing() const { return editor_.typing(); }
  [[nodiscard]] bool dragging() const { return drag_.has_value(); }
  [[nodiscard]] const app::ManeuverNode *draft() const { return drag_ ? &drag_->draft : nullptr; }

private:
  [[nodiscard]] std::optional<ManeuverContextPick> trajectory_pick(
      const PresentedMap &map,
      Vec2d pointer,
      Vec2d target,
      const app::ManeuverPlanner &planner,
      const world::Universe &universe
  ) const;

  [[nodiscard]] std::optional<std::variant<app::ManeuverId, app::ManeuverSite>>
  resolve_context_action(
      const ManeuverContextPick &pick,
      const app::ManeuverPlanner &planner,
      world::Universe &universe
  ) const;

  [[nodiscard]] std::optional<app::ManeuverSite> placement_site(
      const app::ManeuverPlanner &planner,
      world::Universe &universe,
      world::CraftId craft,
      double ut,
      orbit::FrameId frame,
      std::optional<double> periodic_epoch,
      std::optional<ManeuverTrajectorySource> source
  ) const;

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

  struct TimeEditForecast {
    app::ManeuverId node;
    ManeuverTrajectorySource source;
    orbit::OrbitState seed;
    orbit::OrbitPatchSegments coverage;
    std::optional<double> sample_begin{};
    std::vector<TrajectoryPath> paths{};
  };

  bool extend_time_edit(
      const app::ManeuverNode &node,
      app::ManeuverNeighbors neighbors,
      const PreviewForecast &incoming,
      const world::Universe &universe
  );

  [[nodiscard]] std::optional<orbit::OrbitState> source_orbit(
      const app::ManeuverNode &node,
      app::ManeuverNeighbors neighbors,
      const world::Universe &universe
  ) const;

  std::optional<TimeEditForecast> time_edit_;
  std::vector<PreviewForecast> previews_;
  std::uint64_t next_preview_revision_{};
  std::vector<TrajectoryPath> preview_paths_;
  MapEncounterForecast preview_encounters_;
};

} // namespace flop::view
