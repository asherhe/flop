#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "flop/view/flight_view.hpp"
#include "flop/view/maneuver_map.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/map_viewport.hpp"

namespace flop::view {

enum class ViewMode : std::uint8_t { flight, map };

struct FlightViewState {
  world::CraftId subject{};
  camera::State camera;
  PostProcessSettings post_process{.view_exposure_stops = 1.0f};
  SolarExposure solar_exposure;
  std::map<std::string, TerrainView> terrain_views;
};

struct MapSelection {
  std::optional<MapLabelId> hovered;
  std::optional<Focus> target;
  std::vector<MapLabelId> pinned;

  [[nodiscard]] MapNameState name_state(const MapLabelId &id) const {
    const auto key = pin_id(id);
    if (std::ranges::find(pinned, key) != pinned.end()) return MapNameState::pinned;
    return hovered && key == pin_id(*hovered) ? MapNameState::hovered : MapNameState::hidden;
  }

  void update_names(MapDrawData &draw) const {
    for (auto &marker : draw.orbit_markers)
      marker.state = name_state(marker.id);
    for (auto &label : draw.labels) {
      if (label.id == target) {
        label.state = MapNameState::target;
        label.name = ">" + label.name + "<";
      } else label.state = name_state(label.id);
    }
  }
};

class MapNameFades {
public:
  void update(MapDrawData &draw, double real_elapsed) {
    for (auto &entry : entries_)
      entry.seen = false;
    for (auto &marker : draw.orbit_markers)
      marker.text_alpha = advance(marker.id, marker.state, real_elapsed);
    for (auto &label : draw.labels)
      label.text_alpha = advance(label.id, label.state, real_elapsed);
    std::erase_if(entries_, [](const Entry &entry) {
      return !entry.seen || (entry.target == 0 && entry.alpha == 0);
    });
  }

private:
  struct Entry {
    MapLabelId id;
    float alpha{}, start{}, target{};
    double elapsed{};
    bool seen{};
  };

  float advance(const MapLabelId &id, MapNameState state, double real_elapsed) {
    const float target = name_opacity(state);
    auto entry = std::ranges::find(entries_, id, &Entry::id);
    if (entry == entries_.end()) {
      if (target == 0) return 0;
      entries_.push_back({id});
      entry = entries_.end() - 1;
    }
    if (entry->seen) return entry->alpha;
    entry->seen = true;
    if (entry->target != target) {
      entry->start = entry->alpha;
      entry->target = target;
      entry->elapsed = 0;
    }
    entry->elapsed = std::min(entry->elapsed + real_elapsed, map_label_tween_sec);
    const float remaining = static_cast<float>(1 - entry->elapsed / map_label_tween_sec);
    entry->alpha = std::lerp(entry->target, entry->start, remaining * remaining);
    return entry->alpha;
  }

  std::vector<Entry> entries_;
};

struct MapViewState {
  world::CraftId subject{};
  camera::State camera{{}, camera::CameraZoom::map};
  MapPresentation presentation;
  // Map objects own their edge treatment. Fullscreen SMAA softens the planet grid.
  PostProcessSettings post_process{.antialiasing = false, .view_exposure_stops = 2.0f};
  SolarExposure solar_exposure;

  ManeuverMap maneuvers;
  std::map<world::CraftId, MapTrajectory> trajectories;
  MapMarkerTracker marker_tracker;
  std::vector<BodyOrbitPath> body_orbits;
  MapSelection selection;
  MapNameFades name_fades;
  PolarGridPresentation polar_grid;
  // Real time into the current sweep pass.
  double sweep_elapsed_sec{};
  std::optional<PresentedMap> presented;
};

struct ViewState {
  ViewMode active{ViewMode::flight};
  FlightViewState flight;
  MapViewState map;
  AutoSteerPresentation auto_steer;
  AutoSteerMarker auto_steer_marker;
  std::optional<PresentedAutoSteer> presented_auto_steer;
  std::optional<Vec2d> pilot_pixels;
  world::CraftId pilot_pixels_craft{world::CraftId::invalid};
  ViewMode pilot_pixels_view{ViewMode::flight};
  Viewport pilot_pixels_logical{};
  Viewport pilot_pixels_drawable{};
  double pilot_pixels_orientation{};
  std::optional<double> auto_steer_aim;
  bool auto_steer_aim_visible{};
};

} // namespace flop::view
