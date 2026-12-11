#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

#include "flop/view/frame.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/view/particle_scene.hpp"

namespace flop::view {

enum class ViewMode : std::uint8_t { flight, map };

struct FlightViewState {
  CameraState camera;
  ParticleScene particles;
  PostProcessSettings post_process;
};

struct MapSelection {
  std::optional<MapLabelId> hovered;
  std::optional<Focus> target;
  std::vector<MapLabelId> pinned;

  [[nodiscard]] MapNameState name_state(const MapLabelId &id) const {
    if (std::ranges::find(pinned, id) != pinned.end()) return MapNameState::pinned;
    return id == hovered ? MapNameState::hovered : MapNameState::hidden;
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

struct MapViewState {
  CameraState camera;
  PostProcessSettings post_process;
  MapTrajectory trajectory;
  std::vector<BodyOrbitPath> body_orbits;
  MapSelection selection;
  std::optional<PresentedMap> presented;
};

struct ViewState {
  ViewMode active{ViewMode::flight};
  FlightViewState flight;
  MapViewState map;
};

} // namespace flop::view
