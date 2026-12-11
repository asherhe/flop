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
  std::optional<Focus> hovered, target;
  std::vector<Focus> pinned;

  void update_names(MapDrawData &draw) const {
    for (auto &label : draw.labels) {
      if (label.id == target) {
        label.state = MapNameState::target;
        label.name = ">" + label.name + "<";
      } else if (std::ranges::find(pinned, label.id) != pinned.end())
        label.state = MapNameState::pinned;
      else if (label.id == hovered) label.state = MapNameState::hovered;
      else label.state = MapNameState::hidden;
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
