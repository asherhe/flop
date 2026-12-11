#pragma once

#include <cstdint>
#include <optional>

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
  std::optional<Focus> hovered, pinned, target;

  void update_names(MapDrawData &draw) const {
    for (auto &label : draw.labels) {
      if (label.id == target) label.name = ">" + label.name + "<";
      label.name_alpha = label.id == pinned || label.id == target ? 1.0f
                         : label.id == hovered                    ? 0.5f
                                                                  : 0.0f;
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
