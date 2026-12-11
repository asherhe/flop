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
  SolarExposure solar_exposure;
};

struct MapViewState {
  CameraState camera;
  // Map objects own their edge treatment. Fullscreen SMAA softens the planet grid.
  PostProcessSettings post_process{.antialiasing = false};
  SolarExposure solar_exposure;
  MapTrajectory trajectory;
  std::vector<BodyOrbitPath> body_orbits;
  std::optional<Focus> target;
  std::optional<PresentedMap> presented;
};

struct ViewState {
  ViewMode active{ViewMode::flight};
  FlightViewState flight;
  MapViewState map;
};

} // namespace flop::view
