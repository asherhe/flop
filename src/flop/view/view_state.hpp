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

struct MapViewState {
  CameraState camera;
  PostProcessSettings post_process;
  MapTrajectory trajectory;
  std::vector<BodyOrbitPath> body_orbits;
  std::optional<Focus> target;
  std::optional<PresentedMap> presented;
  PlanetGridPreview planet_grid_preview{PlanetGridPreview::off};
  int planet_texel_pixels{PlanetGrid::fixed_texel_pixels};
};

struct ViewState {
  ViewMode active{ViewMode::flight};
  FlightViewState flight;
  MapViewState map;
};

} // namespace flop::view
