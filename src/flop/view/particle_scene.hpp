#pragma once
#include "flop/view/flight_view.hpp"
namespace flop::view {
void append_particle_draw_data(
    const world::ParticleManager &manager,
    FlightDrawData &frame,
    const OrthographicProjection &projection,
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &focus,
    Vec2d camera_position
);
} // namespace flop::view
