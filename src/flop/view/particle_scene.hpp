#pragma once
#include "flop/view/frame.hpp"
namespace flop::view {
void append_particle_draw_data(
    const world::ParticleManager &manager,
    FrameDrawData &frame,
    const OrthographicProjection &projection,
    const orbit::RefFrameManager &frames,
    const orbit::OrbitState &focus,
    Vec2d camera_position
);
} // namespace flop::view
