#pragma once

#include <span>
#include <vector>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

// build a triangle strip in drawable pixels from an ordered path in camera-relative metres.
// closed paths wrap to their first point; open paths end at their first and last samples.
[[nodiscard]] std::vector<Vec2d> build_trajectory_mesh(
    std::span<const Vec2d> camera_relative_path,
    const OrthographicProjection &projection,
    double width_pixels,
    bool closed
);

} // namespace flop::view
