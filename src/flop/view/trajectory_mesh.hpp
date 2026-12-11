#pragma once

#include <optional>
#include <span>
#include <vector>

#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

struct ChordRange {
  double first;
  double last;
};

[[nodiscard]] std::optional<ChordRange> clip_chord(
    Vec2d start, Vec2d end, Viewport viewport, double padding = 0
);

// Leave room outside the viewport for the longest possible miter.
[[nodiscard]] double trajectory_padding(double width_pixels);

[[nodiscard]] std::vector<Vec2d> build_trajectory_mesh(
    std::vector<Vec2d> pixels, double width_pixels, bool closed
);

// build a triangle strip in drawable pixels from an ordered path in camera-relative metres.
// closed paths wrap to their first point; open paths end at their first and last samples.
[[nodiscard]] std::vector<Vec2d> build_trajectory_mesh(
    std::span<const Vec2d> camera_relative_path,
    const OrthographicProjection &projection,
    double width_pixels,
    bool closed
);

} // namespace flop::view
