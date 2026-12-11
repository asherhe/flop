#include "flop/view/trajectory_mesh.hpp"

#include <algorithm>
#include <cmath>

namespace flop::view {
namespace {

constexpr double miter_limit = 4.0;
constexpr double reversal_tolerance = 1e-6;

} // namespace

double trajectory_padding(double width_pixels) {
  return miter_limit * width_pixels * 0.5;
}

std::optional<ChordRange> clip_chord(Vec2d start, Vec2d end, Viewport viewport, double padding) {
  if (!is_finite(start) || !is_finite(end) || viewport.width <= 0 || viewport.height <= 0)
    return std::nullopt;
  ChordRange range{0, 1};
  const auto clip_axis = [&](double a, double b, double extent) {
    if (a == b) return a >= -padding && a <= extent + padding;
    double first = (-padding - a) / (b - a);
    double last = (extent + padding - a) / (b - a);
    if (first > last) std::swap(first, last);
    range.first = std::max(range.first, first);
    range.last = std::min(range.last, last);
    return range.first < range.last;
  };
  if (!clip_axis(start.x, end.x, viewport.width) || !clip_axis(start.y, end.y, viewport.height))
    return std::nullopt;
  return range;
}

std::vector<Vec2d> build_trajectory_mesh(
    std::span<const Vec2d> camera_relative_path,
    const OrthographicProjection &projection,
    double width_pixels,
    bool closed
) {
  std::vector<Vec2d> points;
  points.reserve(camera_relative_path.size());
  for (const auto position : camera_relative_path) {
    points.push_back(projection.project(position));
  }
  return build_trajectory_mesh(std::move(points), width_pixels, closed);
}

std::vector<Vec2d> build_trajectory_mesh(
    std::vector<Vec2d> points, double width_pixels, bool closed
) {
  return build_trajectory_mesh(std::move(points), {}, width_pixels, closed).vertices;
}

TrajectoryMesh build_trajectory_mesh(
    std::vector<Vec2d> points, std::vector<double> values, double width_pixels, bool closed
) {
  if (!std::isfinite(width_pixels) || width_pixels <= 0.0) return {};
  if (!std::ranges::all_of(points, is_finite)) return {};
  const bool valued = values.size() == points.size();
  if (!valued) values.assign(points.size(), 0.0);
  // Keep the first value of each run of repeated points.
  std::size_t kept = 0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (kept > 0 && points[i] == points[kept - 1]) continue;
    points[kept] = points[i];
    values[kept] = values[i];
    ++kept;
  }
  points.resize(kept);
  values.resize(kept);
  // A closed loop returns to its first point with the value at the end of the loop.
  double closing_value = values.empty() ? 0.0 : values.front();
  if (closed && points.size() > 1 && points.front() == points.back()) {
    closing_value = values.back();
    points.pop_back();
    values.pop_back();
  }
  if (points.size() < (closed ? 3u : 2u)) return {};

  std::vector<Vec2d> normals;
  normals.reserve(points.size());
  const auto normal = [](Vec2d from, Vec2d to) {
    const auto delta = to - from;
    return delta.perpendicular() / delta.length();
  };
  for (std::size_t i = 1; i < points.size(); ++i) {
    normals.push_back(normal(points[i - 1], points[i]));
  }
  if (closed) normals.push_back(normal(points.back(), points.front()));

  const double half_width = width_pixels * 0.5;
  TrajectoryMesh mesh;
  auto &strip = mesh.vertices;
  strip.reserve(2 * (points.size() + (closed ? 1u : 0u)));
  double value = 0.0;
  const auto push = [&](Vec2d vertex) {
    strip.push_back(vertex);
    mesh.values.push_back(value);
  };
  const auto append_pair = [&](Vec2d point, Vec2d offset) {
    push(point + offset);
    push(point - offset);
  };
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto point = points[i];
    value = values[i];
    if (!closed && i == 0) {
      append_pair(point, normals.front() * half_width);
      continue;
    }
    if (!closed && i + 1 == points.size()) {
      append_pair(point, normals.back() * half_width);
      continue;
    }

    const auto incoming = i == 0 ? normals.back() : normals[i - 1];
    const auto outgoing = normals[i];
    const auto sum = incoming + outgoing;
    if (const auto length = sum.length(); length > reversal_tolerance) {
      const auto miter = sum / length;
      const double scale = std::min(2.0 / length, miter_limit);
      append_pair(point, miter * (half_width * scale));
    } else {
      if (i != 0) {
        append_pair(point, incoming * half_width);
        // repeat the two boundary vertices to restart the strip without a visible triangle
        push(strip.back());
        push(point + outgoing * half_width);
      }
      append_pair(point, outgoing * half_width);
    }
  }
  if (closed) {
    value = closing_value;
    if ((normals.front() + normals.back()).length() <= reversal_tolerance) {
      append_pair(points.front(), normals.back() * half_width);
    } else {
      const auto first = strip[0];
      const auto second = strip[1];
      push(first);
      push(second);
    }
  }
  if (!valued) mesh.values.clear();
  return mesh;
}

} // namespace flop::view