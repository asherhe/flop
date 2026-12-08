#include "flop/view/trajectory_mesh.hpp"

#include <algorithm>
#include <cmath>

namespace flop::view {
namespace {

constexpr double miter_limit = 4.0;
constexpr double reversal_tolerance = 1e-6;

void append_pair(std::vector<Vec2d> &strip, Vec2d point, Vec2d offset) {
  strip.push_back(point + offset);
  strip.push_back(point - offset);
}

} // namespace

std::vector<Vec2d> build_trajectory_mesh(
    std::span<const Vec2d> camera_relative_path,
    const OrthographicProjection &projection,
    double width_pixels,
    bool closed
) {
  if (!std::isfinite(width_pixels) || width_pixels <= 0.0) return {};

  std::vector<Vec2d> points;
  points.reserve(camera_relative_path.size());
  for (const auto position : camera_relative_path) {
    const auto point = projection.project(position);
    if (!is_finite(point)) return {};
    if (points.empty() || point != points.back()) points.push_back(point);
  }
  if (closed && points.size() > 1 && points.front() == points.back()) points.pop_back();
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
  std::vector<Vec2d> strip;
  strip.reserve(2 * (points.size() + (closed ? 1u : 0u)));
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto point = points[i];
    if (!closed && i == 0) {
      append_pair(strip, point, normals.front() * half_width);
      continue;
    }
    if (!closed && i + 1 == points.size()) {
      append_pair(strip, point, normals.back() * half_width);
      continue;
    }

    const auto incoming = i == 0 ? normals.back() : normals[i - 1];
    const auto outgoing = normals[i];
    const auto sum = incoming + outgoing;
    if (const auto length = sum.length(); length > reversal_tolerance) {
      const auto miter = sum / length;
      const double scale = std::min(2.0 / length, miter_limit);
      append_pair(strip, point, miter * (half_width * scale));
    } else {
      if (i != 0) {
        append_pair(strip, point, incoming * half_width);
        // repeat the two boundary vertices to restart the strip without a visible triangle
        const auto last = strip.back();
        strip.push_back(last);
        strip.push_back(point + outgoing * half_width);
      }
      append_pair(strip, point, outgoing * half_width);
    }
  }
  if (closed) {
    if ((normals.front() + normals.back()).length() <= reversal_tolerance) {
      append_pair(strip, points.front(), normals.back() * half_width);
    } else {
      const auto first = strip[0];
      const auto second = strip[1];
      strip.push_back(first);
      strip.push_back(second);
    }
  }
  return strip;
}

} // namespace flop::view
