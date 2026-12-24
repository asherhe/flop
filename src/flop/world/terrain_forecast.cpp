#include "flop/world/terrain_forecast.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <ranges>
#include <span>
#include <stdexcept>
#include <utility>

namespace flop::world {
namespace {

constexpr double tau = 2 * std::numbers::pi;
constexpr int max_spans = 4096;
constexpr std::int64_t max_segments_per_span = 128;
constexpr double contact_time_tolerance_sec = 1e-7;

Vec2d closest_point(Vec2d a, Vec2d b, Vec2d point) {
  const auto delta = b - a;
  const double length = delta.length();
  if (!(length > 0)) return a;
  const auto direction = delta / length;
  return a + std::clamp((point - a).dot(direction), 0.0, length) * direction;
}

std::vector<Vec2d> convex_hull(std::vector<Vec2d> points) {
  std::ranges::sort(points, {}, [](Vec2d p) { return std::pair{p.x, p.y}; });
  points.erase(std::unique(points.begin(), points.end()), points.end());
  if (points.size() <= 2) return points;

  std::vector<Vec2d> hull;
  hull.reserve(points.size() * 2);
  const auto append = [&](Vec2d point, std::size_t first) {
    while (hull.size() >= first + 2 &&
           (hull.back() - hull[hull.size() - 2]).cross(point - hull.back()) <= 0)
      hull.pop_back();
    hull.push_back(point);
  };
  for (const auto point : points)
    append(point, 0);
  const auto lower_count = hull.size();
  for (auto point = points.rbegin() + 1; point != points.rend(); ++point)
    append(*point, lower_count - 1);
  hull.pop_back();
  return hull;
}

bool separated(std::span<const Vec2d> hull, Vec2d a, Vec2d b, double margin) {
  const auto separates = [&](Vec2d axis) {
    const auto length = axis.length();
    if (!(length > 0)) return false;
    axis = axis / length;
    const double edge = (b - a).dot(axis);
    const auto projection = [&](Vec2d point) { return (point - a).dot(axis); };
    const auto [first, last] = std::ranges::minmax(hull | std::views::transform(projection));
    return first > std::max(0.0, edge) + margin || last < std::min(0.0, edge) - margin;
  };
  if (separates(b - a) || separates((b - a).perpendicular())) return true;
  for (std::size_t i = 0; i < hull.size(); ++i)
    if (separates((hull[(i + 1) % hull.size()] - hull[i]).perpendicular())) return true;
  return false;
}

} // namespace

TerrainForecast forecast_terrain(
    TerrainProfile &terrain,
    TerrainForecast::Motion motion,
    double begin_ut,
    double end_ut,
    const std::function<std::optional<CoordState>(double)> &sample,
    const std::function<std::optional<double>(double, double)> &max_acceleration
) {
  using State = TerrainForecast::State;
  using Clearance = TerrainForecast::Clearance;
  if (!std::isfinite(begin_ut) || !std::isfinite(end_ut) || end_ut < begin_ut)
    throw std::invalid_argument("Invalid terrain forecast interval");

  TerrainForecast result{std::move(motion), State::current_attention, begin_ut, begin_ut, {}, {}};
  const auto &path = result.motion;
  auto extent = path.extent_m;
  for (const auto &part : path.parts)
    for (const auto &poly : part.polygons)
      for (const auto vertex : poly)
        if (const auto radius = (part.position_meters + vertex.rotate(part.angle_rad)).length();
            std::isfinite(radius)) {
          extent = std::max(extent, radius);
        } else {
          return result;
        }
  if (!std::isfinite(extent) || extent < 0 ||
      !std::isfinite(path.max_angular_acceleration_rad_per_s2) ||
      path.max_angular_acceleration_rad_per_s2 < 0 ||
      !std::isfinite(path.rotation.rate_rad_per_s()))
    return result;
  if (!std::isfinite(path.position_uncertainty_m) || path.position_uncertainty_m < 0) return result;
  result.motion.extent_m = extent;
  if (!std::isfinite(path.position_uncertainty_growth_m_per_s) ||
      path.position_uncertainty_growth_m_per_s < 0)
    return result;
  const auto uncertainty_at = [&](double ut_sec) {
    return path.position_uncertainty_m +
           path.position_uncertainty_growth_m_per_s * std::max(0.0, ut_sec - path.attitude_ut_sec);
  };

  const double body_spin = path.rotation.rate_rad_per_s();
  const auto count = terrain.sample_count();
  const double sample_angle = tau / count;
  const double rounding = 128 * std::numeric_limits<double>::epsilon() * terrain.radius_m();
  const auto canonical = [count](std::int64_t index) {
    const auto wrap = index % count;
    return wrap < 0 ? wrap + count : wrap;
  };
  const auto ground_vertex = [&](std::int64_t index) {
    const double angle = tau * (static_cast<double>(canonical(index)) / count);
    return (terrain.radius_m() + terrain.sample(index)) * Vec2d{std::cos(angle), std::sin(angle)};
  };
  const auto fixed = [&](const CoordState &state, double ut) {
    const double angle = path.rotation.angle_rad(ut);
    return CoordState{
        {state.pose.position_meters.rotate(-angle), state.pose.angle_rad - angle},
        state.velocity_m_per_s.rotate(-angle) -
            body_spin * state.pose.position_meters.rotate(-angle).perpendicular(),
        state.angular_velocity_rad_per_s - body_spin
    };
  };

  // Each point is relative to the craft's center in its own axes. A craft
  // without authored polygons still has a trajectory at its center.
  const auto for_polygons = [&](const auto &visit) {
    bool has_polygons = false;
    for (const auto &part : path.parts) {
      for (const auto &poly : part.polygons) {
        if (poly.empty()) continue;
        has_polygons = true;
        if (visit(part.part, part.position_meters, part.angle_rad, std::span(poly))) return true;
      }
    }
    if (has_polygons) return false;
    const Vec2d origin{};
    return visit(craft::PartId{}, Vec2d{}, 0.0, std::span<const Vec2d>(&origin, 1));
  };

  const auto contact_point =
      [&](std::int64_t segment, craft::PartId part, Vec2d feature, const CoordState &state) {
        const auto a = ground_vertex(segment);
        const auto b = ground_vertex(segment + 1);
        const auto tangent = b - a;
        const auto point = closest_point(a, b, feature);
        return TerrainContactPoint{
            canonical(segment),
            part,
            point,
            -tangent.perpendicular() / tangent.length(),
            state.velocity_m_per_s + state.angular_velocity_rad_per_s *
                                         (point - state.pose.position_meters).perpendicular()
        };
      };

  const auto contact_at = [&](const CoordState &state, double at) {
    std::vector<TerrainContactPoint> contacts;
    const auto add = [&](TerrainContactPoint point) {
      if (std::ranges::none_of(contacts, [&](const auto &other) {
            return point.part == other.part && point.segment == other.segment;
          }))
        contacts.push_back(std::move(point));
    };
    const auto coverage = TerrainProfile::swept_coverage(
        state.pose.position_meters, state.pose.position_meters, extent + rounding
    );
    const auto first = static_cast<std::int64_t>(std::floor(coverage.begin_rad / sample_angle));
    const auto last = static_cast<std::int64_t>(std::floor(coverage.end_rad / sample_angle));
    for_polygons([&](
                     craft::PartId part, Vec2d offset, double angle, std::span<const Vec2d> polygon
                 ) {
      std::vector<Vec2d> at_pose;
      at_pose.reserve(polygon.size());
      for (const auto vertex : polygon) {
        const auto point = state.pose.position_meters +
                           (offset + vertex.rotate(angle)).rotate(state.pose.angle_rad);
        at_pose.push_back(point);
        const auto longitude = std::atan2(point.y, point.x);
        if (point.length() <= terrain.radius_m() + terrain.elevation(longitude) + rounding)
          add(contact_point(
              static_cast<std::int64_t>(std::floor(longitude / sample_angle)), part, point, state
          ));
      }
      if (last - first >= max_segments_per_span) return false;
      for (auto segment = first; segment <= last; ++segment) {
        const auto a = ground_vertex(segment);
        const auto b = ground_vertex(segment + 1);
        if (separated(at_pose, a, b, rounding)) continue;
        const auto feature = std::ranges::min_element(at_pose, {}, [&](Vec2d point) {
          return (point - closest_point(a, b, point)).length();
        });
        add(contact_point(segment, part, *feature, state));
      }
      return false;
    });
    if (contacts.empty()) return false;
    const auto strongest = std::ranges::min_element(contacts, {}, [](const auto &point) {
      return point.incoming_body_fixed_m_per_s.dot(point.outward_normal_body_fixed);
    });
    std::ranges::iter_swap(contacts.begin(), strongest);
    const auto primary = contacts.front();
    contacts.erase(contacts.begin());
    const bool uncertain = at > begin_ut && uncertainty_at(at) > 0;
    result.contact = TerrainForecast::Contact{
        primary,
        uncertain,
        std::move(contacts),
        uncertain ? std::optional{TerrainForecast::Fallback::solver_motion} : std::nullopt
    };
    result.ut_sec = at;
    result.state = at == begin_ut ? State::current_attention : State::attention;
    return true;
  };

  const auto valid_sample = [&](double at) -> std::optional<CoordState> {
    const auto state = sample(at);
    if (!state || !is_finite(state->pose.position_meters) || !is_finite(state->velocity_m_per_s) ||
        !std::isfinite(state->pose.angle_rad) || !std::isfinite(state->angular_velocity_rad_per_s))
      return {};
    return state;
  };

  auto budget = max_spans;
  const auto accept = [&](double through, Clearance reason) {
    result.certified_through_ut_sec = through;
    if (!result.clearance || reason > *result.clearance) result.clearance = reason;
    return true;
  };
  const auto search = [&](const auto &visit,
                          double lo,
                          double hi,
                          const std::optional<CoordState> &left,
                          const std::optional<CoordState> &right) -> bool {
    if (!left || budget-- <= 0) return false;
    const auto mid = std::midpoint(lo, hi);
    const double duration = hi - lo;
    const double uncertainty = uncertainty_at(hi);
    const bool last_span = duration <= contact_time_tolerance_sec || mid <= lo || mid >= hi;
    const auto bound = max_acceleration(lo, hi);
    if (right && bound && std::isfinite(*bound) && *bound >= 0) {
      const auto from = left->pose.position_meters;
      const auto to = right->pose.position_meters;
      const double chord_scale = (duration / 8) * duration;
      const double chord_error = *bound * chord_scale;
      const double radial_floor =
          closest_point(from, to, {}).length() - chord_error - extent - uncertainty;
      if (radial_floor > terrain.radius_m() + terrain.maximum_relief_m() + rounding)
        return accept(hi, Clearance::global_radial_separation);

      const auto start = fixed(*left, lo);
      const auto end = fixed(*right, hi);
      const double farthest = std::max(from.length(), to.length()) + chord_error;
      const double speed =
          std::min(left->velocity_m_per_s.length(), right->velocity_m_per_s.length()) +
          *bound * duration;
      const double fixed_error =
          chord_error +
          (2 * std::abs(body_spin) * speed + body_spin * body_spin * farthest) * chord_scale;
      if (std::isfinite(fixed_error)) {
        const auto coverage = std::abs(body_spin * duration) >= tau
                                  ? TerrainInterval{0, tau}
                                  : TerrainProfile::swept_coverage(
                                        start.pose.position_meters,
                                        end.pose.position_meters,
                                        extent + fixed_error + rounding + uncertainty
                                    );
        if (radial_floor > terrain.radius_m() + terrain.bounds(coverage).maximum_m)
          return accept(hi, Clearance::local_bounds);

        const auto first = static_cast<std::int64_t>(std::floor(coverage.begin_rad / sample_angle));
        const auto last = static_cast<std::int64_t>(std::floor(coverage.end_rad / sample_angle));
        if (last - first < max_segments_per_span && std::isfinite(start.pose.angle_rad) &&
            std::isfinite(end.pose.angle_rad)) {
          const double spin_bound = std::abs(start.angular_velocity_rad_per_s) +
                                    path.max_angular_acceleration_rad_per_s2 * duration;
          const double margin =
              fixed_error + rounding + uncertainty +
              extent * (spin_bound * spin_bound + path.max_angular_acceleration_rad_per_s2) *
                  chord_scale;
          // Both endpoint polygons are in this hull. The acceleration bound
          // encloses every moving vertex between them.
          const bool intersects = for_polygons([&](craft::PartId part,
                                                   Vec2d offset,
                                                   double angle,
                                                   std::span<const Vec2d> poly) {
            std::vector<Vec2d> points;
            points.reserve(poly.size() * 2);
            for (const auto vertex : poly) {
              const auto feature = offset + vertex.rotate(angle);
              points.push_back(start.pose.position_meters + feature.rotate(start.pose.angle_rad));
              points.push_back(end.pose.position_meters + feature.rotate(end.pose.angle_rad));
            }
            const auto hull = convex_hull(std::move(points));
            for (auto segment = first; segment <= last; ++segment) {
              const auto a = ground_vertex(segment);
              const auto b = ground_vertex(segment + 1);
              if (separated(hull, a, b, margin)) continue;
              if (last_span) {
                const auto feature = std::ranges::min_element(hull, {}, [&](Vec2d point) {
                  return (point - closest_point(a, b, point)).length();
                });
                result.possible_contact = TerrainForecast::Contact{
                    contact_point(segment, part, *feature, start),
                    true,
                    {},
                    uncertainty > 0 ? TerrainForecast::Fallback::solver_motion
                                    : TerrainForecast::Fallback::unresolved_sweep
                };
              }
              return true;
            }
            return false;
          });
          if (!intersects) return accept(hi, Clearance::detailed_sweep);
        }
      }
    }

    if (last_span) {
      if (right) (void)contact_at(fixed(*right, hi), hi);
      return false;
    }
    const auto middle = valid_sample(mid);
    return visit(visit, lo, mid, left, middle) && visit(visit, mid, hi, middle, right);
  };

  const auto initial = valid_sample(begin_ut);
  if (!initial) return result;
  if (initial->pose.position_meters.length() <=
          terrain.radius_m() + terrain.maximum_relief_m() + extent + rounding &&
      contact_at(fixed(*initial, begin_ut), begin_ut))
    return result;

  if (search(search, begin_ut, end_ut, initial, valid_sample(end_ut))) {
    result.state = State::clear;
    result.ut_sec = end_ut;
  } else if (!result.contact && result.certified_through_ut_sec > begin_ut) {
    result.state = State::certified_prefix;
    result.ut_sec = result.certified_through_ut_sec;
  }
  return result;
}

} // namespace flop::world
