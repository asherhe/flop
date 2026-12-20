#include "flop/physics/instant_response.hpp"

#include <algorithm>
#include <array>
#include <box2d/box2d.h>
#include <box2d/constants.h>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <queue>

namespace flop::physics {
namespace {

constexpr double MANIFOLD_TIE = 1e-6;
constexpr double ROTATING_SEPARATION_ACCURACY_METERS = 0.001;
constexpr int DISTANCE_ITERATION_LIMIT = 20;

// Box2D's TOI target plus its convergence tolerance.
double contact_band() {
  return 1.25 * B2_LINEAR_SLOP;
}

b2Vec2 to_solver(Vec2d value) {
  return {static_cast<float>(value.x), static_cast<float>(value.y)};
}

Vec2d from_solver(b2Vec2 value) {
  return {value.x, value.y};
}

bool representable(Vec2d value) {
  // Leave room for squared lengths and cross products in Box2D.
  const double limit = std::sqrt(std::numeric_limits<float>::max()) / 32.0;
  return is_finite(value) && std::abs(value.x) <= limit && std::abs(value.y) <= limit;
}

bool valid_dynamics(const InstantCraftState &craft) {
  return is_finite(craft.velocity_m_per_s) && std::isfinite(craft.spin_rad_per_s) &&
         std::isfinite(craft.mass_kg) && craft.mass_kg > 0 && std::isfinite(craft.inertia_kg_m2) &&
         craft.inertia_kg_m2 > 0;
}

struct Shape {
  craft::PartId part;
  b2Polygon polygon;
  b2ShapeProxy proxy;
  double radius;
};

bool build_shapes(const InstantCraftState &craft, std::vector<Shape> &shapes, double &radius) {
  radius = craft.interaction_radius_meters;
  if (!std::isfinite(radius) || radius < 0) return false;
  std::size_t count = 0;
  for (const auto &part : craft.parts)
    count += part.polygons.size();
  shapes.reserve(count);
  for (const auto &part : craft.parts) {
    if (!std::isfinite(part.angle_rad) || !representable(part.position_meters)) return false;
    const Vec2d axis{std::cos(part.angle_rad), std::sin(part.angle_rad)};
    for (const auto &vertices : part.polygons) {
      if (vertices.size() < 3 || vertices.size() > B2_MAX_POLYGON_VERTICES) return false;
      std::array<b2Vec2, B2_MAX_POLYGON_VERTICES> points;
      double extent = 0;
      for (std::size_t i = 0; i < vertices.size(); ++i) {
        const auto vertex = vertices[i];
        const auto point = part.position_meters + axis * vertex.x + axis.perpendicular() * vertex.y;
        if (!representable(point)) return false;
        points[i] = to_solver(point);
        extent = std::max(extent, point.length());
      }
      const auto hull = b2ComputeHull(points.data(), static_cast<int>(vertices.size()));
      if (hull.count != static_cast<int>(vertices.size())) return false;
      const auto polygon = b2MakePolygon(&hull, 0.0f);
      shapes.push_back(
          {part.part, polygon, b2MakeProxy(polygon.vertices, polygon.count, 0), extent}
      );
      radius = std::max(radius, extent);
    }
  }
  return !shapes.empty();
}

struct Motion {
  Vec2d center;
  Vec2d velocity;
  double spin;

  b2Transform at(double time) const {
    const double angle = spin * time;
    return {
        to_solver(center + velocity * time),
        {static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))}
    };
  }

  b2Sweep sweep(double start, double end) const {
    const auto a = at(start);
    const auto b = at(end);
    return {{}, a.p, b.p, a.q, b.q};
  }
};

Vec2d point_velocity(const InstantCraftState &craft, Vec2d lever) {
  return craft.velocity_m_per_s + craft.spin_rad_per_s * lever.perpendicular();
}

struct ShapePair {
  const Shape &first;
  const Shape &second;
  const Motion &first_motion;
  const Motion &second_motion;

  b2DistanceOutput distance(b2Transform a, b2Transform b) const {
    const b2DistanceInput input{first.proxy, second.proxy, b2InvMulTransforms(a, b), false};
    b2SimplexCache cache{};
    return b2ComputeShapeDistance(&input, &cache, nullptr, 0);
  }

  double distance(double time) const {
    const auto result = distance(first_motion.at(time), second_motion.at(time));
    return result.iterations < DISTANCE_ITERATION_LIMIT ? result.distance
                                                        : std::numeric_limits<double>::quiet_NaN();
  }

  double speed_bound() const {
    return second_motion.velocity.length() + std::abs(first_motion.spin) * first.radius +
           std::abs(second_motion.spin) * second.radius;
  }
};

struct ContactSample {
  bool valid{true};
  std::optional<InstantContactPoint> point;
};

ContactSample contact_at(const ShapePair &pair, double time, Vec2d cast_normal = {}) {
  const auto a = pair.first_motion.at(time);
  const auto b = pair.second_motion.at(time);
  const auto relative = b2InvMulTransforms(a, b);
  const auto distance = pair.distance(a, b);
  if (distance.iterations >= DISTANCE_ITERATION_LIMIT || !std::isfinite(distance.distance))
    return {false, {}};
  if (distance.distance > contact_band() + MANIFOLD_TIE) return {};

  const auto manifold = b2CollidePolygons(&pair.first.polygon, &pair.second.polygon, relative);
  if (cast_normal == Vec2d{} && distance.distance > MANIFOLD_TIE)
    cast_normal = from_solver(b2RotateVector(a.q, distance.normal));
  Vec2d normal = cast_normal;
  Vec2d point;
  const auto manifold_normal = from_solver(b2RotateVector(a.q, manifold.normal));
  if (manifold.pointCount > 0 && (normal == Vec2d{} || manifold_normal.dot(normal) >= 0.98)) {
    normal = manifold_normal;
    float deepest = manifold.points[0].separation;
    for (int i = 1; i < manifold.pointCount; ++i)
      deepest = std::min(deepest, manifold.points[i].separation);
    int count = 0;
    for (int i = 0; i < manifold.pointCount; ++i) {
      if (manifold.points[i].separation > deepest + MANIFOLD_TIE) continue;
      point += from_solver(b2RotateVector(a.q, manifold.points[i].point));
      ++count;
    }
    point = point / count;
  } else {
    point =
        from_solver(b2RotateVector(a.q, b2MulSV(0.5f, b2Add(distance.pointA, distance.pointB))));
  }
  const double length = normal.length();
  if (!(length > 0) || !std::isfinite(length) || !is_finite(point)) return {false, {}};
  const auto second_center = pair.second_motion.center + pair.second_motion.velocity * time;
  return {
      true,
      InstantContactPoint{
          pair.first.part, pair.second.part, point, point, point - second_center, normal / length
      }
  };
}

double closing_speed(
    const InstantCraftState &first,
    const InstantCraftState &second,
    const InstantContactPoint &contact
) {
  return (point_velocity(first, contact.first_lever_meters) -
          point_velocity(second, contact.second_lever_meters))
      .dot(contact.normal);
}

// On a translation the distance between convex sets is convex in time.
double linear_minimum(const ShapePair &pair, double start, double end) {
  for (int i = 0; i < 40; ++i) {
    const auto a = std::lerp(start, end, 1.0 / 3);
    const auto b = std::lerp(start, end, 2.0 / 3);
    const auto left = pair.distance(a);
    const auto right = pair.distance(b);
    if (!std::isfinite(left) || !std::isfinite(right))
      return std::numeric_limits<double>::quiet_NaN();
    if (left <= right) end = b;
    else start = a;
  }
  return pair.distance(std::midpoint(start, end));
}

// Rotation can introduce several local minima. Bound each interval by the
// maximum travel from its midpoint, and refine only intervals that could
// improve the best measured separation.
double rotating_minimum(const ShapePair &pair, double start, double end) {
  double best = std::numeric_limits<double>::infinity();
  constexpr int SAMPLE_LIMIT = 4096;
  struct Interval {
    double start;
    double end;
    double lower_bound;
  };
  const auto compare = [](const Interval &a, const Interval &b) {
    return a.lower_bound > b.lower_bound;
  };
  std::priority_queue<Interval, std::vector<Interval>, decltype(compare)> pending(compare);
  const double speed = pair.speed_bound();
  const auto sample = [&](double a, double b) {
    const double distance = pair.distance(std::midpoint(a, b));
    if (!std::isfinite(distance)) return false;
    best = std::min(best, distance);
    const double lower = distance - speed * (b - a) / 2;
    if (lower < best - ROTATING_SEPARATION_ACCURACY_METERS) pending.push({a, b, lower});
    return true;
  };
  if (!sample(start, end)) return std::numeric_limits<double>::quiet_NaN();
  for (int i = 0;
       !pending.empty() && pending.top().lower_bound < best - ROTATING_SEPARATION_ACCURACY_METERS;
       ++i) {
    if (i == SAMPLE_LIMIT) return std::numeric_limits<double>::quiet_NaN();
    const auto interval = pending.top();
    pending.pop();
    const auto middle = std::midpoint(interval.start, interval.end);
    if (!sample(interval.start, middle) || !sample(middle, interval.end))
      return std::numeric_limits<double>::quiet_NaN();
  }
  return best;
}

double separation_floor(double closing) {
  return std::min(
      closing, std::max(INSTANT_SEPARATION_FLOOR_M_PER_S, INSTANT_SEPARATION_FRACTION * closing)
  );
}

} // namespace

InstantCast cast_instant_contact(
    const InstantCraftState &first, const InstantCraftState &second, bool start_at_sample
) {
  InstantCast result;
  result.state = InstantCastState::inconclusive;
  const Vec2d relative_velocity = second.velocity_m_per_s - first.velocity_m_per_s;
  const Vec2d second_offset = second.center_meters - first.center_meters;
  const double speed = relative_velocity.length();
  if (!valid_dynamics(first) || !valid_dynamics(second) || !representable(second_offset) ||
      !(speed > 0) || !std::isfinite(speed))
    return result;

  std::vector<Shape> first_shapes;
  std::vector<Shape> second_shapes;
  double first_radius, second_radius;
  if (!build_shapes(first, first_shapes, first_radius) ||
      !build_shapes(second, second_shapes, second_radius))
    return result;
  const double half_window = (first_radius + second_radius) / speed;
  const double turn =
      std::max(std::abs(first.spin_rad_per_s), std::abs(second.spin_rad_per_s)) * 2 * half_window;
  if (!(half_window > 0) || !std::isfinite(half_window) || !std::isfinite(turn) ||
      !representable(second_offset - relative_velocity * half_window) ||
      !representable(second_offset + relative_velocity * half_window) ||
      !representable(relative_velocity * (2 * half_window)))
    return result;

  const Motion first_motion{{}, {}, first.spin_rad_per_s};
  const Motion second_motion{second_offset, relative_velocity, second.spin_rad_per_s};
  // Box2D interpolates the endpoint rotations along the short arc. Subdivide
  // genuine angular motion so each sweep preserves the direction of rotation.
  constexpr int MAX_SWEEPS = 256;
  constexpr double MAX_SWEEP_TURN_RAD = 0.25;
  const double window_start = start_at_sample ? 0 : -half_window;
  const bool rotating = turn > 0;
  const double sweep_count =
      std::max(1.0, std::ceil(turn * (start_at_sample ? 0.5 : 1) / MAX_SWEEP_TURN_RAD));
  if (!std::isfinite(sweep_count)) return result;
  const int sweeps = static_cast<int>(std::min<double>(sweep_count, MAX_SWEEPS));

  double earliest = std::numeric_limits<double>::infinity();
  double uncertain = std::numeric_limits<double>::infinity();
  std::optional<InstantContactPoint> primary;
  const Shape *primary_first = nullptr;
  const Shape *primary_second = nullptr;
  bool ordinary_contact = false;
  const auto closest =
      std::clamp(-second_offset.dot(relative_velocity / speed) / speed, window_start, half_window);
  const double center_clearance = (second_offset + relative_velocity * closest).length();
  const auto record = [&](const ShapePair &pair, const InstantContactPoint &point, double time) {
    if (time >= earliest) return;
    earliest = time;
    primary = point;
    primary_first = &pair.first;
    primary_second = &pair.second;
  };
  const auto search = [&](const ShapePair &pair) {
    if (center_clearance > pair.first.radius + pair.second.radius + contact_band()) return;
    double searched_through = window_start;
    for (int segment = 0; segment < sweeps; ++segment) {
      double begin = searched_through;
      if (begin >= earliest) break;
      const double end = std::lerp(window_start, half_window, (segment + 1) / sweep_count);
      if (!(end > begin)) break;
      searched_through = end;
      auto initial = contact_at(pair, begin);
      // TOI would repeatedly return a separating contact at fraction zero.
      // Follow its departure in small increments, checking for a reversal.
      constexpr int DEPARTURE_SAMPLE_LIMIT = 256;
      const double departure_step = contact_band() / (2 * pair.speed_bound());
      for (int i = 0; initial.valid && initial.point && begin < end; ++i) {
        const double closing = closing_speed(first, second, *initial.point);
        if (closing > INSTANT_TOUCHING_CLOSING_M_PER_S) {
          record(pair, *initial.point, begin);
          return;
        }
        if (begin == window_start && (closing > 0 || pair.distance(begin) <= MANIFOLD_TIE))
          ordinary_contact = true;
        if (!rotating) return;
        const double next = std::min(end, begin + departure_step);
        if (i == DEPARTURE_SAMPLE_LIMIT || next <= begin) {
          uncertain = std::min(uncertain, begin);
          return;
        }
        begin = next;
        initial = contact_at(pair, begin);
      }
      if (!initial.valid) {
        uncertain = std::min(uncertain, begin);
        break;
      }
      if (begin == end || begin > earliest) continue;

      double fraction;
      Vec2d normal;
      if (rotating) {
        const b2TOIInput input{
            pair.first.proxy,
            pair.second.proxy,
            first_motion.sweep(begin, end),
            second_motion.sweep(begin, end),
            1
        };
        const auto cast = b2ComputeTimeOfImpact(&input);
        if (cast.state == b2_toiStateSeparated) continue;
        if (cast.state != b2_toiStateHit) {
          uncertain = std::min(uncertain, begin);
          break;
        }
        fraction = cast.fraction;
        normal = from_solver(cast.normal);
      } else {
        const auto displacement = relative_velocity * (end - begin);
        const b2ShapeCastPairInput input{
            pair.first.proxy,
            pair.second.proxy,
            second_motion.at(begin),
            to_solver(displacement),
            1,
            false
        };
        const auto cast = b2CastShape(&input);
        if (!cast.hit) {
          if (cast.iterations >= DISTANCE_ITERATION_LIMIT) uncertain = std::min(uncertain, begin);
          break;
        }
        fraction = cast.fraction;
        normal = from_solver(cast.normal);
      }
      if (!std::isfinite(fraction) || fraction < 0 || fraction > 1) {
        uncertain = std::min(uncertain, begin);
        break;
      }
      const double time = std::lerp(begin, end, fraction);
      if (time > earliest) break;
      const auto sample = contact_at(pair, time, normal);
      if (!sample.valid || !sample.point) {
        uncertain = std::min(uncertain, begin);
        break;
      }
      if (closing_speed(first, second, *sample.point) > 0) {
        record(pair, *sample.point, time);
        break;
      }
    }
    // A known early hit remains usable even if the rest of a long sweep is
    // outside the query budget.
    if (searched_through < half_window && searched_through < earliest)
      uncertain = std::min(uncertain, searched_through);
  };

  for (const auto &a : first_shapes)
    for (const auto &b : second_shapes)
      search({a, b, first_motion, second_motion});

  if (std::isfinite(uncertain) && (!primary || uncertain < earliest)) return result;
  if (primary) {
    static_cast<InstantContactPoint &>(result.contact) = *primary;
    result.contact.offset_sec = earliest;
    result.contact.at_window_start = earliest == window_start;
    for (const auto &a : first_shapes) {
      for (const auto &b : second_shapes) {
        if (&a == primary_first && &b == primary_second) continue;
        const auto sample = contact_at({a, b, first_motion, second_motion}, earliest);
        if (!sample.valid) return result;
        if (sample.point && *sample.point != *primary &&
            std::ranges::find(result.contact.simultaneous, *sample.point) ==
                result.contact.simultaneous.end())
          result.contact.simultaneous.push_back(*sample.point);
      }
    }
    const auto response = instant_impulse(first, second, result.contact);
    if (response.status == InstantImpulseStatus::invalid ||
        response.status == InstantImpulseStatus::separating)
      return result;
    result.state = InstantCastState::hit;
    return result;
  }

  if (ordinary_contact) {
    result.state = InstantCastState::ordinary_contact;
    return result;
  }
  double margin = std::numeric_limits<double>::infinity();
  for (const auto &a : first_shapes) {
    for (const auto &b : second_shapes) {
      if (center_clearance - a.radius - b.radius >= margin) continue;
      const ShapePair pair{a, b, first_motion, second_motion};
      const auto distance = rotating ? rotating_minimum(pair, window_start, half_window)
                                     : linear_minimum(pair, window_start, half_window);
      if (!std::isfinite(distance)) return result;
      // A rotating TOI miss with an unresolved geometric minimum cannot
      // certify separation. A departing contact can start within the band.
      if (rotating && distance <= ROTATING_SEPARATION_ACCURACY_METERS &&
          pair.distance(window_start) > contact_band())
        return result;
      margin = std::min(margin, distance);
    }
  }
  result.state = InstantCastState::clear;
  result.clear_margin_meters = margin;
  return result;
}

InstantImpulse instant_impulse(
    const InstantCraftState &first, const InstantCraftState &second, const InstantContact &contact
) {
  InstantImpulse result;
  if (!valid_dynamics(first) || !valid_dynamics(second)) return result;

  struct Constraint {
    Vec2d normal;
    double first_lever;
    double second_lever;
    double closing;
    double target;
    double diagonal;
    double impulse{};
  };
  const auto relative = second.velocity_m_per_s - first.velocity_m_per_s;
  const double inverse_mass = 1 / first.mass_kg + 1 / second.mass_kg;
  std::vector<Constraint> constraints;
  constraints.reserve(1 + contact.simultaneous.size());
  const auto append = [&](const InstantContactPoint &point) {
    const double closing = closing_speed(first, second, point);
    const double first_lever = point.first_lever_meters.cross(point.normal);
    const double second_lever = point.second_lever_meters.cross(point.normal);
    const double diagonal = inverse_mass + first_lever * first_lever / first.inertia_kg_m2 +
                            second_lever * second_lever / second.inertia_kg_m2;
    if (!std::isfinite(closing) || !std::isfinite(diagonal) || !(diagonal > 0) ||
        std::abs(point.normal.dot(point.normal) - 1) > 1e-6)
      return false;
    constraints.push_back(
        {point.normal,
         first_lever,
         second_lever,
         closing,
         closing + (closing > 0 ? separation_floor(closing) : 0),
         diagonal}
    );
    return true;
  };
  if (!append(contact)) return result;
  for (const auto &point : contact.simultaneous)
    if (!append(point)) return result;

  if (std::ranges::none_of(constraints, [](const auto &row) { return row.closing > 0; })) {
    result.status = InstantImpulseStatus::separating;
    return result;
  }
  Vec2d net;
  double first_moment = 0;
  double second_moment = 0;
  const auto response = [&](const Constraint &row) {
    return inverse_mass * net.dot(row.normal) +
           first_moment * row.first_lever / first.inertia_kg_m2 +
           second_moment * row.second_lever / second.inertia_kg_m2;
  };
  constexpr double SOLVE_TOLERANCE_M_PER_S = 1e-7;
  // Solve all simultaneous unilateral normal constraints before applying a
  // single aggregate linear and angular impulse to each craft.
  for (int iteration = 0; iteration < 256; ++iteration) {
    for (auto &row : constraints) {
      const double next = std::max(0.0, row.impulse + (row.target - response(row)) / row.diagonal);
      const double change = next - row.impulse;
      row.impulse = next;
      net += change * row.normal;
      first_moment += change * row.first_lever;
      second_moment += change * row.second_lever;
    }
    if (std::ranges::all_of(constraints, [&](const auto &row) {
          const double error = response(row) - row.target;
          return error >= -SOLVE_TOLERANCE_M_PER_S &&
                 (row.impulse == 0 || error <= SOLVE_TOLERANCE_M_PER_S);
        }))
      break;
  }

  double work = 0;
  double quadratic = 0;
  double raise = 1;
  double max_scale = std::numeric_limits<double>::infinity();
  for (const auto &row : constraints) {
    const double change = response(row);
    if (change < row.target - SOLVE_TOLERANCE_M_PER_S ||
        (row.impulse > 0 && change > row.target + SOLVE_TOLERANCE_M_PER_S))
      return result;
    work += row.impulse * row.closing;
    quadratic += row.impulse * change;
    if (change < 0) max_scale = std::min(max_scale, row.target / change);
    const double center_closing = -relative.dot(row.normal);
    if (!(center_closing > 0)) continue;
    const double center_change = inverse_mass * net.dot(row.normal);
    raise = std::max(
        raise,
        center_change > 0 ? (center_closing + separation_floor(center_closing)) / center_change
                          : std::numeric_limits<double>::infinity()
    );
  }
  if (!(work > 0) || !(quadratic > 0) || !std::isfinite(work) || !std::isfinite(quadratic))
    return result;
  const double scale = std::min({raise, max_scale, 2 * work / quadratic});
  if (scale < 1 - 1e-9 || !std::isfinite(scale)) return result;

  result.status = scale + 1e-9 >= raise ? InstantImpulseStatus::applied
                                        : InstantImpulseStatus::unreachable_separation;
  double total_contact_impulse = 0;
  for (const auto &row : constraints)
    total_contact_impulse += scale * row.impulse;
  const double resultant = net.length() * scale;
  // Opposing normal impulses can cancel in translation while still
  // transferring angular momentum. Report their strength at the contact.
  const bool has_resultant = resultant > total_contact_impulse * 1e-9;
  result.normal_impulse_newton_sec = has_resultant ? resultant : total_contact_impulse;
  const auto direction = has_resultant ? net / net.length() : contact.normal;
  const auto incoming = point_velocity(second, contact.second_lever_meters) -
                        point_velocity(first, contact.first_lever_meters);
  result.incoming_normal_m_per_s = incoming.dot(direction);
  result.incoming_tangential_m_per_s = incoming.dot(-direction.perpendicular());
  result.first_delta_velocity_m_per_s = net * (-scale / first.mass_kg);
  result.second_delta_velocity_m_per_s = net * (scale / second.mass_kg);
  result.first_angular_impulse_kg_m2_per_s = -scale * first_moment;
  result.second_angular_impulse_kg_m2_per_s = scale * second_moment;
  result.first_delta_spin_rad_per_s =
      result.first_angular_impulse_kg_m2_per_s / first.inertia_kg_m2;
  result.second_delta_spin_rad_per_s =
      result.second_angular_impulse_kg_m2_per_s / second.inertia_kg_m2;
  result.severity_joules = 0.5 * work * scale;
  if (!(result.normal_impulse_newton_sec > 0) || !std::isfinite(result.normal_impulse_newton_sec) ||
      !is_finite(result.first_delta_velocity_m_per_s) ||
      !is_finite(result.second_delta_velocity_m_per_s) ||
      !std::isfinite(result.first_delta_spin_rad_per_s) ||
      !std::isfinite(result.second_delta_spin_rad_per_s) || !std::isfinite(result.severity_joules))
    return {};
  return result;
}

} // namespace flop::physics
