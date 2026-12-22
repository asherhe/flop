#include "flop/physics/contact_refinement.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "flop/physics/contact_index.hpp"
#include "flop/physics/contact_settings.hpp"

namespace flop::physics {
namespace {

// Starting values from experiment/dynamic-collision-contact at 0f40792.
constexpr double CONTACT_TRAVEL_METERS = 0.025;
constexpr float CHECKPOINT_PAD_METERS = 0.01f;
constexpr float CONTACT_SAMPLE_DISTANCE_METERS = 0.02f;
constexpr float QUIET_CONTACT_DEPTH_METERS = 0.005f;
constexpr float QUIET_POINT_SPEED_M_PER_S = 0.05f;
constexpr double QUIET_CONTACT_FORCE_NEWTONS = 200.0;
constexpr double QUIET_CONTACT_TIME_SEC = 0.01;
constexpr double FINE_STEP_CEILING_SEC = 1.0 / 240.0;
constexpr double FINE_STEP_FLOOR_SEC = 1e-6;
constexpr double MAX_STEP_GROWTH = 2.0;
constexpr float ROTATIONAL_SWEEP_TRAVEL_METERS = 0.001f;
constexpr double PRESENTATION_SEVERITY_WORK_FRACTION = 0.5;

Vec2d to_vector(b2Vec2 vector) {
  return {vector.x, vector.y};
}

b2AABB padded(b2AABB bounds, b2Vec2 pad) {
  return {b2Sub(bounds.lowerBound, pad), b2Add(bounds.upperBound, pad)};
}

b2AABB polygon_bounds(const b2Polygon &polygon, b2Transform transform) {
  const auto first = b2TransformPoint(transform, polygon.vertices[0]);
  b2AABB bounds{first, first};
  for (int i = 1; i < polygon.count; ++i) {
    const auto point = b2TransformPoint(transform, polygon.vertices[i]);
    bounds.lowerBound = b2Min(bounds.lowerBound, point);
    bounds.upperBound = b2Max(bounds.upperBound, point);
  }
  return padded(bounds, {polygon.radius, polygon.radius});
}


enum class CastState { clear, hit, overlapping, inconclusive };
struct CastResult {
  CastState state;
  double fraction{};
};

bool solver_vector_fits(Vec2d value) {
  const double maximum = std::numeric_limits<float>::max();
  return std::abs(value.x) <= maximum && std::abs(value.y) <= maximum;
}

bool distance_query_fits(Vec2d value) {
  // Box2D squares and sums local offsets in single precision.
  const double limit = std::sqrt(std::numeric_limits<float>::max()) / 8;
  return std::abs(value.x) <= limit && std::abs(value.y) <= limit;
}

b2Vec2 to_solver(Vec2d value) {
  return {static_cast<float>(value.x), static_cast<float>(value.y)};
}

CastResult cast_fraction(
    const ContactShape &a,
    const ContactShape &b,
    b2Sweep sweep_a,
    b2Sweep sweep_b,
    double rotation_travel
) {
  // The two sweeps already use relative coordinates with common drift removed.
  if (rotation_travel < ROTATIONAL_SWEEP_TRAVEL_METERS) {
    const auto xf_a = b2GetSweepTransform(&sweep_a, 0);
    const auto xf_b = b2GetSweepTransform(&sweep_b, 0);
    const b2ShapeCastPairInput query{
        a.proxy,
        b.proxy,
        b2InvMulTransforms(xf_a, xf_b),
        b2InvRotateVector(xf_a.q, b2Sub(sweep_b.c2, sweep_b.c1)),
        1,
        false
    };
    const auto hit = b2CastShape(&query);
    if (hit.hit && std::isfinite(hit.fraction))
      return {hit.fraction > 0 ? CastState::hit : CastState::overlapping, hit.fraction};
    // The pinned Box2D 3.2.0 API has no status for linear cast nonconvergence.
    constexpr int BOX2D_CAST_ITERATION_LIMIT = 20;
    return {
        hit.hit || hit.iterations >= BOX2D_CAST_ITERATION_LIMIT ? CastState::inconclusive
                                                                : CastState::clear
    };
  }

  const b2TOIInput query{a.proxy, b.proxy, sweep_a, sweep_b, 1};
  const auto hit = b2ComputeTimeOfImpact(&query);
  switch (hit.state) {
  case b2_toiStateSeparated: return {CastState::clear};
  case b2_toiStateOverlapped: return {CastState::overlapping};
  case b2_toiStateHit:
    if (std::isfinite(hit.fraction))
      return {hit.fraction > 0 ? CastState::hit : CastState::overlapping, hit.fraction};
    return {CastState::inconclusive};
  case b2_toiStateUnknown:
  case b2_toiStateFailed: return {CastState::inconclusive};
  }
  return {CastState::inconclusive};
}

double limited_duration(double speed, double acceleration) {
  // Positive root of acceleration*t*t + speed*t = allowance.
  const double denominator =
      speed + std::sqrt(speed * speed + 4 * acceleration * CONTACT_TRAVEL_METERS);
  return denominator > 0 ? 2 * CONTACT_TRAVEL_METERS / denominator : FINE_STEP_CEILING_SEC;
}

double bounded_progress(
    double planned, double remaining, int steps_left, world::ContactRefinementStats &stats
) {
  planned = std::clamp(planned, std::min(remaining, FINE_STEP_FLOOR_SEC), remaining);
  // Reserve the last quarter for progress even when accuracy needs a shorter solve.
  if (steps_left <= ContactRefinement::MAX_WORLD_STEPS / 4) {
    const double progress = remaining / steps_left;
    if (progress > planned) {
      ++stats.budget_enlargements;
      stats.maximum_enlargement = std::max(stats.maximum_enlargement, progress / planned);
      return progress;
    }
  }
  return planned;
}

} // namespace

void ContactRefinement::begin(std::span<const ContactBody> bodies) {
  body_index_.clear();
  for (std::size_t index = 0; index < bodies.size(); ++index)
    body_index_.emplace(b2StoreBodyId(bodies[index].body), index);
  shapes_.clear();
}

double ContactRefinement::plan(
    std::span<const ContactBody> bodies,
    double remaining,
    int substeps,
    int steps_left,
    world::ContactRefinementStats &stats
) {
  motion_.clear();
  motion_.reserve(bodies.size());
  bool invalid_bounds = false;
  shapes_.clear();
  for (const auto &body : bodies) {
    const auto center = b2ToVec2(b2Body_GetWorldCenter(body.body));
    const auto rotation = b2Body_GetRotation(body.body);
    const auto velocity = b2Body_GetLinearVelocity(body.body);
    const auto spin = b2Body_GetAngularVelocity(body.body);
    const auto local_center = b2Body_GetLocalCenter(body.body);
    const auto body_index = motion_.size();
    motion_.push_back({center, velocity, rotation, spin});

    const auto start = b2Transform{b2Sub(center, b2RotateVector(rotation, local_center)), rotation};
    const auto drift = remaining * to_vector(velocity);
    const auto acceleration = remaining * remaining * to_vector(b2Abs(body.acceleration));
    const double rotation_bound =
        remaining * (std::abs(spin) + remaining * std::abs(body.angular_acceleration));
    if (!solver_vector_fits(drift) || !solver_vector_fits(acceleration) ||
        !solver_vector_fits(to_vector(start.p)) || !std::isfinite(rotation_bound) ||
        !std::isfinite(rotation.c) || !std::isfinite(rotation.s)) {
      invalid_bounds = true;
      continue;
    }
    for (const auto &shape : body.shapes) {
      const auto aabb = polygon_bounds(shape.polygon, start);
      const double turn =
          std::min(2.0, rotation_bound) * (shape.radius_meters + b2Length(local_center));
      const auto margin = Vec2d{turn, turn} + acceleration +
                          Vec2d{CONTACT_SAMPLE_DISTANCE_METERS, CONTACT_SAMPLE_DISTANCE_METERS};
      const auto lower = to_vector(aabb.lowerBound) + margin * -1 +
                         Vec2d{std::min(0.0, drift.x), std::min(0.0, drift.y)};
      const auto upper = to_vector(aabb.upperBound) + margin +
                         Vec2d{std::max(0.0, drift.x), std::max(0.0, drift.y)};
      if (!solver_vector_fits(lower) || !solver_vector_fits(upper)) {
        invalid_bounds = true;
        continue;
      }
      shapes_.push_back({body_index, &shape, local_center, {to_solver(lower), to_solver(upper)}});
    }
  }

  double checkpoint = remaining;
  double after_checkpoint = 0;
  std::optional<ContactPair> checkpoint_pair;
  double loaded_target = FINE_STEP_CEILING_SEC;
  auto active_pairs = timing_.loaded_pairs;
  bool loaded = !active_pairs.empty();
  double unresolved_limit = remaining;
  if (invalid_bounds) {
    ++stats.invalid_motion_queries;
    checkpoint = std::min(remaining * 0.5, FINE_STEP_CEILING_SEC);
    unresolved_limit = checkpoint;
  }

  visit_swept_overlaps(std::span(shapes_), [&](const SweptShape &first, const SweptShape &second) {
    const bool reverse = bodies[second.body].terrain;
    const auto &a = reverse ? second : first;
    const auto &b = reverse ? first : second;
    const auto &ba = bodies[a.body];
    const auto &bb = bodies[b.body];
    if (bb.terrain || (!ba.terrain && ba.craft == bb.craft)) return;
    std::optional<ContactPair> pair;
    if (!ba.terrain) pair = std::minmax(ba.craft, bb.craft);
    const auto craft_support = pair ? timing_.craft_contact_quiet_sec.find(*pair)
                                    : timing_.craft_contact_quiet_sec.end();
    const auto terrain_support = ba.terrain
                                     ? timing_.terrain_episodes.find({bb.craft, a.shape->terrain->body})
                                     : timing_.terrain_episodes.end();
    const bool sustained =
        (craft_support != timing_.craft_contact_quiet_sec.end() &&
         craft_support->second >= SUPPORT_QUIET_SEC) ||
        (terrain_support != timing_.terrain_episodes.end() &&
         terrain_support->second.quiet_sec >= SUPPORT_QUIET_SEC);
    const auto &ma = motion_[a.body];
    const auto &mb = motion_[b.body];
    const Vec2d relative_velocity = to_vector(mb.velocity) - to_vector(ma.velocity);
    const Vec2d acceleration = to_vector(bb.acceleration) - to_vector(ba.acceleration);
    const Vec2d relative_center = to_vector(mb.center) - to_vector(ma.center);
    const double radius_a = a.shape->radius_meters + b2Length(a.local_center);
    const double radius_b = b.shape->radius_meters + b2Length(b.local_center);
    const double surface_acceleration = acceleration.length() +
                                        std::abs(ba.angular_acceleration) * radius_a +
                                        std::abs(bb.angular_acceleration) * radius_b;
    const double rotation_speed = std::abs(ma.spin) * radius_a + std::abs(mb.spin) * radius_b;
    const double surface_speed = relative_velocity.length() + rotation_speed;
    const double rate = surface_speed + remaining * surface_acceleration;

    const auto shorter_checkpoint = [&](double seconds) {
      if (seconds < checkpoint) {
        checkpoint = seconds;
        after_checkpoint = 0;
      }
    };
    const auto shorten_unresolved = [&](double seconds) {
      unresolved_limit = std::min(unresolved_limit, seconds);
      shorter_checkpoint(seconds);
    };
    if (!distance_query_fits(relative_center) || !std::isfinite(rate)) {
      ++stats.invalid_motion_queries;
      shorten_unresolved(std::min(FINE_STEP_CEILING_SEC, remaining * 0.5));
      return;
    }

    b2Sweep sweep_a{a.local_center, {}, {}, ma.rotation, ma.rotation};
    b2Sweep sweep_b{
        b.local_center,
        to_solver(relative_center),
        to_solver(relative_center),
        mb.rotation,
        mb.rotation
    };
    const auto xf_a = b2GetSweepTransform(&sweep_a, 0);
    const auto xf_b = b2GetSweepTransform(&sweep_b, 0);
    const auto transform = b2InvMulTransforms(xf_a, xf_b);
    if (!distance_query_fits(to_vector(transform.p))) {
      ++stats.invalid_motion_queries;
      shorten_unresolved(std::min(FINE_STEP_CEILING_SEC, remaining * 0.5));
      return;
    }
    b2SimplexCache cache{};
    const auto manifold = a.shape->chain
                              ? b2CollideChainSegmentAndPolygon(
                                    &*a.shape->chain, &b.shape->polygon, transform, &cache
                                )
                              : b2CollidePolygons(&a.shape->polygon, &b.shape->polygon, transform);

    const auto normal = to_vector(b2RotateVector(ma.rotation, manifold.normal));
    bool at_contact = false;
    for (int i = 0; i < manifold.pointCount; ++i) {
      const auto &point = manifold.points[i];
      if (point.separation > CONTACT_SAMPLE_DISTANCE_METERS) continue;
      const auto r_a = b2RotateVector(ma.rotation, b2Sub(point.point, a.local_center));
      const auto r_b = b2Sub(r_a, to_solver(relative_center));
      const auto v_a = to_vector(ma.velocity) + to_vector(b2CrossSV(ma.spin, r_a));
      const auto v_b = to_vector(mb.velocity) + to_vector(b2CrossSV(mb.spin, r_b));
      const double point_speed = (v_b - v_a).length();
      at_contact = at_contact || point.separation <= QUIET_CONTACT_DEPTH_METERS;
      const double normal_speed_meters_per_sec = std::abs((v_b - v_a).dot(normal));
      const bool needs_refinement =
          ba.terrain || sustained
              ? normal_speed_meters_per_sec >= SUPPORT_NORMAL_SPEED_METERS_PER_SEC
              : point_speed + FINE_STEP_CEILING_SEC * surface_acceleration >
                        QUIET_POINT_SPEED_M_PER_S ||
                    point.separation < -QUIET_CONTACT_DEPTH_METERS;
      if (needs_refinement) {
        loaded_target =
            std::min(loaded_target, limited_duration(point_speed, surface_acceleration));
        if (pair) active_pairs.insert(*pair);
        loaded = true;
      }
    }

    // Small displacements already fit the fine-contact travel allowance.
    if (at_contact || rate * remaining < CONTACT_TRAVEL_METERS) return;
    if (ba.terrain && sustained && surface_speed * remaining < CONTACT_TRAVEL_METERS) {
      // the supported pose already resolves ordinary inward acceleration. keep
      // the sweep for measurable translation, rotation, or a different face.
      const auto edge = to_vector(b2RotateVector(
          ma.rotation, b2Sub(a.shape->chain->segment.point2, a.shape->chain->segment.point1)
      ));
      if (acceleration.dot(edge.perpendicular()) > 0 &&
          std::abs(bb.angular_acceleration) * radius_b * remaining * remaining <
              CONTACT_TRAVEL_METERS)
        return;
    }

    // Bound the departure from the swept chord before treating its result as
    // valid for the full interval. The t² allowance also bounds angular
    // acceleration at the tips and curvature after a direction reversal.
    constexpr double MAX_SWEEP_ERROR_METERS = 0.001;
    constexpr double MAX_SWEEP_TURN_RAD = 0.25;
    double query_sec = checkpoint;
    if (surface_acceleration > 0)
      query_sec = std::min(query_sec, std::sqrt(MAX_SWEEP_ERROR_METERS / surface_acceleration));
    const double angular_speed = std::max(
        std::abs(ma.spin) + remaining * std::abs(ba.angular_acceleration),
        std::abs(mb.spin) + remaining * std::abs(bb.angular_acceleration)
    );
    if (angular_speed > 0) {
      // Bound the spatial error of the rotation interpolation as well as the
      // angle covered by the sweep, including for long rotating parts.
      const double turn = std::min(
          MAX_SWEEP_TURN_RAD, std::cbrt(MAX_SWEEP_ERROR_METERS / std::max(radius_a, radius_b))
      );
      query_sec = std::min(query_sec, turn / angular_speed);
    }

    // Match the constant-load semi-implicit endpoint for the configured Box2D
    // substeps. Both COM positions in this query are expressed relative to A.
    const double integration = query_sec * query_sec * (1.0 + 1.0 / substeps) * 0.5;
    const auto displacement = query_sec * relative_velocity + integration * acceleration;
    const auto end = relative_center + displacement;
    if (!distance_query_fits(displacement) || !distance_query_fits(end)) {
      ++stats.invalid_motion_queries;
      shorten_unresolved(std::min(FINE_STEP_CEILING_SEC, query_sec * 0.5));
      return;
    }
    sweep_b.c2 = to_solver(end);
    const double turn_a = query_sec * ma.spin + integration * ba.angular_acceleration;
    const double turn_b = query_sec * mb.spin + integration * bb.angular_acceleration;
    sweep_a.q2 = b2MulRot(ma.rotation, b2MakeRot(static_cast<float>(turn_a)));
    sweep_b.q2 = b2MulRot(mb.rotation, b2MakeRot(static_cast<float>(turn_b)));

    const auto cast = cast_fraction(
        *a.shape,
        *b.shape,
        sweep_a,
        sweep_b,
        query_sec * rotation_speed + integration * (std::abs(ba.angular_acceleration) * radius_a +
                                                    std::abs(bb.angular_acceleration) * radius_b)
    );
    switch (cast.state) {
    case CastState::clear: shorter_checkpoint(query_sec); break;
    case CastState::inconclusive:
      ++stats.inconclusive_casts;
      shorten_unresolved(
          std::min(query_sec * 0.5, limited_duration(surface_speed, surface_acceleration))
      );
      break;
    case CastState::overlapping:
      if (pair) active_pairs.insert(*pair);
      loaded_target =
          std::min(loaded_target, limited_duration(surface_speed, surface_acceleration));
      loaded = true;
      break;
    case CastState::hit: {
      const double hit_time =
          std::min(query_sec, cast.fraction * query_sec + CHECKPOINT_PAD_METERS / rate);
      if (hit_time <= checkpoint) {
        checkpoint = hit_time;
        after_checkpoint =
            std::min(FINE_STEP_CEILING_SEC, limited_duration(surface_speed, surface_acceleration));
        checkpoint_pair = pair;
      }
      break;
    }
    }
  });

  double planned = remaining;
  if (loaded || timing_.planned_duration > 0) {
    const double target = std::max(FINE_STEP_FLOOR_SEC, loaded_target);
    if (loaded) {
      timing_.quiet_duration = 0;
      timing_.pairs = std::move(active_pairs);
    } else if (
        timing_.quiet_duration >= QUIET_CONTACT_TIME_SEC &&
        timing_.planned_duration >= FINE_STEP_CEILING_SEC
    ) {
      timing_.pairs.clear();
      timing_.planned_duration = 0;
      timing_.quiet_duration = 0;
    }

    if (loaded || timing_.planned_duration > 0) {
      timing_.planned_duration = timing_.planned_duration > 0
                                     ? std::min(target, MAX_STEP_GROWTH * timing_.planned_duration)
                                     : target;
      planned = timing_.planned_duration;
    }
  }
  if (checkpoint <= planned) {
    planned = checkpoint;
    if (after_checkpoint > 0) {
      if (checkpoint_pair) timing_.pairs.insert(*checkpoint_pair);
      timing_.planned_duration = timing_.planned_duration > 0
                                     ? std::min(timing_.planned_duration, after_checkpoint)
                                     : after_checkpoint;
      timing_.quiet_duration = 0;
    }
  }
  const double step = bounded_progress(planned, remaining, steps_left, stats);
  if (step > unresolved_limit) ++stats.unresolved_advances;
  return step;
}

void ContactRefinement::inherit(ContactTiming source) {
  const bool inherit_refinement = !source.pairs.empty() || !source.terrain_contacts.empty();
  timing_.terrain_contacts.merge(source.terrain_contacts);
  timing_.terrain_episodes.merge(source.terrain_episodes);
  timing_.craft_contact_quiet_sec.merge(source.craft_contact_quiet_sec);
  if (!inherit_refinement) return;
  timing_.pairs.merge(source.pairs);
  if (source.planned_duration > 0) {
    if (timing_.planned_duration > 0) {
      timing_.planned_duration = std::min(timing_.planned_duration, source.planned_duration);
      timing_.quiet_duration = std::min(timing_.quiet_duration, source.quiet_duration);
    } else {
      timing_.planned_duration = source.planned_duration;
      timing_.quiet_duration = source.quiet_duration;
    }
  }
  timing_.loaded_pairs.merge(source.loaded_pairs);
}

void ContactRefinement::remove(world::CraftId id) {
  std::erase_if(timing_.pairs, [&](const auto &pair) {
    return pair.first == id || pair.second == id;
  });
  std::erase_if(timing_.loaded_pairs, [&](const auto &pair) {
    return pair.first == id || pair.second == id;
  });
  std::erase_if(timing_.terrain_contacts, [&](const auto &contact) {
    return contact.craft == id;
  });
  std::erase_if(timing_.terrain_episodes, [&](const auto &item) { return item.first.first == id; });
  std::erase_if(timing_.craft_contact_quiet_sec, [&](const auto &item) {
    return item.first.first == id || item.first.second == id;
  });
  if (timing_.pairs.empty() && timing_.loaded_pairs.empty() && timing_.terrain_contacts.empty() &&
      timing_.terrain_episodes.empty() && timing_.craft_contact_quiet_sec.empty())
    timing_ = {};
}

NeighborhoodContactSample ContactRefinement::observe(
    std::span<const ContactBody> bodies,
    double start_ut,
    double end_ut,
    double duration,
    world::ContactRefinementStats &stats
) {
  NeighborhoodContactSample observation{start_ut, end_ut, {}, {}, {}, {}};
  auto previous_terrain = std::exchange(timing_.terrain_contacts, {});
  std::map<TerrainContactPair, bool> quiet_terrain;
  std::map<ContactPair, bool> quiet_craft;
  std::set<ContactPair> force_loaded;
  timing_.loaded_pairs.clear();
  timing_.quiet_duration += duration;
  for (std::size_t i = 0; i < bodies.size(); ++i) {
    const int capacity = b2Body_GetContactCapacity(bodies[i].body);
    if (capacity == 0) continue;
    contacts_.resize(capacity);
    const int count = b2Body_GetContactData(bodies[i].body, contacts_.data(), capacity);
    for (const auto &contact : std::span(contacts_).first(count)) {
      const auto body_a = b2Shape_GetBody(contact.shapeIdA);
      if (!B2_ID_EQUALS(body_a, bodies[i].body)) continue;
      const auto other = body_index_.find(b2StoreBodyId(b2Shape_GetBody(contact.shapeIdB)));
      if (other == body_index_.end()) continue;
      const auto j = other->second;
      if (bodies[i].terrain || bodies[j].terrain) {
        const bool ground_first = bodies[i].terrain;
        const auto terrain_index = ground_first ? i : j;
        const auto craft_index = ground_first ? j : i;
        const auto shape = ground_first ? contact.shapeIdA : contact.shapeIdB;
        const auto craft_shape = ground_first ? contact.shapeIdB : contact.shapeIdA;
        const auto &segments = bodies[terrain_index].shapes;
        const auto segment = std::ranges::find_if(segments, [&](const ContactShape &candidate) {
          return B2_ID_EQUALS(candidate.id, shape);
        });
        const auto *part_id = static_cast<const craft::PartId *>(b2Shape_GetUserData(craft_shape));
        if (segment == segments.end() || !segment->terrain || !part_id) {
          ++stats.unidentified_terrain_contacts;
          continue;
        }
        const world::CollisionPart part{bodies[craft_index].craft, *part_id};
        const TerrainContactKey key{part.craft, part.part.numeric(), *segment->terrain};
        const auto normal = ground_first ? contact.manifold.normal : b2Neg(contact.manifold.normal);
        for (int k = 0; k < contact.manifold.pointCount; ++k) {
          const auto &point = contact.manifold.points[k];
          if (point.separation > CONTACT_SAMPLE_DISTANCE_METERS && point.totalNormalImpulse <= 0)
            continue;
          timing_.terrain_contacts.insert(key);
          const auto &craft_motion = motion_[craft_index];
          const auto lever = ground_first ? point.anchorB : point.anchorA;
          const auto velocity = b2Add(craft_motion.velocity, b2CrossSV(craft_motion.spin, lever));
          const bool touching = point.separation <= QUIET_CONTACT_DEPTH_METERS ||
                                point.totalNormalImpulse > 0;
          const auto outward = to_vector(normal);
          auto incoming_meters_per_sec = to_vector(velocity);
          if (point.totalNormalImpulse > 0)
            incoming_meters_per_sec +=
                (point.normalVelocity - incoming_meters_per_sec.dot(outward)) * outward;
          const double normal_speed_meters_per_sec = incoming_meters_per_sec.dot(outward);
          if (touching) {
            auto &quiet =
                quiet_terrain.try_emplace({part.craft, segment->terrain->body}, true).first->second;
            quiet &= std::abs(normal_speed_meters_per_sec) < SUPPORT_NORMAL_SPEED_METERS_PER_SEC;
          }
          observation.terrain.push_back(
              {.terrain = *segment->terrain,
               .part = part,
               .ut_sec = start_ut,
               .frame = {},
               .point_meters = to_vector(b2Add(craft_motion.center, lever)),
               .outward_normal = outward,
               .incoming_m_per_s = incoming_meters_per_sec,
               .normal_impulse_newton_sec = point.totalNormalImpulse,
               .continued = previous_terrain.contains(key),
               .closing_speed_meters_per_sec = std::max(0.0, -normal_speed_meters_per_sec)}
          );
        }
        continue;
      }
      if (bodies[i].craft == bodies[j].craft) continue;
      const world::CollisionPart part_a{
          bodies[i].craft,
          *static_cast<const craft::PartId *>(b2Shape_GetUserData(contact.shapeIdA))
      };
      const world::CollisionPart part_b{
          bodies[j].craft,
          *static_cast<const craft::PartId *>(b2Shape_GetUserData(contact.shapeIdB))
      };
      const bool reverse = part_b.craft < part_a.craft;
      const ContactPair pair = std::minmax(part_a.craft, part_b.craft);
      const auto normal = contact.manifold.normal;
      const auto tangent = b2RightPerp(normal);
      bool nearby = false;
      double contact_force = 0;
      for (int k = 0; k < contact.manifold.pointCount; ++k) {
        const auto &point = contact.manifold.points[k];
        nearby = nearby || point.separation <= CONTACT_SAMPLE_DISTANCE_METERS;
        const auto &a = motion_[i];
        const auto &b = motion_[j];
        const auto v_a = b2Add(a.velocity, b2CrossSV(a.spin, point.anchorA));
        const auto v_b = b2Add(b.velocity, b2CrossSV(b.spin, point.anchorB));
        const auto relative = b2Sub(v_b, v_a);
        if (point.separation <= QUIET_CONTACT_DEPTH_METERS || point.totalNormalImpulse > 0) {
          auto &quiet = quiet_craft.try_emplace(pair, true).first->second;
          quiet &= std::abs(b2Dot(relative, normal)) < SUPPORT_NORMAL_SPEED_METERS_PER_SEC;
        }
        if (point.totalNormalImpulse <= 0) continue;
        contact_force += point.totalNormalImpulse / duration;
        // Sum the positive closing work proxy per point for presentation.
        const double normal_speed = b2Dot(relative, normal);
        observation.impulses.push_back(
            {.ut_sec = start_ut,
             .first = reverse ? part_b : part_a,
             .second = reverse ? part_a : part_b,
             .point_meters = to_vector(b2Add(a.center, point.anchorA)),
             .normal = to_vector(reverse ? b2Neg(normal) : normal),
             .incoming_normal_m_per_s = normal_speed,
             .incoming_tangential_m_per_s = b2Dot(relative, tangent),
             .normal_impulse_newton_sec = point.totalNormalImpulse,
             .tangential_impulse_newton_sec = {},
             .first_angular_impulse_kg_m2_per_s = {},
             .second_angular_impulse_kg_m2_per_s = {},
             .severity_joules = PRESENTATION_SEVERITY_WORK_FRACTION * point.totalNormalImpulse *
                                std::max(0.0, -normal_speed),
             .first_representation = bodies[reverse ? j : i].representation,
             .second_representation = bodies[reverse ? i : j].representation}
        );
      }
      if (contact_force >= QUIET_CONTACT_FORCE_NEWTONS) force_loaded.insert(pair);
      if (nearby || contact_force > 0) observation.nearby.push_back(pair);
    }
  }

  const auto previous_craft_quiet_sec = std::exchange(timing_.craft_contact_quiet_sec, {});
  for (const auto &[pair, quiet] : quiet_craft) {
    const auto previous = previous_craft_quiet_sec.find(pair);
    const double previous_sec = previous == previous_craft_quiet_sec.end() ? 0 : previous->second;
    const double quiet_sec = quiet ? previous_sec + duration : 0;
    timing_.craft_contact_quiet_sec.emplace(pair, quiet_sec);
    if (quiet_sec >= SUPPORT_QUIET_SEC) {
      observation.supported_craft.insert(pair.first);
      observation.supported_craft.insert(pair.second);
      force_loaded.erase(pair);
    }
  }
  timing_.loaded_pairs = std::move(force_loaded);
  timing_.pairs.insert(timing_.loaded_pairs.begin(), timing_.loaded_pairs.end());

  std::erase_if(timing_.terrain_episodes, [&](const auto &entry) {
    // brief separations while the craft settles belong to the same ground episode
    return start_ut - entry.second.last_contact_ut_sec > SUPPORT_QUIET_SEC;
  });
  for (auto &[pair, episode] : timing_.terrain_episodes)
    if (!quiet_terrain.contains(pair)) episode.quiet_sec = 0;
  for (const auto &[pair, quiet] : quiet_terrain) {
    auto &episode = timing_.terrain_episodes[pair];
    episode.last_contact_ut_sec = end_ut;
    episode.quiet_sec = quiet ? episode.quiet_sec + duration : 0;
    if (episode.quiet_sec >= SUPPORT_QUIET_SEC)
      observation.supported_craft.insert(pair.first);
  }

  std::map<TerrainContactPair, world::TerrainContact *> impacts;
  for (auto &contact : observation.terrain) {
    const TerrainContactPair pair{contact.part.craft, contact.terrain.body};
    const auto episode = timing_.terrain_episodes.find(pair);
    if (episode == timing_.terrain_episodes.end()) continue;
    contact.sustained_support = episode->second.quiet_sec >= SUPPORT_QUIET_SEC;
    if (episode->second.impact_observed || contact.normal_impulse_newton_sec <= 0 ||
        contact.closing_speed_meters_per_sec < SUPPORT_NORMAL_SPEED_METERS_PER_SEC)
      continue;
    auto &impact = impacts[pair];
    if (!impact || contact.closing_speed_meters_per_sec > impact->closing_speed_meters_per_sec)
      impact = &contact;
  }
  for (const auto &[pair, impact] : impacts) {
    impact->first_impact = true;
    timing_.terrain_episodes.at(pair).impact_observed = true;
  }
  return observation;
}

} // namespace flop::physics
