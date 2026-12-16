#include <box2d/box2d.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#ifdef FLOP_PROBE_NEIGHBORHOOD
#include "flop/craft/craft.hpp"
#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/universe.hpp"
#include "support/orbital_scene.hpp"
#endif

extern "C" int flopCollisionFlags(b2WorldId world, b2BodyId body);

#ifdef FLOP_PROBE_NEIGHBORHOOD
namespace {
struct NeighborhoodCapture {
  b2WorldId world = b2_nullWorldId;
  std::vector<b2BodyId> bodies;
  std::vector<b2JointId> welds;
};
NeighborhoodCapture *neighborhood_capture = nullptr;
}

extern "C" b2WorldId __real_b2CreateWorld(const b2WorldDef *def);
extern "C" b2BodyId __real_b2CreateBody(b2WorldId world, const b2BodyDef *def);
extern "C" b2JointId __real_b2CreateWeldJoint(b2WorldId world, const b2WeldJointDef *def);

extern "C" b2WorldId __wrap_b2CreateWorld(const b2WorldDef *def) {
  const auto id = __real_b2CreateWorld(def);
  if (neighborhood_capture) neighborhood_capture->world = id;
  return id;
}

extern "C" b2BodyId __wrap_b2CreateBody(b2WorldId world, const b2BodyDef *def) {
  const auto id = __real_b2CreateBody(world, def);
  if (neighborhood_capture) neighborhood_capture->bodies.push_back(id);
  return id;
}

extern "C" b2JointId __wrap_b2CreateWeldJoint(b2WorldId world, const b2WeldJointDef *def) {
  const auto id = __real_b2CreateWeldJoint(world, def);
  if (neighborhood_capture) neighborhood_capture->welds.push_back(id);
  return id;
}
#endif

namespace {

constexpr float absent = -1.0f;
constexpr float impulse_floor = 0.001f;
constexpr float pi = 3.14159265358979323846f;
constexpr int solver_substeps = 4;
constexpr std::array speeds{5, 10, 30, 50, 100, 120, 180, 240, 300, 400, 500, 800, 1000};
constexpr std::array warps{1, 5, 10, 20};
constexpr std::array phases{0.2f, 0.5f, 0.8f};
constexpr std::array geometries{"head", "thin", "grazing", "edge", "corner", "miss", "thin-grazing"};
constexpr std::array frames{"target", "midpoint", "striker", "boost400", "boost1500"};
constexpr std::array representations{"single", "compound", "welded"};
constexpr std::array rotations{"none", "moderate", "long"};
constexpr std::array policies{"A", "B", "C", "C-reversed", "D", "E2", "E4", "E8", "E16", "E32", "E64", "F"};
constexpr std::array split_counts{1, 1, 1, 1, 1, 2, 4, 8, 16, 32, 64, 1};

enum Geometry { head, thin, grazing, edge, corner, miss, thin_grazing };
enum Frame { target, midpoint, striker, boosted, high_boost };
enum Representation { single, compound, welded };
enum Rotation { none, moderate, long_assembly };
enum Policy { defaults, all_bullets, outer_bullets, center_bullet, fastest, e2, e4, e8, e16, e32, e64, cast };

struct Scenario {
  int speed{}, warp{};
  float phase{};
  int geometry{}, frame{}, representation{}, rotation{}, ratio{}, participants{};
  float cap = 4000.0f;

  float interval() const { return warp / (60.0f * std::min(warp, 8)); }
  float drift() const {
    switch (frame) {
      case midpoint: return -0.5f * speed;
      case striker: return -static_cast<float>(speed);
      case boosted: return 400.0f;
      case high_boost: return 1500.0f;
      default: return 0.0f;
    }
  }
};

struct Rectangle {
  b2Vec2 center;
  b2Rot angle;
  b2Vec2 half;
};

struct Craft {
  int index;
  b2Vec2 center, velocity;
  float angle, spin, mass;
};

struct Shape {
  b2BodyId body;
  b2ShapeId id;
  Craft craft;
  b2Vec2 offset, half;
  b2ShapeProxy proxy;
  float radius;
};

struct Part {
  b2BodyId id;
  int craft;
};

struct Pair {
  std::size_t a, b;
  int encounter;
};

struct Scene {
  b2WorldId world;
  std::vector<Part> parts;
  std::vector<Shape> shapes;
  std::vector<b2JointId> welds;
  std::vector<Pair> pairs;
  std::function<void(float)> neighborhood_step;

  explicit Scene(float cap) {
    auto def = b2DefaultWorldDef();
    def.gravity = {};
    def.enableSleep = false;
    def.maximumLinearSpeed = cap;
    world = b2CreateWorld(&def);
  }
  Scene(b2WorldId id, std::function<void(float)> step) : world(id), neighborhood_step(std::move(step)) {}
  ~Scene() {
    if (!neighborhood_step) b2DestroyWorld(world);
  }
  void step(float dt) const {
    if (neighborhood_step) neighborhood_step(dt);
    else b2World_Step(world, dt, solver_substeps);
  }
  Scene(const Scene &) = delete;
  Scene &operator=(const Scene &) = delete;
};

float horizontal_offset(int geometry) {
  if (geometry == thin || geometry == thin_grazing) return 0.15f;
  return geometry == corner ? 1.0f + std::sqrt(2.0f) : 2.0f;
}

float vertical_offset(int geometry) {
  switch (geometry) {
    case grazing:
    case thin_grazing: return 1.99f;
    case edge: return 1.4f;
    case corner: return 1.5f;
    case miss: return 2.25f;
    default: return 0.0f;
  }
}

std::vector<Craft> crafts(const Scenario &s, b2Vec2 origin, int first_index) {
  const float gap = horizontal_offset(s.geometry) + s.speed * s.interval() * s.phase;
  const float height = vertical_offset(s.geometry);
  const b2Vec2 anchor = s.frame == striker ? b2Vec2{-gap, height}
                       : s.frame == midpoint ? b2Vec2{-gap / 2, height / 2}
                                             : b2Vec2{};
  const auto base = b2Sub(origin, anchor);
  const float spin = s.rotation == none ? 0.0f : 4.0f;
  std::vector<Craft> result{
      {first_index, b2Add(base, {-gap, height}), {s.drift() + s.speed, 0.0f},
       (s.geometry == corner ? pi / 4.0f : 0.0f) - spin * s.interval() * s.phase,
       spin, static_cast<float>(s.ratio)},
      {first_index + 1, base, {s.drift(), 0.0f}, 0.0f, 0.0f, 1.0f},
  };
  if (s.participants == 3)
    result.push_back({first_index + 2, b2Add(base, {gap, -height}), {s.drift() - s.speed, 0.0f},
                      0.0f, 0.0f, static_cast<float>(s.ratio)});
  return result;
}

void add_encounter(Scene &scene, const Scenario &s, int policy, b2Vec2 origin, int first_index) {
  const auto encounter = crafts(s, origin, first_index);
  const auto fastest_craft = std::max_element(encounter.begin(), encounter.end(), [](const Craft &a, const Craft &b) {
    return b2LengthSquared(a.velocity) < b2LengthSquared(b.velocity);
  });
  const auto shape_start = scene.shapes.size();

  for (const auto &craft : encounter) {
    const int member = craft.index - first_index;
    const bool is_bullet = policy == all_bullets ||
                           (policy == outer_bullets && member != 1) ||
                           (policy == center_bullet && member == 1) ||
                           (policy == fastest && craft.index == fastest_craft->index);
    const int count = s.representation == single || member == 1 ? 1 : s.rotation == long_assembly ? 10 : 3;
    const bool is_thin = s.geometry == thin || s.geometry == thin_grazing;
    const b2Vec2 half{is_thin ? 0.075f : 1.0f, 1.0f};
    const auto rotation = b2MakeRot(craft.angle);
    b2BodyId previous = b2_nullBodyId;
    b2BodyId body = b2_nullBodyId;
    for (int i = 0; i < count; ++i) {
      const b2Vec2 offset{0.0f, (i - (count - 1) / 2.0f) * 2.2f};
      const bool separate_body = s.representation == welded;
      if (i == 0 || separate_body) {
        const b2Vec2 arm = separate_body ? b2RotateVector(rotation, offset) : b2Vec2{};
        auto def = b2DefaultBodyDef();
        def.type = b2_dynamicBody;
        def.position = b2Add(craft.center, arm);
        def.rotation = rotation;
        def.linearVelocity = b2Add(craft.velocity, b2CrossSV(craft.spin, arm));
        def.angularVelocity = craft.spin;
        def.isBullet = is_bullet;
        body = b2CreateBody(scene.world, &def);
        scene.parts.push_back({body, craft.index});
      }

      const auto local = separate_body ? b2Vec2{} : offset;
      const auto polygon = b2MakeOffsetBox(half.x, half.y, local, b2Rot_identity);
      auto def = b2DefaultShapeDef();
      def.density = craft.mass / (4 * half.x * half.y * count);
      def.filter.groupIndex = -(craft.index + 1);
      const auto shape = b2CreatePolygonShape(body, &def, &polygon);
      scene.shapes.push_back({body, shape, craft, offset, half,
                              b2MakeProxy(polygon.vertices, polygon.count, polygon.radius),
                              b2Length(local) + b2Length(half)});
      if (separate_body && B2_IS_NON_NULL(previous)) {
        auto weld = b2DefaultWeldJointDef();
        weld.base.bodyIdA = previous;
        weld.base.bodyIdB = body;
        weld.base.localFrameA = {{0, 1.1f}, b2Rot_identity};
        weld.base.localFrameB = {{0, -1.1f}, b2Rot_identity};
        weld.linearHertz = 8;
        weld.angularHertz = 6;
        weld.linearDampingRatio = 1;
        weld.angularDampingRatio = 1;
        scene.welds.push_back(b2CreateWeldJoint(scene.world, &weld));
      }
      previous = body;
    }
  }

  for (std::size_t i = shape_start; i < scene.shapes.size(); ++i) {
    for (std::size_t j = i + 1; j < scene.shapes.size(); ++j) {
      const int a = scene.shapes[i].craft.index;
      const int b = scene.shapes[j].craft.index;
      if (a != b) scene.pairs.push_back({i, j, b - first_index == 1 ? 0 : a - first_index == 1 ? 1 : 2});
    }
  }
}

// Free-flight geometric reference. Rectangles are independent of contact generation and the CCD routine.
Rectangle free_rectangle(const Shape &shape, float t) {
  const auto angle = b2MakeRot(shape.craft.angle + shape.craft.spin * t);
  const auto offset = b2RotateVector(angle, shape.offset);
  return {b2MulAdd(b2Add(shape.craft.center, offset), t, shape.craft.velocity), angle, shape.half};
}

std::array<b2Vec2, 2> axes(b2Rot angle) {
  return {{{angle.c, angle.s}, {-angle.s, angle.c}}};
}

float extent(const Rectangle &rect, b2Vec2 axis) {
  const auto basis = axes(rect.angle);
  return rect.half.x * std::abs(b2Dot(axis, basis[0])) + rect.half.y * std::abs(b2Dot(axis, basis[1]));
}

std::array<b2Vec2, 4> separating_axes(const Rectangle &a, const Rectangle &b) {
  const auto x = axes(a.angle);
  const auto y = axes(b.angle);
  return {x[0], x[1], y[0], y[1]};
}

float separation(const Rectangle &a, const Rectangle &b) {
  float gap = -std::numeric_limits<float>::infinity();
  for (auto axis : separating_axes(a, b))
    gap = std::max(gap, std::abs(b2Dot(b2Sub(b.center, a.center), axis)) - extent(a, axis) - extent(b, axis));
  return gap;
}

float free_impact(const Shape &a, const Shape &b, float horizon) {
  const auto relative = b2Sub(b.craft.velocity, a.craft.velocity);
  const auto start_a = free_rectangle(a, 0);
  const auto start_b = free_rectangle(b, 0);
  if (a.craft.spin == 0 && b.craft.spin == 0) {
    float entry = 0, exit = horizon;
    for (auto axis : separating_axes(start_a, start_b)) {
      const float half = extent(start_a, axis) + extent(start_b, axis);
      const float offset = b2Dot(b2Sub(start_b.center, start_a.center), axis);
      const float velocity = b2Dot(relative, axis);
      if (std::abs(velocity) < 1e-6f) {
        if (std::abs(offset) >= half) return absent;
        continue;
      }
      const float x = (-half - offset) / velocity;
      const float y = (half - offset) / velocity;
      entry = std::max(entry, std::min(x, y));
      exit = std::min(exit, std::max(x, y));
    }
    return entry < exit ? entry : absent;
  }

  const float rate = b2Length(relative) +
                     std::abs(a.craft.spin) * (b2Length(a.offset) + b2Length(a.half)) +
                     std::abs(b.craft.spin) * (b2Length(b.offset) + b2Length(b.half));
  const int samples = std::max(1, static_cast<int>(std::ceil(horizon * rate / 0.025f)));
  if (separation(start_a, start_b) < 0) return 0;
  for (int i = 1; i <= samples; ++i) {
    float right = horizon * i / samples;
    if (separation(free_rectangle(a, right), free_rectangle(b, right)) >= 0) continue;
    float left = horizon * (i - 1) / samples;
    for (int iteration = 0; iteration < 14; ++iteration) {
      const float middle = (left + right) / 2;
      if (separation(free_rectangle(a, middle), free_rectangle(b, middle)) < 0) right = middle;
      else left = middle;
    }
    return right;
  }
  return absent;
}

struct Motion {
  b2Sweep sweep;
  b2Vec2 velocity;
  float spin;
};

Motion motion(b2BodyId id, float dt) {
  const auto center = b2Body_GetLocalCenter(id);
  const auto world = b2Body_GetWorldCenter(id);
  const auto angle = b2Body_GetRotation(id);
  const auto velocity = b2Body_GetLinearVelocity(id);
  const auto spin = b2Body_GetAngularVelocity(id);
  return {{center, world, b2MulAdd(world, dt, velocity), angle, b2MulRot(angle, b2MakeRot(spin * dt))},
          velocity, spin};
}

struct CastStats {
  int steps{}, queries{}, hits{}, exhausted{};
  bool operator==(const CastStats &) const = default;
};

struct Split {
  float step, contact_step{};
};

struct SweptBounds {
  std::size_t index;
  b2Vec2 lower, upper;
};

std::vector<Pair> swept_pairs(const Scene &scene, const std::vector<Motion> &motions) {
  std::vector<SweptBounds> bounds;
  bounds.reserve(scene.shapes.size());
  for (std::size_t i = 0; i < scene.shapes.size(); ++i) {
    const auto &sweep = motions[i].sweep;
    const float extent = scene.shapes[i].radius + 0.021f;
    const b2Vec2 margin{extent, extent};
    bounds.push_back({i, b2Sub(b2Min(sweep.c1, sweep.c2), margin), b2Add(b2Max(sweep.c1, sweep.c2), margin)});
  }
  std::vector<Pair> candidates;
  if (bounds.empty()) return candidates;
  auto lower = bounds.front().lower;
  auto upper = bounds.front().upper;
  for (const auto &bound : bounds) {
    lower = b2Min(lower, bound.lower);
    upper = b2Max(upper, bound.upper);
  }
  const auto span = b2Sub(upper, lower);
  const auto axis = [y = span.y >= span.x](b2Vec2 point) { return y ? point.y : point.x; };
  std::sort(bounds.begin(), bounds.end(), [&](const SweptBounds &a, const SweptBounds &b) {
    return axis(a.lower) < axis(b.lower);
  });
  for (std::size_t i = 0; i < bounds.size(); ++i) {
    const auto &a = bounds[i];
    for (std::size_t j = i + 1; j < bounds.size(); ++j) {
      const auto &b = bounds[j];
      if (axis(b.lower) > axis(a.upper)) break;
      if (a.upper.x < b.lower.x || b.upper.x < a.lower.x || a.upper.y < b.lower.y || b.upper.y < a.lower.y)
        continue;
      if (scene.shapes[a.index].craft.index == scene.shapes[b.index].craft.index) continue;
      candidates.push_back({std::min(a.index, b.index), std::max(a.index, b.index), 0});
    }
  }
  // Preserve the order used by the brute-force probe for equal-fraction candidates.
  std::sort(candidates.begin(), candidates.end(), [](const Pair &a, const Pair &b) {
    return a.a == b.a ? a.b < b.b : a.a < b.a;
  });
  return candidates;
}

Split cast_split(const Scene &scene, float remaining, CastStats &stats, bool indexed) {
  std::vector<Motion> motions;
  std::vector<Pair> candidates;
  if (indexed) {
    motions.reserve(scene.shapes.size());
    for (const auto &shape : scene.shapes) motions.push_back(motion(shape.body, remaining));
    candidates = swept_pairs(scene, motions);
  }
  Split result{remaining};
  for (const auto &pair : indexed ? candidates : scene.pairs) {
    const auto &a = scene.shapes[pair.a];
    const auto &b = scene.shapes[pair.b];
    auto ma = indexed ? motions[pair.a] : motion(a.body, remaining);
    auto mb = indexed ? motions[pair.b] : motion(b.body, remaining);
    const auto relative = b2Sub(mb.velocity, ma.velocity);
    const auto start = b2Sub(mb.sweep.c1, ma.sweep.c1);
    const auto finish = b2MulAdd(start, remaining, relative);
    const float radius = a.radius + b.radius + 0.04f;
    if (std::min(start.x, finish.x) > radius || std::max(start.x, finish.x) < -radius ||
        std::min(start.y, finish.y) > radius || std::max(start.y, finish.y) < -radius)
      continue;

    const float rate = b2Length(relative) + std::abs(ma.spin) * a.radius + std::abs(mb.spin) * b.radius;
    if (rate * remaining < 0.025f) continue;
    float fraction;
    ++stats.queries;
    if (ma.spin == 0 && mb.spin == 0) {
      const auto xf_a = b2GetSweepTransform(&ma.sweep, 0);
      const auto xf_b = b2GetSweepTransform(&mb.sweep, 0);
      const b2ShapeCastPairInput query{a.proxy, b.proxy, b2InvMulTransforms(xf_a, xf_b),
                                      b2InvRotateVector(xf_a.q, b2MulSV(remaining, relative)), 1, false};
      const auto hit = b2CastShape(&query);
      if (!hit.hit) continue;
      fraction = hit.fraction;
    } else {
      // Remove common drift and origin before the pair TOI query.
      ma.sweep.c1 = {};
      ma.sweep.c2 = {};
      mb.sweep.c1 = start;
      mb.sweep.c2 = finish;
      const b2TOIInput query{a.proxy, b.proxy, ma.sweep, mb.sweep, 1};
      const auto hit = b2ComputeTimeOfImpact(&query);
      if (hit.state != b2_toiStateHit) continue;
      fraction = hit.fraction;
    }
    // The previous localized advance already hands initial overlap to Box2D's discrete solver.
    if (fraction <= 0) continue;
    ++stats.hits;
    const float to_contact = remaining * fraction + 0.01f / rate;
    if (to_contact < result.step) result = {to_contact, 0.05f / rate};
  }
  return result;
}

template <class Observe>
void advance(const Scene &scene, int policy, float dt, CastStats &stats, Observe observe, bool indexed = false,
             const std::function<void(float)> &step_world = {}) {
  const auto step = [&](float duration) {
    if (step_world) step_world(duration);
    else scene.step(duration);
    ++stats.steps;
    observe(duration);
  };
  if (policy != cast) {
    const int splits = split_counts[policy];
    for (int i = 0; i < splits; ++i) step(dt / splits);
    return;
  }

  float remaining = dt;
  float contact_step = 0;
  for (int i = 0; remaining > 1e-7f && i < 16; ++i) {
    const auto split = cast_split(scene, remaining, stats, indexed);
    const float duration = contact_step > 0 ? std::min(split.step, contact_step) : split.step;
    step(duration);
    remaining -= duration;
    contact_step = duration == split.step ? split.contact_step : 0.0f;
  }
  if (remaining > 1e-7f) {
    ++stats.exhausted;
    step(remaining);
  }
}

struct Encounter {
  float oracle = absent;
  float first_impulse = absent;
  int impulse_interval = -1;
  float impulse{}, penetration{};
  bool operator==(const Encounter &) const = default;
};

struct Result {
  std::array<Encounter, 3> encounters;
  int first_toi = -1, toi_steps{}, capped_steps{}, nonfinite_samples{};
  float max_weld_stretch{}, peak_energy_gain{}, final_momentum_error{}, target_delta{}, target_spin_delta{};
  float head_impulse_ratio = absent, head_final_closing_ratio = absent;
  CastStats stats;
  bool operator==(const Result &) const = default;
};

struct Totals {
  b2Vec2 momentum = {};
  float energy{};
};

Totals totals(const Scene &scene, b2Vec2 reference_velocity) {
  Totals result;
  for (const auto &part : scene.parts) {
    const float mass = b2Body_GetMass(part.id);
    const float spin = b2Body_GetAngularVelocity(part.id);
    const auto velocity = b2Sub(b2Body_GetLinearVelocity(part.id), reference_velocity);
    result.momentum = b2MulAdd(result.momentum, mass, velocity);
    result.energy += 0.5f * (mass * b2LengthSquared(velocity) + b2Body_GetRotationalInertia(part.id) * spin * spin);
  }
  return result;
}

Result measure(Scene &scene, const Scenario &s, int policy, const std::array<Encounter, 3> &oracle,
               bool indexed = false) {
  Result result;
  result.encounters = oracle;
  const auto target_body = std::find_if(scene.parts.begin(), scene.parts.end(), [](const Part &part) {
    return part.craft == 1;
  })->id;
  const auto target_velocity = b2Body_GetLinearVelocity(target_body);
  const float expected_impulse = s.speed * static_cast<float>(s.ratio) / (s.ratio + 1);
  const b2Vec2 com_velocity{s.drift() + (s.participants == 2 ? expected_impulse : 0), 0};
  const auto base = totals(scene, com_velocity);
  const float dt = s.interval();
  for (int outer = 0; outer < 6; ++outer) {
    float time = outer * dt;
    advance(scene, policy, dt, result.stats, [&](float duration) {
      for (const auto &part : scene.parts) {
        const int flags = flopCollisionFlags(scene.world, part.id);
        if (flags & 1) {
          if (result.first_toi < 0) result.first_toi = outer;
          ++result.toi_steps;
        }
        if (flags & 2) ++result.capped_steps;
        const auto pos = b2Body_GetPosition(part.id);
        const auto vel = b2Body_GetLinearVelocity(part.id);
        if (!std::isfinite(pos.x + pos.y + vel.x + vel.y + b2Body_GetAngularVelocity(part.id)))
          ++result.nonfinite_samples;
      }
      for (const auto joint : scene.welds) {
        const auto a = b2Body_GetWorldPoint(b2Joint_GetBodyA(joint), b2Joint_GetLocalFrameA(joint).p);
        const auto b = b2Body_GetWorldPoint(b2Joint_GetBodyB(joint), b2Joint_GetLocalFrameB(joint).p);
        result.max_weld_stretch = std::max(result.max_weld_stretch, b2Length(b2Sub(a, b)));
      }
      for (const auto &shape : scene.shapes) {
        std::array<b2ContactData, 64> contacts;
        const int count = b2Shape_GetContactData(shape.id, contacts.data(), static_cast<int>(contacts.size()));
        for (int c = 0; c < count; ++c) {
          const auto &contact = contacts[c];
          if (!B2_ID_EQUALS(contact.shapeIdA, shape.id)) continue;
          const auto other = std::find_if(scene.shapes.begin(), scene.shapes.end(), [&](const Shape &candidate) {
            return B2_ID_EQUALS(candidate.id, contact.shapeIdB);
          });
          if (other == scene.shapes.end() || other->craft.index == shape.craft.index) continue;
          const int lo = std::min(other->craft.index, shape.craft.index);
          const int hi = std::max(other->craft.index, shape.craft.index);
          auto &encounter = result.encounters[hi == 1 ? 0 : lo == 1 ? 1 : 2];
          for (int p = 0; p < contact.manifold.pointCount; ++p) {
            const auto &point = contact.manifold.points[p];
            if (point.totalNormalImpulse > impulse_floor) {
              encounter.impulse += point.totalNormalImpulse;
              if (encounter.first_impulse < 0) {
                encounter.first_impulse = time;
                encounter.impulse_interval = outer;
              }
            }
            encounter.penetration = std::max(encounter.penetration, -point.separation);
          }
        }
      }
      result.peak_energy_gain = std::max(result.peak_energy_gain, totals(scene, com_velocity).energy - base.energy);
      const auto delta = b2Sub(b2Body_GetLinearVelocity(target_body), target_velocity);
      result.target_delta = std::max(result.target_delta, b2Length(delta));
      result.target_spin_delta = std::max(result.target_spin_delta, std::abs(b2Body_GetAngularVelocity(target_body)));
      time += duration;
    }, indexed);
  }
  result.final_momentum_error = b2Length(b2Sub(totals(scene, com_velocity).momentum, base.momentum));
  if (s.geometry == head && s.rotation == none && s.representation == single && s.participants == 2) {
    const auto a = b2Body_GetLinearVelocity(scene.parts.front().id);
    const auto b = b2Body_GetLinearVelocity(target_body);
    result.head_impulse_ratio = (b.x - target_velocity.x) / expected_impulse;
    result.head_final_closing_ratio = (a.x - b.x) / s.speed;
  }
  return result;
}

void emit(const char *suite, const Scenario &s) {
  std::array<Encounter, 3> oracle;
  {
    Scene scene(s.cap);
    add_encounter(scene, s, defaults, {}, 0);
    for (const auto &pair : scene.pairs) {
      if (pair.encounter == 2) continue;  // Free flight through the center craft is not a third expected impact.
      const float t = free_impact(scene.shapes[pair.a], scene.shapes[pair.b], 2 * s.interval());
      auto &expected = oracle[pair.encounter].oracle;
      if (t >= 0 && (expected < 0 || t < expected)) expected = t;
    }
  }
  for (int policy = defaults; policy <= cast; ++policy) {
    Scene scene(s.cap);
    add_encounter(scene, s, policy, {}, 0);
    const auto r = measure(scene, s, policy, oracle);
    std::printf("%s,%s,%d,%d,%.3f,%s,%s,%s,%s,%d,%d,%.0f,%.9g,%.9g,",
                suite, policies[policy], s.speed, s.warp, s.phase, geometries[s.geometry], frames[s.frame],
                representations[s.representation], rotations[s.rotation], s.ratio, s.participants, s.cap,
                s.interval(), s.speed * s.interval());
    for (const auto &e : r.encounters)
      std::printf("%.9g,%.9g,%d,%.9g,%.9g,", e.oracle, e.first_impulse, e.impulse_interval, e.impulse, e.penetration);
    std::printf("%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%d\n",
                r.first_toi, r.toi_steps, r.capped_steps, r.nonfinite_samples, r.max_weld_stretch, r.peak_energy_gain,
                r.final_momentum_error, r.target_delta, r.target_spin_delta, r.head_impulse_ratio,
                r.head_final_closing_ratio, r.stats.steps, r.stats.queries, r.stats.hits, r.stats.exhausted);
  }
}

void csv_header() {
  std::puts("suite,policy,speed,warp,phase,geometry,frame,representation,rotation,ratio,participants,cap,"
            "dt,relative_travel,oracle01,first_impulse01,outer01,impulse01,penetration01,"
            "oracle12,first_impulse12,outer12,impulse12,penetration12,"
            "oracle02,first_impulse02,outer02,impulse02,penetration02,"
            "first_toi_outer,toi_body_steps,capped_body_steps,nonfinite_samples,weld_stretch,peak_energy_gain,"
            "final_momentum_error,target_delta,target_spin_delta,head_impulse_ratio,head_final_closing_ratio,"
            "steps,cast_queries,cast_hits,cast_exhausted");
}

void spot_checks() {
  csv_header();
  for (const int frame : {target, midpoint, striker, boosted})
    emit("translation", {300, 1, 0.5f, head, frame, single, none, 1, 2});
  emit("translation", {5, 10, 0.2f, head, boosted, single, none, 1, 2});
  emit("translation", {1000, 20, 0.8f, thin, target, single, none, 100, 2});
  emit("triple", {300, 20, 0.5f, head, target, single, none, 1, 3});
  emit("assembly", {300, 20, 0.5f, edge, midpoint, welded, long_assembly, 1, 2});
}

void warm_rebase() {
  std::puts("policy,rebase,relative_x,relative_vx,first_toi_outer,first_impulse_outer,impulse");
  const Scenario impact{300, 1, 0.5f, head, target, single, none, 1, 2};
  auto warm = impact;
  warm.phase += 2;
  for (const int policy : {defaults, all_bullets, outer_bullets, center_bullet, fastest, cast}) {
    for (const bool rebase : {false, true}) {
      Scene scene(impact.cap);
      add_encounter(scene, warm, policy, {}, 0);
      const auto a = scene.parts[0].id;
      const auto b = scene.parts[1].id;
      for (int i = 0; i < 2; ++i) b2World_Step(scene.world, impact.interval(), solver_substeps);
      if (rebase) {
        const auto origin = b2Body_GetPosition(a);
        const auto drift = b2Body_GetLinearVelocity(a);
        for (const auto &part : scene.parts) {
          const auto id = part.id;
          b2Body_SetTransform(id, b2Sub(b2Body_GetPosition(id), origin), b2Body_GetRotation(id));
          b2Body_SetLinearVelocity(id, b2Sub(b2Body_GetLinearVelocity(id), drift));
        }
        if (policy == fastest) {
          b2Body_SetBullet(a, false);
          b2Body_SetBullet(b, true);
        }
      }
      const auto gap = b2Sub(b2Body_GetPosition(b), b2Body_GetPosition(a));
      const auto velocity = b2Sub(b2Body_GetLinearVelocity(a), b2Body_GetLinearVelocity(b));
      const std::array<Encounter, 3> unused_oracle;
      const auto result = measure(scene, impact, policy, unused_oracle, true);
      const auto &pair = result.encounters[0];
      std::printf("%s,%d,%.9g,%.9g,%d,%d,%.9g\n", policies[policy], rebase, gap.x, velocity.x,
                  result.first_toi, pair.impulse_interval, pair.impulse);
    }
  }
}

template <class Emit>
void walk_scenarios(Emit emit) {
  for (const int speed : speeds)
    for (const int warp : warps)
      for (const float phase : phases)
        for (int geometry = head; geometry <= miss; ++geometry)
          for (int frame = target; frame <= boosted; ++frame)
            for (const int ratio : {1, 10, 100})
              emit("translation", {speed, warp, phase, geometry, frame, single, none, ratio, 2});

  for (const int speed : {10, 50, 120, 300, 500, 1000})
    for (const int warp : warps)
      for (const float phase : phases)
        for (const int geometry : {head, thin, edge})
          for (const int frame : {target, midpoint, striker, boosted})
            for (const int representation : {single, compound, welded})
              for (int rotation = none; rotation <= (representation == single ? moderate : long_assembly); ++rotation)
                emit("assembly", {speed, warp, phase, geometry, frame, representation, rotation, 1, 2});

  for (const int speed : speeds)
    for (const int warp : warps)
      for (const float phase : phases)
        for (const int geometry : {head, thin})
          for (const int frame : {target, midpoint, striker, boosted})
            for (const int ratio : {1, 10, 100})
              emit("triple", {speed, warp, phase, geometry, frame, single, none, ratio, 3});

  for (const int speed : {300, 400, 500, 800, 1000})
    for (const int warp : {1, 20})
      for (const float phase : phases)
        for (const int geometry : {head, thin})
          for (int frame = target; frame <= boosted; ++frame)
            emit("production_cap", {speed, warp, phase, geometry, frame, single, none, 1, 2, 400});
}

void correctness() {
  csv_header();
  walk_scenarios(emit);
}

int verify_index() {
  int cases = 0, mismatches = 0;
  walk_scenarios([&](const char *suite, const Scenario &s) {
    Scene brute(s.cap);
    Scene indexed(s.cap);
    add_encounter(brute, s, cast, {}, 0);
    add_encounter(indexed, s, cast, {}, 0);
    const std::array<Encounter, 3> unused_oracle;
    ++cases;
    if (!(measure(brute, s, cast, unused_oracle) == measure(indexed, s, cast, unused_oracle, true))) {
      ++mismatches;
      if (mismatches <= 10)
        std::fprintf(stderr, "Index disagreement in %s at %d m/s, %dx, phase %.2f, %s, %s, %s, %s, %d:1\n",
                     suite, s.speed, s.warp, s.phase, geometries[s.geometry], frames[s.frame],
                     representations[s.representation], rotations[s.rotation], s.ratio);
    }
  });
  std::printf("Cast broad phase comparison: %d scenarios, %d disagreements\n", cases, mismatches);
  return mismatches != 0;
}

void performance(bool indexed) {
  std::puts("policy,bodies,warp,layout,repeat,microseconds,steps,cast_queries,cast_hits,cast_exhausted");
  using Clock = std::chrono::steady_clock;
  for (const int count : {2, 64, 256}) {
    for (const int warp : {1, 20}) {
      for (const bool crowded : {false, true}) {
        const Scenario s{300, warp, 0.5f, head, target, single, none, 1, 2};
        for (int repeat = -4; repeat < 64; ++repeat) {
          for (int j = 0; j <= cast; ++j) {
            const int policy = (j + repeat + 12) % 12;
            Scene scene(s.cap);
            for (int i = 0; i < count / 2; ++i)
              add_encounter(scene, s, policy, {crowded ? 0.0f : -25.0f * i, (crowded ? 3.0f : 25.0f) * i}, 2 * i);
            // Include cross-encounter candidates in the F cost. A 3 m or greater row spacing keeps
            // the axis-aligned 2 m fixtures separated for the entire timed step.
            if (policy == cast && !indexed) {
              for (std::size_t a = 0; a < scene.shapes.size(); ++a)
                for (std::size_t b = a + 1; b < scene.shapes.size(); ++b)
                  if (a / 2 != b / 2) scene.pairs.push_back({a, b, 0});
            }
            CastStats stats;
            const auto begin = Clock::now();
            advance(scene, policy, s.interval(), stats, [](float) {}, indexed);
            const auto duration = std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
            if (repeat >= 0)
              std::printf("%s,%d,%d,%s,%d,%.6f,%d,%d,%d,%d\n",
                          indexed && policy == cast ? "F-indexed" : policies[policy], count, warp,
                          crowded ? "crowded" : "sparse", repeat, duration, stats.steps, stats.queries,
                          stats.hits, stats.exhausted);
          }
        }
      }
    }
  }
}
#include "dynamic_collision_sustained.inc"
#ifdef FLOP_PROBE_NEIGHBORHOOD
#include "dynamic_collision_neighborhood.inc"
#endif
} // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::strcmp(argv[1], "timing") == 0) performance(false);
  else if (argc == 2 && std::strcmp(argv[1], "timing-indexed") == 0) performance(true);
  else if (argc == 2 && std::strcmp(argv[1], "verify-index") == 0) return verify_index();
  else if (argc == 2 && std::strcmp(argv[1], "rebase") == 0) warm_rebase();
  else if (argc == 2 && std::strcmp(argv[1], "spot") == 0) spot_checks();
  else if (argc == 2 && std::strcmp(argv[1], "sustained") == 0) sustained_matrix();
#ifdef FLOP_PROBE_NEIGHBORHOOD
  else if (argc == 2 && std::strcmp(argv[1], "sustained-live") == 0) sustained_live();
#endif
  else if (argc == 1) correctness();
  else {
    std::fputs("Usage: flop_dynamic_collision_probe [spot|rebase|timing|timing-indexed|verify-index|"
               "sustained|sustained-live]\n", stderr);
    return 2;
  }
}
