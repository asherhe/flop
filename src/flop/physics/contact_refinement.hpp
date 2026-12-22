#pragma once

#include <box2d/box2d.h>
#include <map>
#include <span>
#include <utility>
#include <vector>

#include "flop/physics/physics_neighborhood.hpp"

namespace flop::physics {

struct ContactShape {
  b2Polygon polygon;
  b2ShapeProxy proxy;
  float radius_meters;
  std::optional<b2ChainSegment> chain;
  std::optional<world::TerrainSegmentId> terrain;
  b2ShapeId id{};
};

struct ContactBody {
  b2BodyId body;
  world::CraftId craft;
  world::CollisionRepresentation representation;
  std::span<const ContactShape> shapes;
  b2Vec2 acceleration;
  float angular_acceleration;
  bool terrain{};
};

class ContactRefinement {
public:
  static constexpr int MAX_WORLD_STEPS = 512;

  void begin(std::span<const ContactBody> bodies);
  double plan(
      std::span<const ContactBody> bodies,
      double remaining,
      int substeps,
      int steps_left,
      world::ContactRefinementStats &stats
  );
  NeighborhoodContactSample observe(
      std::span<const ContactBody> bodies,
      double start_ut,
      double end_ut,
      double duration,
      world::ContactRefinementStats &stats
  );
  void inherit(ContactTiming source);
  void remove(world::CraftId id);
  [[nodiscard]] const ContactTiming &timing() const { return timing_; }

private:
  struct SweptShape {
    std::size_t body;
    const ContactShape *shape;
    b2Vec2 local_center;
    b2AABB bounds;
  };

  struct Motion {
    b2Vec2 center;
    b2Vec2 velocity;
    b2Rot rotation;
    float spin;
  };

  std::vector<Motion> motion_;
  std::vector<SweptShape> shapes_;
  std::vector<b2ContactData> contacts_;
  std::map<std::uint64_t, std::size_t> body_index_;
  ContactTiming timing_;
};

} // namespace flop::physics
