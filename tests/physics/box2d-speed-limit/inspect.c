#include "body.h"
#include "physics_world.h"

int probe_capped(b2WorldId id, b2BodyId body) {
  return (b2GetBodyFullId(b2GetWorldFromId(id), body)->flags & b2_isSpeedCapped) != 0;
}

int probe_pairs(b2WorldId id) {
  return (int)b2GetWorldFromId(id)->broadPhase.pairSet.count;
}

b2AABB probe_fat_bounds(b2WorldId id, b2ShapeId shape) {
  return b2GetWorldFromId(id)->fatAABBs.data[shape.index1 - 1];
}

int probe_bodies(b2WorldId id, b2BodyId* ids, int capacity) {
  b2World* world = b2GetWorldFromId(id);
  int count = 0;
  for (int i = 0; i < world->bodies.count && count < capacity; ++i) {
    b2Body* body = world->bodies.data + i;
    if (body->id == i) {
      ids[count++] = (b2BodyId){i + 1, id.index1 - 1, body->generation};
    }
  }
  return count;
}
