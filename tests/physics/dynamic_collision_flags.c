#include "body.h"
#include "physics_world.h"

// The public contact API does not expose a rewind that produced no manifold.
int flopCollisionFlags(b2WorldId worldId, b2BodyId bodyId) {
  b2World *world = b2GetWorldFromId(worldId);
  b2Body *body = b2GetBodyFullId(world, bodyId);
  b2BodySim *sim = b2GetBodySim(world, body);
  return ((sim->flags & b2_hadTimeOfImpact) != 0) |
         (((body->flags & b2_isSpeedCapped) != 0) << 1);
}
