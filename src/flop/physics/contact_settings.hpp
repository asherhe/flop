#pragma once

namespace flop::physics {

// provisional until tested across representative terrain, gravity, and craft shapes
inline constexpr float TERRAIN_FRICTION = 0.8f;
inline constexpr float TERRAIN_RESTITUTION = 0.05f;
inline constexpr float PART_FRICTION = 0.6f;
inline constexpr float PART_RESTITUTION = 0.1f;

} // namespace flop::physics
