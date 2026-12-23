#pragma once

namespace flop::physics {

// provisional until tested across representative terrain, gravity, and craft shapes
inline constexpr float TERRAIN_FRICTION = 0.8f;
inline constexpr float TERRAIN_RESTITUTION = 0.05f;
inline constexpr float PART_FRICTION = 0.6f;
inline constexpr float PART_RESTITUTION = 0.1f;

inline constexpr double SUPPORT_QUIET_SEC = 0.25;
inline constexpr double SUPPORT_NORMAL_SPEED_METERS_PER_SEC = 0.5;

// provisional gates for retiring the solver after terrain support
inline constexpr double LANDED_QUIET_SEC = 0.75;
inline constexpr double LANDED_PART_SPEED_METERS_PER_SEC = 0.05;

inline constexpr double CONTACT_EPISODE_RELEASE_SEC = 0.02;

// provisional announcement cutoffs
inline constexpr double TOUCHDOWN_REFERENCE_HEIGHT_METERS = 50.0;
inline constexpr double TOUCHDOWN_SEQUENCE_GAP_SEC = 5.0;
inline constexpr double CRASH_SPEED_METERS_PER_SEC = 10.0;

} // namespace flop::physics
