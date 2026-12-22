#pragma once

#include <cstdint>
#include <optional>

#include "flop/craft/ids.hpp"
#include "flop/world/body_id.hpp"
#include "flop/world/coord_frame.hpp"
#include "flop/world/craft_id.hpp"

namespace flop::world {

enum class CollisionEpisodeId : std::uint64_t {};
enum class ContactPhase { first_impact, continued };
enum class CollisionRepresentation { detailed, compound, rails };
enum class CollisionResponse { ordinary, instant };

struct CollisionPart {
  CraftId craft;
  craft::PartId part;
};

// A normal points from first to second. Tangent is its clockwise perpendicular.
// Signed motion is second minus first; positive normal impulse acts on second.
struct PartCollision {
  CollisionEpisodeId episode{};
  double ut_sec{};
  CollisionPart first{};
  CollisionPart second{};
  CoordFrameSnapshot frame{};
  Vec2d point_meters;
  Vec2d normal;
  double incoming_normal_m_per_s{};
  double incoming_tangential_m_per_s{};
  double normal_impulse_newton_sec{};
  // Totals across the entire solve. Box2D exposes only a retained friction
  // accumulator and no integrated contact moment through its public API.
  std::optional<double> tangential_impulse_newton_sec;
  std::optional<double> first_angular_impulse_kg_m2_per_s;
  std::optional<double> second_angular_impulse_kg_m2_per_s;
  double severity_joules{};
  ContactPhase contact_phase{ContactPhase::continued};
  CollisionRepresentation first_representation{CollisionRepresentation::detailed};
  CollisionRepresentation second_representation{CollisionRepresentation::detailed};
  CollisionResponse response{CollisionResponse::ordinary};
  bool approximate_frame{};
};

struct ContactRefinementStats {
  int inconclusive_casts{};
  int invalid_motion_queries{};
  int unresolved_advances{};
  int budget_enlargements{};
  double maximum_enlargement{1};
  int unidentified_terrain_contacts{};
};

struct ContactRefinementDiagnostic {
  CraftId craft_id;
  double ut_sec;
  ContactRefinementStats stats;
  std::optional<BodyId> terrain_body{};
};

// A rapid pass that could not be resolved safely. Trajectories are left
// intact and the limitation is recorded instead of silently tunneling,
// clipping, or deleting the impact.
enum class InstantDiagnosticReason {
  velocity_cap,
  unreachable_separation,
  inconclusive_localization,
  world_capacity,
};

struct InstantCollisionDiagnostic {
  CraftId first;
  CraftId second;
  double ut_sec;
  InstantDiagnosticReason reason;
  double relative_speed_m_per_s{};
  bool authority_split_blocked{};
};

// An input could not be sampled before the scan could classify the pass.
// A missing peer identifies a craft sample failure, rather than a pair forecast failure.
struct InstantScanDiagnostic {
  CraftId craft;
  std::optional<CraftId> peer;
  double ut_sec;
};

} // namespace flop::world
