#pragma once

#include <compare>
#include <cstdint>
#include <memory>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "flop/math/vec2.hpp"
#include "flop/world/body_id.hpp"
#include "flop/world/part_collision.hpp"

namespace flop::world {

// changing the fixed profile definition changes terrain everywhere
namespace terrain_profile_definition {
inline constexpr int version = 2;
// noise_seed applies its stable FNV-style byte mixing to the authored body name.
inline constexpr std::uint64_t seed_basis = 14695981039346656037ULL;
inline constexpr int octaves = 3;
inline constexpr double base_amplitude_m = 16.0;
inline constexpr double fundamental_period_m = 48.0;
inline constexpr double gain = 0.5;
inline constexpr double lacunarity = 2.0;
inline constexpr double embedding_scale_per_m = 1.0 / fundamental_period_m;
inline constexpr double target_spacing_m = 2.0;
inline constexpr double maximum_elevation_m = base_amplitude_m * (1.0 + gain + gain * gain);
} // namespace terrain_profile_definition

// Indices are canonical around the body. A chunk includes one neighbor on each side.
struct TerrainChunk {
  std::int64_t first_segment;
  std::vector<double> elevations;
};

struct TerrainSegmentId {
  BodyId body;
  std::int64_t index;
  auto operator<=>(const TerrainSegmentId &) const = default;
};

// a simultaneous point in the body-fixed contact frame
struct TerrainContactPoint {
  std::int64_t segment;
  craft::PartId part;
  Vec2d point_body_fixed_m;
  Vec2d outward_normal_body_fixed;
  Vec2d incoming_body_fixed_m_per_s;
};

struct TerrainContact {
  TerrainSegmentId terrain;
  CollisionPart part;
  double ut_sec;
  CoordFrameSnapshot frame;
  Vec2d point_meters;
  Vec2d outward_normal;
  Vec2d incoming_m_per_s;
  double normal_impulse_newton_sec;
  bool continued;
  bool approximate_frame{};
  double closing_speed_meters_per_sec{};
  bool first_impact{};
  bool sustained_support{};
  double airborne_sec{};
  bool controlled_at_impact{};
  CollisionResponse response{CollisionResponse::ordinary};
  std::vector<TerrainContactPoint> simultaneous{};
};

struct TerrainBounds {
  double minimum_m;
  double maximum_m;
};

// An unwrapped counterclockwise interval; end may exceed one revolution.
struct TerrainInterval {
  double begin_rad;
  double end_rad;
};

class TerrainProfile {
public:
  static constexpr std::int64_t segments_per_chunk = 256;
  static constexpr double maximum_elevation_m = terrain_profile_definition::maximum_elevation_m;

  // Body name is the authored, stable identity, not its runtime BodyId.
  TerrainProfile(std::string_view body_name, double radius_m);

  [[nodiscard]] double radius_m() const noexcept { return radius_m_; }
  [[nodiscard]] double maximum_relief_m() const noexcept {
    return radius_m_ <= maximum_elevation_m ? radius_m_ / 4 : maximum_elevation_m;
  }
  [[nodiscard]] std::int64_t sample_count() const noexcept { return sample_count_; }
  [[nodiscard]] double spacing_m() const noexcept;
  [[nodiscard]] std::int64_t chunk_count() const noexcept;
  [[nodiscard]] double sample(std::int64_t index) const;
  [[nodiscard]] std::shared_ptr<const TerrainChunk> chunk(std::int64_t index);
  void evict(std::int64_t index);
  void evict();

  // The ground is the straight physical segment between curved, radial samples.
  [[nodiscard]] double elevation(double longitude_rad);
  [[nodiscard]] double elevation(double longitude_rad) const;
  [[nodiscard]] TerrainBounds bounds(TerrainInterval interval);

  // Capsule swept by a linearly moving body-relative center. The radius must include
  // craft rotation, acceleration uncertainty and any desired margin.
  [[nodiscard]] static TerrainInterval swept_coverage(Vec2d from, Vec2d to, double radius_m);

private:
  double radius_m_;
  std::int64_t sample_count_;
  std::uint64_t seed_;
  std::unordered_map<std::int64_t, std::shared_ptr<const TerrainChunk>> chunks_;
};

} // namespace flop::world
