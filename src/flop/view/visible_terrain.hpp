#pragma once

#include <cstdint>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "flop/view/orthographic_projection.hpp"
#include "flop/world/terrain_profile.hpp"

namespace flop::view {

struct VisibleTerrainVertex {
  Vec2d camera_relative_meters;
  Vec2d inward;
};

struct VisibleTerrain {
  bool solid_viewport{};
  std::vector<VisibleTerrainVertex> surface;
};

// Owns only chunks needed by the most recent view of one body.
class TerrainView {
public:
  TerrainView(std::string_view body_name, double radius_m) : profile_(body_name, radius_m) {}
  [[nodiscard]] VisibleTerrain visible(
      Vec2d camera_from_body, double body_angle_rad, const OrthographicProjection &projection
  );

private:
  world::TerrainProfile profile_;
  std::unordered_set<std::int64_t> loaded_;
};

} // namespace flop::view
