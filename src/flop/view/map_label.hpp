#pragma once

#include <cstdint>
#include <variant>

#include "flop/orbit/frame_id.hpp"
#include "flop/view/focus.hpp"

namespace flop::view {

enum class OrbitMarkerKind : std::uint8_t { periapsis, apoapsis, soi_capture, soi_escape };

struct OrbitMarkerId {
  world::CraftId craft;
  orbit::FrameId frame;
  OrbitMarkerKind kind;
  // Use the orbit epoch for apsides and the event time for SOI transitions.
  double epoch;

  friend bool operator==(const OrbitMarkerId &, const OrbitMarkerId &) = default;
};

using MapLabelId = std::variant<Focus, OrbitMarkerId>;

// Higher priority names get first choice of space beside their symbol.
enum class MapNameState : std::uint8_t { hidden, hovered, pinned, target };

[[nodiscard]] inline float name_opacity(MapNameState state) {
  if (state == MapNameState::hidden) return 0;
  return state == MapNameState::hovered ? 0.5f : 1.0f;
}

} // namespace flop::view
