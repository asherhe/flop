#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <variant>

#include "flop/math/vec2.hpp"
#include "flop/orbit/origin_id.hpp"
#include "flop/view/focus.hpp"

namespace flop::view {

// Each forecast identifies the burn that produced it and the revision that was drawn.
struct ManeuverTrajectorySource {
  std::uint64_t node;
  std::uint64_t revision;
  friend bool operator==(const ManeuverTrajectorySource &, const ManeuverTrajectorySource &) =
      default;
};

enum class OrbitMarkerKind : std::uint8_t {
  periapsis,
  apoapsis,
  soi_capture,
  soi_escape,
  encounter
};

struct SoiCrossing {
  orbit::OriginId from, to;
  friend bool operator==(const SoiCrossing &, const SoiCrossing &) = default;
};

struct OrbitMarkerId {
  world::CraftId craft;
  orbit::OriginId origin_id;
  OrbitMarkerKind kind;
  // Use the orbit epoch for apsides and the event time for SOI transitions.
  double epoch;
  std::optional<Focus> target{};
  std::uint64_t event_serial{};
  bool target_endpoint{};
  std::optional<SoiCrossing> crossing{};
  bool preview{};
  std::optional<ManeuverTrajectorySource> maneuver_source{};

  [[nodiscard]] std::optional<std::uint64_t> producing_node() const {
    if (maneuver_source) return maneuver_source->node;
    return {};
  }

  friend bool operator==(const OrbitMarkerId &, const OrbitMarkerId &) = default;
};

// Each attached endpoint has its own label ID. Match the event independently of attachment.
[[nodiscard]] inline bool coincident_soi_markers(
    const OrbitMarkerId &first, Vec2d first_texel, const OrbitMarkerId &second, Vec2d second_texel
) {
  return (first.kind == OrbitMarkerKind::soi_capture ||
          first.kind == OrbitMarkerKind::soi_escape) &&
         first.kind == second.kind && first.craft == second.craft &&
         first.preview == second.preview && first.producing_node() == second.producing_node() &&
         (first.event_serial || second.event_serial
              ? first.event_serial == second.event_serial
              : first.epoch == second.epoch && first.crossing == second.crossing) &&
         first_texel == second_texel;
}

using MapLabelId = std::variant<Focus, OrbitMarkerId>;

[[nodiscard]] inline MapLabelId pin_id(MapLabelId id) {
  if (auto *marker = std::get_if<OrbitMarkerId>(&id)) {
    marker->target_endpoint = false;
    if (marker->maneuver_source) marker->maneuver_source->revision = 0;
    if (marker->event_serial) {
      marker->origin_id = {};
      marker->epoch = 0;
    }
  }
  return id;
}

// Higher priority names get first choice of space beside their symbol.
enum class MapNameState : std::uint8_t { hidden, hovered, pinned, target };

[[nodiscard]] inline float name_opacity(MapNameState state) {
  if (state == MapNameState::hidden) return 0;
  return state == MapNameState::hovered ? 0.5f : 1.0f;
}

inline constexpr double map_label_tween_sec = 0.15;

struct MapNameMotion {
  Vec2d offset;
  Vec2d start;
  Vec2d destination;
  double elapsed{map_label_tween_sec};

  explicit MapNameMotion(Vec2d initial) : offset(initial), start(initial), destination(initial) {}

  Vec2d move_to(Vec2d next, double real_elapsed) {
    if (next != destination) {
      start = offset;
      destination = next;
      elapsed = 0;
    }
    elapsed = std::min(elapsed + real_elapsed, map_label_tween_sec);
    const double remaining = 1 - elapsed / map_label_tween_sec;
    offset = destination + (start - destination) * (remaining * remaining);
    return offset;
  }
};

} // namespace flop::view
