#pragma once

#include <optional>

#include "flop/world/local_frame.hpp"

namespace flop::world {

struct RecenterThresholds {
  double position_meters;
  double velocity_m_per_s;
};

struct ComovingFrameStep {
  double dt_sec;
  // add these to a ballistic state after advancing it with constant local velocity
  orbit::StateVectors ballistic_correction;
  // add these at the endpoint to re-express that state in the recentered frame
  std::optional<orbit::StateVectors> rebase;
};

// the caller supplies committed samples of the same attached object. between recenters,
// the origin coasts on its own patched-conic trajectory in parallel axes.
class ComovingFrame {
public:
  ComovingFrame(const orbit::OrbitState &attached_state, RecenterThresholds thresholds);

  [[nodiscard]] const LocalFrameSnapshot &snapshot() const { return snapshot_; }

  // if the reference orbit has incomplete coverage, leave the frame at its previous UT
  [[nodiscard]] std::optional<ComovingFrameStep> advance(
      const orbit::RefFrameManager &frames, const orbit::OrbitState &attached_state
  );

  // relative acceleration for an object in the origin's patched-conic gravity field.
  // both locations share the primary's acceleration.
  [[nodiscard]] Vec2d local_gravity_at(
      const orbit::RefFrameManager &frames, Vec2d local_position_meters
  ) const;

private:
  RecenterThresholds thresholds_;
  orbit::OrbitState seed_;
  LocalFrameSnapshot snapshot_;
};

} // namespace flop::world
