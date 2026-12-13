#pragma once

#include <optional>

#include "flop/world/coord_frame.hpp"

namespace flop::world {

struct RecenterThresholds {
  double position_meters;
  double velocity_m_per_s;
};

struct ComovingFrameStep {
  double dt_sec;
  // add these to a ballistic state after advancing it with constant local velocity
  orbit::StateVectors ballistic_correction;
  // apply between endpoint snapshots after advancing stored state
  std::optional<CoordTransform> rebase;
};

// the caller supplies committed samples of the same attached object. between recenters,
// the origin coasts on its own patched-conic trajectory in parallel axes.
class ComovingFrame : public CoordFrame {
public:
  ComovingFrame(const orbit::OrbitState &attached_state, RecenterThresholds thresholds);

  [[nodiscard]] CoordFrameSnapshot snapshot() const override { return snapshot_; }
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> last_step() const override {
    return last_step_;
  }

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
  CoordFrameSnapshot snapshot_;
  std::shared_ptr<const CoordFrameStep> last_step_;
};

} // namespace flop::world
