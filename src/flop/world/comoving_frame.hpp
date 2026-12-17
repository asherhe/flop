#pragma once

#include <optional>
#include <utility>

#include "flop/world/coord_frame.hpp"
#include "flop/world/recenter_thresholds.hpp"

namespace flop::world {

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
  class Step;

public:
  class PreparedStep {
  public:
    PreparedStep(PreparedStep &&) noexcept = default;
    PreparedStep &operator=(PreparedStep &&) noexcept = default;
    [[nodiscard]] const CoordFrameStep &motion() const;
    [[nodiscard]] std::optional<CoordFrameSnapshot> snapshot_at(double ut_sec) const;
    [[nodiscard]] bool used_numerical_fallback() const;
    void limit_to(double end_ut_sec);

  private:
    friend class ComovingFrame;
    PreparedStep(const ComovingFrame &owner, std::shared_ptr<Step> step) :
        owner_(&owner), step_(std::move(step)) {}
    const ComovingFrame *owner_;
    std::shared_ptr<Step> step_;
  };

  ComovingFrame(const orbit::OrbitState &attached_state, RecenterThresholds thresholds);

  void set_thresholds(RecenterThresholds thresholds);

  [[nodiscard]] CoordFrameSnapshot snapshot() const override { return snapshot_; }
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> last_step() const override {
    return last_step_;
  }

  // predict the interval in the current frame without committing or recentering.
  [[nodiscard]] std::optional<PreparedStep> prepare_step(
      const orbit::OriginHierarchy &origins, double end_ut_sec, bool retry = false
  ) const;
  // finish with the tracked object's solved endpoint, returning the shared committed interval.
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> finish_step(
      PreparedStep prepared, const orbit::OrbitState &attached_state
  );

  // if the reference orbit has incomplete coverage, leave the frame at its previous UT
  [[nodiscard]] std::optional<ComovingFrameStep> advance(
      const orbit::OriginHierarchy &origins, const orbit::OrbitState &attached_state
  );

  // relative acceleration for an object in the origin's patched-conic gravity field.
  // both locations share the primary's acceleration.
  [[nodiscard]] Vec2d local_gravity_at(
      const orbit::OriginHierarchy &origins, Vec2d local_position_meters
  ) const;

private:
  RecenterThresholds thresholds_;
  orbit::OrbitState seed_;
  CoordFrameSnapshot snapshot_;
  std::shared_ptr<const CoordFrameStep> last_step_;
};

} // namespace flop::world
