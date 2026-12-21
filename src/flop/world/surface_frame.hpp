#pragma once

#include "flop/world/celestial_body.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::world {

// Axes and origin are fixed to the body's uniform rotation between rebases.
class SurfaceFrame final : public CoordFrame {
  class Step;

public:
  static constexpr double RECENTER_METERS = 4000;

  class PreparedStep {
  public:
    PreparedStep(PreparedStep &&) noexcept = default;
    PreparedStep &operator=(PreparedStep &&) noexcept = default;
    [[nodiscard]] const CoordFrameStep &motion() const;
    [[nodiscard]] std::optional<CoordFrameSnapshot> snapshot_at(double ut_sec) const;
    void limit_to(double end_ut_sec);

  private:
    friend class SurfaceFrame;
    explicit PreparedStep(std::shared_ptr<Step> step) : step_(std::move(step)) {}
    std::shared_ptr<Step> step_;
  };

  // center is expressed relative to the selected body in parallel axes.
  SurfaceFrame(BodyRotation rotation, const orbit::OrbitState &center);
  SurfaceFrame(const SurfaceFrame &source);
  SurfaceFrame(SurfaceFrame &&) noexcept = default;

  [[nodiscard]] CoordFrameSnapshot snapshot() const override { return snapshot_; }
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> last_step() const override {
    return last_step_;
  }
  [[nodiscard]] PreparedStep prepare_step(double end_ut_sec) const;
  [[nodiscard]] std::shared_ptr<const CoordFrameStep> finish_step(
      PreparedStep prepared, const orbit::OriginHierarchy &origins, Vec2d recenter_meters
  );

private:
  struct Identity {};
  std::shared_ptr<const Identity> identity_ = std::make_shared<const Identity>();
  BodyRotation rotation_;
  Vec2d fixed_offset_meters_;
  CoordFrameSnapshot snapshot_;
  std::shared_ptr<const CoordFrameStep> last_step_;
};

} // namespace flop::world
