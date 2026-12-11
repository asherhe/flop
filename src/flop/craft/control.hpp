#pragma once

#include <algorithm>

namespace flop::craft {

// Throttle persists across steps in [0, 1]. Steering is a per-step command in
// [-1, 1], positive counterclockwise. Keep the pilot input available separately
// so the command pod can tell whether to override steering.
class CraftControl {
public:
  [[nodiscard]] double throttle() const noexcept { return throttle_; }
  [[nodiscard]] double steering() const noexcept { return steering_; }

  void set_throttle(double throttle) noexcept { throttle_ = std::clamp(throttle, 0.0, 1.0); }
  void set_steering(double steering) noexcept {
    manual_steering_ = std::clamp(steering, -1.0, 1.0);
    reset_steering();
  }
  [[nodiscard]] double manual_steering() const noexcept { return manual_steering_; }
  void reset_steering() noexcept { steering_ = manual_steering_; }
  void set_automatic_steering(double steering) noexcept {
    steering_ = std::clamp(steering, -1.0, 1.0);
  }

  // advance the persistent throttle by a signed amount, then clamp back into
  // range. no simulation step calls this; the pilot's throttle is set directly.
  void integrate_throttle(double delta) noexcept {
    throttle_ = std::clamp(throttle_ + delta, 0.0, 1.0);
  }

private:
  double throttle_{};
  double steering_{};
  double manual_steering_{};
};

} // namespace flop::craft
