#pragma once

#include <algorithm>
#include <queue>
#include <string>
#include <string_view>
#include <utility>

namespace flop::view {

struct AnnouncementDraw {
  std::string_view text;
  float opacity{};
};

class Announcement {
public:
  void show(std::string text) {
    text_ = std::move(text);
    remaining_sec_ = hold_sec + fade_sec;
  }

  // queued events take precedence over replaceable status messages
  void enqueue(std::string text) {
    if (queued_.empty()) queued_remaining_sec_ = hold_sec + fade_sec;
    queued_.push(std::move(text));
  }

  void advance(double real_elapsed) {
    remaining_sec_ = std::max(0.0, remaining_sec_ - real_elapsed);
    if (queued_.empty()) return;
    queued_remaining_sec_ -= real_elapsed;
    if (queued_remaining_sec_ <= 0.0) {
      queued_.pop();
      // start the next message at full duration, even after a long frame
      queued_remaining_sec_ = hold_sec + fade_sec;
    }
  }

  [[nodiscard]] AnnouncementDraw draw() const {
    const double remaining_sec = queued_.empty() ? remaining_sec_ : queued_remaining_sec_;
    if (remaining_sec <= 0.0) return {};
    // Unity's OutQuad fade leaves the square of the remaining fraction.
    const auto remaining = static_cast<float>(std::min(1.0, remaining_sec / fade_sec));
    return {queued_.empty() ? text_ : queued_.front(), remaining * remaining};
  }

private:
  static constexpr double hold_sec = 2.0;
  static constexpr double fade_sec = 1.0;
  std::string text_;
  double remaining_sec_{};
  std::queue<std::string> queued_;
  double queued_remaining_sec_{};
};

} // namespace flop::view
