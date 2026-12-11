#pragma once

#include <algorithm>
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

  void advance(double real_elapsed) {
    remaining_sec_ = std::max(0.0, remaining_sec_ - real_elapsed);
  }

  [[nodiscard]] AnnouncementDraw draw() const {
    if (remaining_sec_ <= 0.0) return {};
    // Unity's OutQuad fade leaves the square of the remaining fraction.
    const auto remaining = static_cast<float>(std::min(1.0, remaining_sec_ / fade_sec));
    return {text_, remaining * remaining};
  }

private:
  static constexpr double hold_sec = 2.0;
  static constexpr double fade_sec = 1.0;
  std::string text_;
  double remaining_sec_{};
};

} // namespace flop::view
