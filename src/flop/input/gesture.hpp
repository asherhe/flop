#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "flop/math/vec2.hpp"
#include "flop/platform/input_event.hpp"

namespace flop::input {

inline constexpr double gesture_hold_threshold_sec = 0.2;
inline constexpr double gesture_hold_deadzone_pixels = 12.0;

enum class GestureKind { pressed, tap, hold_started, hold_released, cancelled };
struct GestureEvent {
  platform::InputKey key;
  GestureKind kind;
};

class GestureRecognizer {
public:
  void advance(double elapsed_sec, std::vector<GestureEvent> &events) {
    for (std::size_t i = 0; i < states_.size(); ++i) {
      auto &entry = states_[i];
      if (entry.state != State::pressed) continue;
      if (elapsed_sec > 0) entry.elapsed += elapsed_sec;
      if (entry.elapsed >= gesture_hold_threshold_sec) {
        entry.state = State::holding;
        events.push_back({static_cast<platform::InputKey>(i), GestureKind::hold_started});
      }
    }
  }

  void key(
      const platform::KeyInput &key,
      bool consumed,
      std::vector<GestureEvent> &events,
      std::optional<Vec2d> pointer = {}
  ) {
    auto &entry = states_[static_cast<std::size_t>(key.key)];
    if (key.repeat) return;
    if (key.pressed) {
      if (entry.state == State::cancelled) entry = {};
      if (consumed || entry.state != State::idle) return;
      entry.state = State::pressed;
      if (pointer && is_finite(*pointer)) entry.pointer_at_press = pointer;
      events.push_back({key.key, GestureKind::pressed});
    } else {
      if (entry.state == State::pressed) events.push_back({key.key, GestureKind::tap});
      else if (entry.state == State::holding)
        events.push_back({key.key, GestureKind::hold_released});
      entry = {};
    }
  }

  void pointer(Vec2d position, std::vector<GestureEvent> &events) {
    if (!is_finite(position)) return;
    for (std::size_t i = 0; i < states_.size(); ++i) {
      auto &entry = states_[i];
      if (entry.state != State::pressed) continue;
      if (!entry.pointer_at_press) {
        entry.pointer_at_press = position;
      } else if ((position - *entry.pointer_at_press).length() > gesture_hold_deadzone_pixels) {
        entry.state = State::holding;
        events.push_back({static_cast<platform::InputKey>(i), GestureKind::hold_started});
      }
    }
  }

  void cancel(std::vector<GestureEvent> &events) {
    for (std::size_t i = 0; i < states_.size(); ++i) {
      auto &entry = states_[i];
      if (entry.state != State::pressed && entry.state != State::holding) continue;
      entry.state = State::cancelled;
      events.push_back({static_cast<platform::InputKey>(i), GestureKind::cancelled});
    }
  }

private:
  enum class State { idle, pressed, holding, cancelled };
  struct Entry {
    State state{};
    double elapsed{};
    std::optional<Vec2d> pointer_at_press{};
  };
  std::array<Entry, 256> states_{};
};

} // namespace flop::input
