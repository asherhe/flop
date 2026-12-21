#include <catch2/catch_test_macros.hpp>
#include "flop/input/gesture.hpp"

using namespace flop;
using namespace flop::input;
using platform::InputKey;

TEST_CASE("Gesture tap ends below the shared threshold") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events);
  recognizer.advance(gesture_hold_threshold_sec / 2, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 2);
  CHECK(events[0].kind == GestureKind::pressed);
  CHECK(events[1].kind == GestureKind::tap);
}

TEST_CASE("Gesture hold starts once and releases without a tap") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events);
  recognizer.advance(gesture_hold_threshold_sec, events);
  recognizer.advance(gesture_hold_threshold_sec, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 3);
  CHECK(events[1].kind == GestureKind::hold_started);
  CHECK(events[2].kind == GestureKind::hold_released);
}

TEST_CASE("Cancelling a held gesture prevents release actions") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events);
  recognizer.advance(gesture_hold_threshold_sec, events);
  recognizer.cancel(events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 3);
  CHECK(events.back().kind == GestureKind::cancelled);
}

TEST_CASE("Repeat and consumed keys do not start or extend gestures") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, true, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.empty());
  recognizer.key({InputKey::e, true}, false, events);
  recognizer.advance(gesture_hold_threshold_sec / 2, events);
  recognizer.key({InputKey::e, true, true}, false, events);
  recognizer.advance(gesture_hold_threshold_sec / 2, events);
  recognizer.key({InputKey::e, false, true}, false, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 3);
  CHECK(events[1].kind == GestureKind::hold_started);
  CHECK(events[2].kind == GestureKind::hold_released);
}


TEST_CASE("Pointer displacement confirms a hold before the time threshold") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events, Vec2d{40, 30});
  recognizer.advance(gesture_hold_threshold_sec / 4, events);
  recognizer.pointer({40 + gesture_hold_deadzone_pixels + 1, 30}, events);
  recognizer.advance(gesture_hold_threshold_sec, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 3);
  CHECK(events[1].kind == GestureKind::hold_started);
  CHECK(events[2].kind == GestureKind::hold_released);
}

TEST_CASE("Incidental pointer movement preserves a tap") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events, Vec2d{10, 10});
  recognizer.pointer({10 + gesture_hold_deadzone_pixels / 2, 10}, events);
  recognizer.advance(gesture_hold_threshold_sec / 2, events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 2);
  CHECK(events.back().kind == GestureKind::tap);
}

TEST_CASE("Pointer movement at the deadzone boundary does not confirm a hold") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events, Vec2d{0, 0});
  recognizer.pointer({gesture_hold_deadzone_pixels, 0}, events);
  REQUIRE(events.size() == 1);
  recognizer.advance(gesture_hold_threshold_sec, events);
  REQUIRE(events.size() == 2);
  CHECK(events.back().kind == GestureKind::hold_started);
}

TEST_CASE("A motion-confirmed hold can be cancelled") {
  GestureRecognizer recognizer;
  std::vector<GestureEvent> events;
  recognizer.key({InputKey::e, true}, false, events, Vec2d{0, 0});
  recognizer.pointer({0, gesture_hold_deadzone_pixels + 1}, events);
  recognizer.cancel(events);
  recognizer.key({InputKey::e, false}, false, events);
  REQUIRE(events.size() == 3);
  CHECK(events[1].kind == GestureKind::hold_started);
  CHECK(events[2].kind == GestureKind::cancelled);
}
