#include <cmath>
#include <initializer_list>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/view/input_router.hpp"

namespace {

using namespace flop;
using namespace flop::platform;
using namespace flop::view;

const InputRouteContext flight{ViewMode::flight, {100, 60}, {200, 180}};

const PresentedMap presented{
    {{200, 180}, {120, 100}, {20, 30, 160, 120}, {0, 0, 120, 100}},
    {100, 60},
    {{120, 100}, 2.0},
    {3, 4}
};
const InputRouteContext map{ViewMode::map, {100, 60}, {200, 180}, &presented};

RoutedInput route(
    InputRouter &router, const InputRouteContext &context, std::initializer_list<InputEvent> events
) {
  return router.route({events.begin(), events.size()}, context);
}

} // namespace

TEST_CASE("Input routing distinguishes a click from a drag across frame boundaries") {
  InputRouter router;
  const auto click = route(
      router,
      flight,
      {PointerEdge{PointerButton::left, {15, 20}, true},
       PointerMotion{{17, 21}, {2, 1}},
       PointerEdge{PointerButton::left, {17, 21}, false}}
  );
  CHECK(click.camera.empty());
  REQUIRE(click.picks.size() == 1);
  CHECK(click.picks.front().view == ViewMode::flight);
  CHECK(click.picks.front().logical_pixels == Vec2d{17, 21});

  const auto press = route(
      router,
      flight,
      {PointerEdge{PointerButton::left, {15, 20}, true}, PointerMotion{{17, 20}, {2, 0}}}
  );
  CHECK(press.camera.empty());
  const auto drag = route(
      router,
      flight,
      {PointerMotion{{19, 20}, {2, 0}},
       PointerMotion{{21, 21}, {2, 1}},
       PointerEdge{PointerButton::left, {21, 21}, false}}
  );
  REQUIRE(drag.camera.size() == 2);
  CHECK(drag.camera[0].input.pan_x == 4);
  CHECK(drag.camera[1].input.pan_x == 2);
  CHECK(drag.camera[1].input.pan_y == 1);
  CHECK(drag.picks.empty());
}

TEST_CASE("Switching views cancels capture while keeping piloting available") {
  InputRouter router;
  const auto switched = route(
      router,
      flight,
      {KeyInput{InputKey::left_shift, true},
       PointerEdge{PointerButton::left, {15, 20}, true},
       KeyInput{InputKey::m, true},
       KeyInput{InputKey::m, true, true},
       PointerMotion{{35, 32}, {20, 12}},
       PointerEdge{PointerButton::left, {35, 32}, false}}
  );
  CHECK(switched.active == ViewMode::map);
  CHECK(switched.invalidate_map);
  CHECK(switched.picks.empty());
  CHECK(switched.camera.empty());
  CHECK(switched.pilot.throttle_rate == 1);

  const auto controls = route(
      router,
      map,
      {KeyInput{InputKey::left_shift, false},
       KeyInput{InputKey::period, true},
       KeyInput{InputKey::z, true}}
  );
  CHECK(controls.pilot.throttle_rate == 0);
  CHECK(controls.scheduler.warp_steps == 1);
  REQUIRE(controls.commands.size() == 1);
  CHECK(std::holds_alternative<world::ControlManager::SetThrottle>(controls.commands.front()));
}

TEST_CASE("Tone mapping preview keys are opt-in and follow the active view in event order") {
  InputRouter router;
  ViewState views;
  auto preview = flight;
  preview.tonemap_preview = true;
  const KeyInput cycle{InputKey::t, true};
  const KeyInput match{InputKey::g, true};
  const KeyInput brighter{InputKey::right_bracket, true};
  CHECK(route(router, flight, {cycle, match, brighter}).tonemap.empty());

  const auto input = route(
      router,
      preview,
      {cycle,
       KeyInput{InputKey::t, true, true},
       brighter,
       KeyInput{InputKey::m, true},
       match,
       KeyInput{InputKey::left_bracket, true},
       KeyInput{InputKey::g, false}}
  );
  for (const auto &gesture : input.tonemap)
    gesture.apply(views);
  const auto &pilot = views.flight.post_process;
  const auto &planet = views.map.post_process;
  CHECK(pilot.antialiasing);
  CHECK_FALSE(planet.antialiasing);
  CHECK(pilot.tone_mapper == ToneMapper::reinhard);
  CHECK(pilot.exposure_stops == 0.25f);
  CHECK(pilot.match_middle_gray);
  CHECK(planet.tone_mapper == ToneMapper::hable);
  CHECK(planet.exposure_stops == -0.25f);
  CHECK_FALSE(planet.match_middle_gray);

  preview.active = input.active;
  const auto reset =
      route(router, preview, {brighter, brighter, KeyInput{InputKey::backslash, true}});
  for (const auto &gesture : reset.tonemap)
    gesture.apply(views);
  CHECK(planet.exposure_stops == 0);
  CHECK_FALSE(planet.match_middle_gray);
  CHECK(pilot.exposure_stops == 0.25f);
  preview.field_focused = true;
  CHECK(route(router, preview, {match, cycle}).tonemap.empty());
}

TEST_CASE("Hable starts calibrated and cycling curves preserves the gray match") {
  ViewState views;
  const auto &settings = views.flight.post_process;
  const TonemapGesture cycle{ViewMode::flight, TonemapGesture::Action::cycle};
  const TonemapGesture match{ViewMode::flight, TonemapGesture::Action::match_gray};
  CHECK(settings.tone_mapper == ToneMapper::hable);
  CHECK(settings.exposure_stops == 0);
  CHECK(std::exp2(settings.effective_exposure_stops()) == Catch::Approx(2.9275228));
  cycle.apply(views);
  CHECK(settings.tone_mapper == ToneMapper::reinhard);
  CHECK(std::exp2(settings.effective_exposure_stops()) == Catch::Approx(1.2195122));
  cycle.apply(views);
  CHECK(settings.tone_mapper == ToneMapper::aces_fitted);
  CHECK(std::exp2(settings.effective_exposure_stops()) == Catch::Approx(0.7231708));
  match.apply(views);
  CHECK(settings.effective_exposure_stops() == 0);
  cycle.apply(views);
  CHECK(settings.tone_mapper == ToneMapper::hable);
}

TEST_CASE("Map picks and drags use the displayed crop and preserve gesture order") {
  InputRouter router;
  const auto actions = route(
      router,
      map,
      {PointerEdge{PointerButton::left, {50, 30}, true},
       PointerEdge{PointerButton::left, {50, 30}, false},
       PointerWheel{{25, 20}, 2},
       PointerEdge{PointerButton::left, {25, 20}, true},
       PointerMotion{{29, 20}, {4, 0}},
       PointerEdge{PointerButton::left, {29, 20}, false}}
  );
  REQUIRE(actions.picks.size() == 1);
  const auto &pick = actions.picks.front();
  CHECK(pick.view == ViewMode::map);
  REQUIRE(pick.map_position_meters);
  CHECK(pick.map_position_meters->approx({3, 4}));
  REQUIRE(actions.camera.size() == 2);
  CHECK(actions.camera[0].view == ViewMode::map);
  CHECK(actions.camera[0].input.zoom == 2);
  CHECK(actions.camera[1].input.pan_x == 6);
  CHECK(actions.camera[1].input.pan_y == 0);
  CHECK(actions.camera[1].logical.width == presented.viewport.target.width);
  CHECK(actions.camera[1].drawable.height == presented.viewport.target.height);
}

TEST_CASE("Resize and missing presentation suppress map gestures until a usable frame") {
  InputRouter router;
  (void)route(router, map, {PointerEdge{PointerButton::left, {25, 20}, true}});
  const auto resized = route(
      router,
      map,
      {WindowInput::resized,
       PointerMotion{{35, 20}, {10, 0}},
       PointerEdge{PointerButton::left, {25, 20}, false},
       PointerWheel{{25, 20}, 1}}
  );
  CHECK(resized.invalidate_map);
  CHECK(resized.camera.empty());
  CHECK(resized.picks.empty());

  auto stale = map;
  stale.drawable.width += 1;
  const auto mismatch = route(router, stale, {PointerWheel{{25, 20}, 1}});
  CHECK(mismatch.invalidate_map);
  CHECK(mismatch.camera.empty());
  CHECK(route(router, map, {PointerWheel{{25, 20}, 1}}).camera.size() == 1);
}

TEST_CASE("Wheel events outside the window are discarded even during a capture") {
  InputRouter router;
  const auto actions = route(
      router,
      flight,
      {PointerEdge{PointerButton::left, {15, 20}, true},
       WindowInput::mouse_leave,
       PointerWheel{{15, 20}, 2},
       WindowInput::mouse_enter,
       PointerWheel{{-1, 20}, 4},
       PointerWheel{{100, 20}, 8},
       PointerWheel{{15, 20}, 1}}
  );
  REQUIRE(actions.camera.size() == 1);
  CHECK(actions.camera.front().input.zoom == 1);
}

TEST_CASE("A focused text field owns keys and clears held piloting input") {
  InputRouter router;
  CHECK(route(router, flight, {KeyInput{InputKey::left_shift, true}}).pilot.throttle_rate == 1);
  auto focused = flight;
  focused.field_focused = true;
  const auto editing = route(
      router,
      focused,
      {TextInput{"12.5"},
       KeyInput{InputKey::backspace, true, true},
       KeyInput{InputKey::m, true},
       KeyInput{InputKey::period, true},
       KeyInput{InputKey::z, true}}
  );
  CHECK(editing.active == ViewMode::flight);
  CHECK(editing.pilot.throttle_rate == 0);
  CHECK(editing.scheduler.warp_steps == 0);
  CHECK(editing.commands.empty());
  REQUIRE(editing.field.size() == 5);
  CHECK(std::get<TextInput>(editing.field[0]).text == "12.5");
  CHECK(std::get<KeyInput>(editing.field[1]).repeat);
  CHECK(route(router, flight, {}).pilot.throttle_rate == 0);
}

TEST_CASE("Window focus loss cancels capture and clears held controls") {
  InputRouter router;
  const auto actions = route(
      router,
      flight,
      {KeyInput{InputKey::left_shift, true},
       PointerEdge{PointerButton::left, {15, 20}, true},
       WindowInput::focus_lost,
       KeyInput{InputKey::left_shift, true},
       KeyInput{InputKey::m, true},
       WindowInput::focus_gained,
       PointerEdge{PointerButton::left, {15, 20}, false}}
  );
  CHECK(actions.active == ViewMode::flight);
  CHECK(actions.invalidate_map);
  CHECK(actions.pilot.throttle_rate == 0);
  CHECK(actions.picks.empty());
}
