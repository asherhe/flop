#include <array>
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
  CHECK(planet.effective_exposure_stops() == 2.0f);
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
  CHECK(settings.view_exposure_stops == 1.0f);
  CHECK(std::exp2(settings.effective_exposure_stops() - 1.0f) == Catch::Approx(2.9275228));
  cycle.apply(views);
  CHECK(settings.tone_mapper == ToneMapper::reinhard);
  CHECK(std::exp2(settings.effective_exposure_stops() - 1.0f) == Catch::Approx(1.2195122));
  cycle.apply(views);
  CHECK(settings.tone_mapper == ToneMapper::aces_fitted);
  CHECK(std::exp2(settings.effective_exposure_stops() - 1.0f) == Catch::Approx(0.7231708));
  match.apply(views);
  CHECK(settings.effective_exposure_stops() == 1.0f);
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

TEST_CASE("Map labels use displayed pixels and keep focus and targeting separate from piloting") {
  InputRouter router;
  auto shown = presented;
  const Focus body{std::string("Child")};
  shown.labels.push_back({body, {40, 60, 32, 32}, {}});
  auto context = map;
  context.presented_map = &shown;
  const auto click = route(
      router,
      context,
      {PointerEdge{PointerButton::left, {20, 20}, true},
       PointerEdge{PointerButton::left, {20, 20}, false},
       KeyInput{InputKey::f, true},
       KeyInput{InputKey::t, true},
       KeyInput{InputKey::t, true, true}}
  );
  CHECK(click.picks.empty());
  CHECK(click.commands.empty());
  REQUIRE(click.camera.size() == 1);
  CHECK(click.camera.front().focus == body);
  CHECK(click.selection.hovered == MapLabelId{body});
  CHECK(click.selection.pinned == std::vector<MapLabelId>{body});
  CHECK(click.selection.target == body);
  MapDrawData draw;
  draw.labels.push_back({body, "Child", {56, 76}});
  MapSelection peek;
  peek.hovered = MapLabelId{body};
  peek.update_names(draw);
  CHECK(name_opacity(draw.labels.front().state) == 0.5f);
  peek.pinned = {body};
  peek.update_names(draw);
  CHECK(name_opacity(draw.labels.front().state) == 1.0f);
  click.selection.update_names(draw);
  CHECK(draw.labels.front().state == MapNameState::target);
  CHECK(draw.labels.front().name == ">Child<");
  context.selection = click.selection;
  const OrbitMarkerId approach{world::CraftId{2}, {}, OrbitMarkerKind::encounter, 0};
  auto endpoint = approach;
  endpoint.target_endpoint = true;
  const MapLabelId second{endpoint};
  shown.labels.push_back({second, {100, 60, 32, 32}, {}});
  const auto toggle_second = [&] {
    return route(
        router,
        context,
        {PointerEdge{PointerButton::left, {55, 25}, true},
         PointerEdge{PointerButton::left, {55, 25}, false}}
    );
  };
  const auto both = toggle_second();
  CHECK(both.selection.pinned == std::vector<MapLabelId>{body, pin_id(second)});
  MapOrbitMarkerDraw marker{};
  marker.id = std::get<OrbitMarkerId>(second);
  draw.orbit_markers.push_back(marker);
  both.selection.update_names(draw);
  CHECK(draw.orbit_markers.front().state == MapNameState::pinned);
  draw.orbit_markers.front().id = approach;
  both.selection.update_names(draw);
  CHECK(draw.orbit_markers.front().state == MapNameState::pinned);
  context.selection = both.selection;
  const auto unpinned = toggle_second();
  CHECK(unpinned.selection.pinned == std::vector<MapLabelId>{body});
  context.selection = unpinned.selection;
  shown.labels.front().name = {78, 64, 80, 28};
  CHECK(shown.label_at({37, 24}) == MapLabelId{body});
  CHECK(shown.label_at({39, 24}) == MapLabelId{body});
  CHECK_FALSE(shown.label_at({79, 24}));
  const auto away =
      route(router, context, {PointerMotion{{85, 40}, {}}, KeyInput{InputKey::t, true}});
  CHECK_FALSE(away.selection.hovered);
  CHECK_FALSE(away.selection.target);
  CHECK(away.selection.pinned == std::vector<MapLabelId>{body});
  const auto drag = route(
      router,
      context,
      {PointerEdge{PointerButton::left, {25, 25}, true},
       PointerMotion{{35, 25}, {10, 0}},
       PointerEdge{PointerButton::left, {35, 25}, false}}
  );
  CHECK(drag.selection.pinned == std::vector<MapLabelId>{body});
  REQUIRE(drag.camera.size() == 1);
  CHECK_FALSE(drag.camera.front().focus);
  CHECK_FALSE(
      route(router, context, {WindowInput::resized, KeyInput{InputKey::f, true}}).selection.hovered
  );
}

TEST_CASE("Map names switch sides around occupied space and leave crowded symbols selectable") {
  const PixelRect area{0, 0, 200, 80};
  const PixelRect symbol{92, 32, 16, 16};
  const Viewport size{48, 14};
  std::vector<PixelRect> occupied{symbol};
  const auto right = place_map_name(symbol, size, area, occupied);
  CHECK(right.x == 111);
  occupied.push_back(right);
  const auto left = place_map_name(symbol, size, area, occupied);
  CHECK(left.x == 41);
  occupied.push_back(left);
  CHECK(place_map_name(symbol, size, area, occupied).width == 0);
  occupied = {{84, 24, 32, 32}};
  CHECK(place_map_name(symbol, size, area, occupied).x == 119);
  CHECK(place_map_name(symbol, size, {0, 0, 150, 80}, occupied).x == 33);

  auto shown = presented;
  const Focus craft{world::CraftId{1}};
  shown.labels = {{Focus{std::string("Body")}, symbol, right}, {craft, symbol, {}}};
  CHECK(shown.label_at({50, 13}) == MapLabelId{craft});
  CHECK(shown.label_at({60, 13}) == MapLabelId{Focus{std::string("Body")}});
}

TEST_CASE("Map label fades reverse from their current opacity") {
  const Focus body{std::string("Hamswell")};
  MapDrawData draw;
  draw.labels.push_back({body, "Hamswell", {}});
  auto &label = draw.labels.front();
  MapNameFades fades;

  label.state = MapNameState::hovered;
  fades.update(draw, 0.075);
  CHECK(label.text_alpha == 0.375f);
  label.state = MapNameState::pinned;
  fades.update(draw, 0);
  CHECK(label.text_alpha == 0.375f);
  fades.update(draw, 0.15);
  CHECK(label.text_alpha == 1.0f);
  label.state = MapNameState::hidden;
  fades.update(draw, 0.075);
  CHECK(label.text_alpha == 0.25f);
  fades.update(draw, 0.075);
  CHECK(label.text_alpha == 0);
}

TEST_CASE("Map label moves ease from their current offset") {
  MapNameMotion motion({20, -6});
  CHECK(motion.move_to({-40, -6}, 0.075).approx({-25, -6}));
  CHECK(motion.move_to({20, -8}, 0).approx({-25, -6}));
  CHECK(motion.move_to({20, -8}, 0.15).approx({20, -8}));
}

TEST_CASE("Only endpoints of the same SOI crossing at the same UI texel coalesce") {
  const OrbitMarkerId exit{world::CraftId{2}, orbit::FrameId{1}, OrbitMarkerKind::soi_escape, 100};
  auto entry = exit;
  entry.frame = orbit::FrameId{2};
  CHECK(coincident_soi_markers(exit, {20, 30}, entry, {20, 30}));
  CHECK_FALSE(coincident_soi_markers(exit, {20, 30}, entry, {20, 31}));
  entry.epoch += 1;
  CHECK_FALSE(coincident_soi_markers(exit, {20, 30}, entry, {20, 30}));
  entry = exit;
  entry.kind = OrbitMarkerKind::periapsis;
  CHECK_FALSE(coincident_soi_markers(entry, {20, 30}, entry, {20, 30}));
}

TEST_CASE("Forecast pins survive reseeding and SOI endpoints share one pin") {
  const world::CraftId craft{1};
  const orbit::FrameId planet{1}, moon{2};
  std::array<MapOrbitMarkerDraw, 3> markers{};
  auto &periapsis = markers[0];
  periapsis.id = {craft, planet, OrbitMarkerKind::periapsis, 10};
  periapsis.ut_sec = 20;
  periapsis.forecast_interval = {10, 100};
  periapsis.recurring = true;
  auto &exit = markers[1];
  exit.id = {craft, moon, OrbitMarkerKind::soi_escape, 70};
  exit.id.crossing = SoiCrossing{moon, planet};
  exit.ut_sec = 70;
  exit.forecast_interval = {10, 70};
  auto &entry = markers[2];
  entry = exit;
  entry.id.frame = planet;
  entry.forecast_interval = {70, 100};
  MapMarkerTracker tracker;
  CHECK(tracker.update(markers, 10, craft, {}, {}).empty());
  const auto apsis_pin = pin_id(periapsis.id);
  const auto crossing_pin = pin_id(exit.id);
  CHECK(crossing_pin == pin_id(entry.id));
  CHECK(exit.id != entry.id);
  CHECK(apsis_pin != crossing_pin);

  CHECK(tracker.update({}, 25, craft, {}, {}).empty());
  periapsis.id.epoch = 25;
  periapsis.ut_sec = 35;
  periapsis.forecast_interval = {25, 110};
  for (auto *marker : {&exit, &entry}) {
    marker->id.epoch = 75;
    marker->ut_sec = 75;
  }
  CHECK(tracker.update(markers, 25, craft, {}, {110}).empty());
  CHECK(pin_id(periapsis.id) == apsis_pin);
  CHECK(pin_id(entry.id) == crossing_pin);

  const auto retired = tracker.update(std::span{markers}.first(1), 25, craft, {}, {110});
  REQUIRE(retired.size() == 1);
  CHECK(retired.front() == exit.id.event_serial);
}

TEST_CASE("An ambiguous forecast refresh does not transfer a marker pin") {
  const world::CraftId craft{1};
  const orbit::FrameId planet{1}, moon{2};
  std::array<MapOrbitMarkerDraw, 2> markers{};
  markers[0].id = {craft, planet, OrbitMarkerKind::soi_capture, 20};
  markers[0].id.crossing = SoiCrossing{planet, moon};
  markers[0].ut_sec = 20;
  markers[0].forecast_interval = {0, 100};
  markers[1] = markers[0];
  markers[1].ut_sec = 40;
  MapMarkerTracker tracker;
  CHECK(tracker.update(markers, 0, craft, {}, {100}).empty());
  const auto first = markers[0].id.event_serial;
  const auto second = markers[1].id.event_serial;
  markers[0].ut_sec = 30;
  const auto retired = tracker.update(std::span{markers}.first(1), 0, craft, {}, {100});
  CHECK(retired.size() == 2);
  CHECK(markers[0].id.event_serial != first);
  CHECK(markers[0].id.event_serial != second);
}
