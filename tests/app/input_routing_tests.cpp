#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <tuple>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/view/input_router.hpp"

namespace {

using namespace flop;
using namespace flop::platform;
using namespace flop::view;

const InputRouteContext flight{
    .active = ViewMode::flight,
    .logical = {100, 60},
    .drawable = {200, 180},
    .pilot = world::CraftId{1}
};

const PresentedMap presented{
    {{200, 180}, {120, 100}, {20, 30, 160, 120}, {0, 0, 120, 100}},
    {100, 60},
    {{120, 100}, 2.0},
    {3, 4}
};
const InputRouteContext map{
    .active = ViewMode::map,
    .logical = {100, 60},
    .drawable = {200, 180},
    .presented_map = &presented,
    .pilot = world::CraftId{1}
};

RoutedInput route(
    InputRouter &router, const InputRouteContext &context, std::initializer_list<InputEvent> events
) {
  return router.route({events.begin(), events.size()}, context);
}

// The pilot axis actions a frame resolves. Throttle rate and steering are levels re-emitted each
// frame; full/cut are one-shot absolute sets.
double throttle_rate(const RoutedInput &input) {
  double rate = 0;
  for (const auto &action : input.pilot)
    if (const auto *r = std::get_if<input::SetThrottleRate>(&action)) rate = r->rate;
  return rate;
}
double steering(const RoutedInput &input) {
  double value = 0;
  for (const auto &action : input.pilot)
    if (const auto *s = std::get_if<input::SetSteering>(&action)) value = s->value;
  return value;
}
std::optional<double> throttle_set(const RoutedInput &input) {
  std::optional<double> value;
  for (const auto &action : input.pilot)
    if (const auto *s = std::get_if<input::SetThrottle>(&action)) value = s->value;
  return value;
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

TEST_CASE("Toggling the map keeps a flight drag and piloting available") {
  InputRouter router;
  const auto switched = route(
      router,
      flight,
      {KeyInput{InputKey::w, true},
       PointerEdge{PointerButton::left, {15, 20}, true},
       KeyInput{InputKey::m, true},
       KeyInput{InputKey::m, true, true},
       PointerMotion{{35, 32}, {20, 12}},
       PointerEdge{PointerButton::left, {35, 32}, false}}
  );
  CHECK(switched.active == ViewMode::map);
  CHECK_FALSE(switched.invalidate_map);
  CHECK(switched.picks.empty());
  REQUIRE(switched.camera.size() == 1);
  CHECK(switched.camera[0].view == ViewMode::flight);
  CHECK(switched.camera[0].input.pan_x == 20);
  CHECK(throttle_rate(switched) == 1);

  const auto controls = route(
      router,
      map,
      {KeyInput{InputKey::w, false}, KeyInput{InputKey::period, true}, KeyInput{InputKey::z, true}}
  );
  CHECK(throttle_rate(controls) == 0);
  CHECK(controls.scheduler.warp_steps == 1);
  // Z resolves to a full-throttle pilot action, not a craft command.
  CHECK(throttle_set(controls) == 1.0);
  CHECK(throttle_rate(route(router, map, {KeyInput{InputKey::s, true}})) == -1);
  CHECK(throttle_rate(route(router, map, {KeyInput{InputKey::s, false}})) == 0);
  CHECK(throttle_rate(route(router, map, {KeyInput{InputKey::left_shift, true}})) == 0);
  CHECK(throttle_rate(route(router, map, {KeyInput{InputKey::left_ctrl, true}})) == 0);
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

TEST_CASE("Pointer gestures follow the displayed map rectangle during a transition") {
  InputRouter router;
  auto context = flight;
  context.presented_map = &presented;
  const auto initial = route(
      router,
      context,
      {PointerWheel{{5, 20}, 1},
       PointerWheel{{25, 20}, 2},
       PointerEdge{PointerButton::left, {25, 20}, true},
       KeyInput{InputKey::m, true},
       PointerMotion{{5, 20}, {-20, 0}}}
  );
  CHECK(initial.active == ViewMode::map);
  CHECK_FALSE(initial.invalidate_map);
  REQUIRE(initial.camera.size() == 3);
  CHECK(initial.camera[0].view == ViewMode::flight);
  CHECK(initial.camera[1].view == ViewMode::map);
  CHECK(initial.camera[2].view == ViewMode::map);
  CHECK(initial.camera[2].input.pan_x == -30);

  auto expanded = presented;
  expanded.viewport.destination = {0, 0, 200, 180};
  context.active = initial.active;
  context.presented_map = &expanded;
  const auto reversed = route(
      router,
      context,
      {KeyInput{InputKey::m, true},
       PointerMotion{{0, 20}, {-5, 0}},
       PointerEdge{PointerButton::left, {0, 20}, false},
       PointerWheel{{10, 20}, 3}}
  );
  CHECK(reversed.active == ViewMode::flight);
  CHECK(reversed.picks.empty());
  REQUIRE(reversed.camera.size() == 2);
  CHECK(reversed.camera[0].view == ViewMode::map);
  CHECK(reversed.camera[0].input.pan_x == -6);
  CHECK(reversed.camera[1].view == ViewMode::map);
}

TEST_CASE("Flight wheel zoom anchors each event at its pointer on a rotated camera") {
  InputRouter router;
  CameraState camera;
  camera.position_meters = {2, -3};
  camera.orientation_rad = 0.7;
  const std::array wheels{PointerWheel{{25, 20}, 2}, PointerWheel{{75, 45}, -1}};
  const auto zooms = route(router, flight, {wheels[0], wheels[1]});
  REQUIRE(zooms.camera.size() == wheels.size());
  for (std::size_t i = 0; i < wheels.size(); ++i) {
    const auto &gesture = zooms.camera[i];
    CHECK(gesture.view == ViewMode::flight);
    const auto pointer = wheels[i].pixels;
    const auto before = camera.pick(pointer, flight.logical, flight.drawable);
    REQUIRE(before);
    const double span = camera.lens_span_meters;
    camera.update(
        gesture.input,
        gesture.logical.width,
        gesture.logical.height,
        gesture.drawable.width,
        gesture.drawable.height
    );
    CHECK(camera.lens_span_meters == Catch::Approx(span / std::exp(wheels[i].steps * 0.15)));
    const auto after = camera.pick(pointer, flight.logical, flight.drawable);
    REQUIRE(after);
    CHECK(after->approx(*before));
  }
}

TEST_CASE("Flight and map zoom clamp at their view limits") {
  for (const auto [mode, minimum, maximum] :
       {std::tuple{CameraZoom::flight, 0.2, 200.0}, std::tuple{CameraZoom::map, 20.0, 2e12}}) {
    CameraState camera{{}, mode};
    camera.update({.zoom = 1000}, 800, 600, 800, 600);
    CHECK(camera.lens_span_meters == minimum);
    camera.update({.zoom = -1000}, 800, 600, 800, 600);
    CHECK(camera.lens_span_meters == maximum);
  }
}

TEST_CASE("Map wheel zoom anchors the displayed point through a fitted crop and a zoom limit") {
  InputRouter router;
  auto shown = presented;
  shown.viewport.projection_scale = 0.35;
  CameraState camera{{}, CameraZoom::map};
  camera.lens_span_meters = 40;
  const auto target = shown.viewport.target;
  const auto update_projection = [&] {
    shown.projection = camera.projection(target);
    shown.projection.pixels_per_meter *= shown.viewport.projection_scale;
    shown.camera_position_meters = camera.position_meters;
  };
  update_projection();
  auto context = flight;
  context.presented_map = &shown;
  const Vec2d pointer{25, 20};
  const auto before = shown.pick(pointer);
  REQUIRE(before);
  const auto zoom = route(router, context, {PointerWheel{pointer, 20}});
  REQUIRE(zoom.camera.size() == 1);
  const auto &gesture = zoom.camera.front();
  CHECK(gesture.view == ViewMode::map);
  camera.update(
      gesture.input,
      gesture.logical.width,
      gesture.logical.height,
      gesture.drawable.width,
      gesture.drawable.height
  );
  CHECK(camera.lens_span_meters == 20);
  update_projection();
  const auto after = shown.pick(pointer);
  REQUIRE(after);
  CHECK(after->approx(*before));
}

TEST_CASE("Dragging a fitted map moves by the displayed number of pixels") {
  InputRouter router;
  const Viewport size{1280, 720};
  const auto viewport = MapPresentation{}.viewport(size).value();
  const auto pivot = viewport.to_drawable({640, 360}).value();
  CameraState camera;
  const auto reference = camera.projection(size);
  auto projection = reference;
  projection.pixels_per_meter *= viewport.projection_scale;
  const PresentedMap shown{viewport, size, projection, {}};
  REQUIRE(shown.pick(pivot));
  CHECK(shown.pick(pivot)->approx({}));
  const InputRouteContext context{ViewMode::flight, size, size, &shown};
  const Vec2d delta{16, 8};
  const auto drag = route(
      router,
      context,
      {PointerEdge{PointerButton::left, pivot, true}, PointerMotion{pivot + delta, delta}}
  );
  REQUIRE(drag.camera.size() == 1);
  const auto &gesture = drag.camera.front();
  CHECK(gesture.view == ViewMode::map);
  camera.update(gesture.input, size.width, size.height, size.width, size.height);
  CHECK(camera.position_meters.approx(Vec2d{-delta.x, delta.y} / projection.pixels_per_meter));
  CHECK(camera.projection(size).pixels_per_meter == reference.pixels_per_meter);
}

TEST_CASE("Inset hover enters through the resting rectangle and holds through a map drag") {
  InputRouter router;
  const Viewport size{1280, 720};
  MapPresentation presentation;
  PresentedMap shown{presentation.viewport(size).value(), size, {size, 1.0}, {}};
  const InputRouteContext context{ViewMode::flight, size, size, &shown};
  const Vec2d resting{1000, 180};
  const Vec2d revealed{900, 180};
  const Vec2d outside{700, 180};

  CHECK_FALSE(route(router, context, {PointerMotion{revealed, {}}}).inset_hovered);
  CHECK(route(router, context, {PointerMotion{resting, {}}}).inset_hovered);
  presentation.advance(1.0, false, true);
  shown.viewport = presentation.viewport(size).value();
  CHECK(route(router, context, {PointerMotion{revealed, {}}}).inset_hovered);
  const auto drag = route(
      router,
      context,
      {PointerEdge{PointerButton::left, revealed, true}, PointerMotion{outside, outside - revealed}}
  );
  CHECK(drag.inset_hovered);
  REQUIRE(drag.camera.size() == 1);
  CHECK(drag.camera[0].view == ViewMode::map);
  CHECK_FALSE(
      route(router, context, {PointerEdge{PointerButton::left, outside, false}}).inset_hovered
  );
  CHECK_FALSE(route(router, context, {PointerMotion{revealed, {}}}).inset_hovered);
  CHECK(route(router, context, {PointerMotion{resting, {}}}).inset_hovered);
  CHECK_FALSE(route(router, context, {WindowInput::resized}).inset_hovered);
}

TEST_CASE("Inset label and marker actions use their clipped displayed hit records") {
  InputRouter router;
  auto shown = presented;
  const Focus body{std::string("Child")};
  shown.labels.push_back({body, {20, 60, 20, 32}, {}});
  auto context = flight;
  context.presented_map = &shown;

  const auto click = route(
      router,
      context,
      {PointerEdge{PointerButton::left, {10, 20}, true},
       PointerEdge{PointerButton::left, {10, 20}, false},
       KeyInput{InputKey::f, true},
       KeyInput{InputKey::t, true}}
  );
  CHECK(click.selection.hovered == MapLabelId{body});
  CHECK(click.selection.pinned == std::vector<MapLabelId>{body});
  CHECK(click.selection.target == body);
  REQUIRE(click.camera.size() == 1);
  CHECK(click.camera[0].view == ViewMode::map);
  CHECK(click.camera[0].focus == body);

  context.selection = click.selection;
  const auto outside =
      route(router, context, {PointerMotion{{9, 20}, {}}, KeyInput{InputKey::t, true}});
  CHECK_FALSE(outside.selection.hovered);
  CHECK(outside.selection.target == body);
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
  CHECK(throttle_rate(route(router, flight, {KeyInput{InputKey::w, true}})) == 1);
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
  CHECK(throttle_rate(editing) == 0);
  CHECK(editing.scheduler.warp_steps == 0);
  CHECK(editing.commands.empty());
  REQUIRE(editing.field.size() == 5);
  CHECK(std::get<TextInput>(editing.field[0]).text == "12.5");
  CHECK(std::get<KeyInput>(editing.field[1]).repeat);
  CHECK(throttle_rate(route(router, flight, {})) == 0);
}

TEST_CASE("Window focus loss cancels capture and clears held controls") {
  InputRouter router;
  const auto actions = route(
      router,
      flight,
      {KeyInput{InputKey::w, true},
       PointerEdge{PointerButton::left, {15, 20}, true},
       WindowInput::focus_lost,
       KeyInput{InputKey::w, true},
       KeyInput{InputKey::m, true},
       WindowInput::focus_gained,
       PointerEdge{PointerButton::left, {15, 20}, false}}
  );
  CHECK(actions.active == ViewMode::flight);
  CHECK(actions.invalidate_map);
  CHECK(throttle_rate(actions) == 0);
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
  const OrbitMarkerId exit{world::CraftId{2}, orbit::OriginId{1}, OrbitMarkerKind::soi_escape, 100};
  auto entry = exit;
  entry.origin_id = orbit::OriginId{2};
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
  const orbit::OriginId planet{1}, moon{2};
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
  entry.id.origin_id = planet;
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
  const orbit::OriginId planet{1}, moon{2};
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

TEST_CASE("Autosteer takes the E press and captures drag and hold input from its drawn layout") {
  using craft::AutoSteerMode;
  using world::CommandRouter;
  const auto id = static_cast<world::CraftId>(1);
  const Viewport logical{640, 240}, drawable{1280, 720};
  const auto grid = UiGrid::make(drawable).value();
  const AutoSteerDraw draw{
      id,
      {640, 360},
      std::numbers::pi / 2.0,
      true,
      AutoSteerMode::manual,
      {1, 0},
      {0, -1},
      {1, 0},
      AutoSteerPlacement::craft_center,
      Vec2d{1, 0},
  };
  AutoSteerPresentation presentation;
  const auto appearance = presentation.advance(true, {}, false, 0.25);
  const PresentedAutoSteer widget{
      logical, layout_auto_steer(draw, appearance, drawable, grid).value()
  };
  InputRouteContext context{ViewMode::flight, logical, drawable};
  context.pilot = widget.layout.craft;
  context.presented_auto_steer = &widget;
  InputRouter router;
  const auto toggle = route(
      router,
      context,
      {
          KeyInput{InputKey::e, true},
          KeyInput{InputKey::e, true, true},
          KeyInput{InputKey::e, false},
      }
  );
  REQUIRE(toggle.commands.size() == 1);
  CHECK(std::holds_alternative<world::ToggleAutoSteer>(toggle.commands.front()));

  const Vec2d handle{384, 120};
  CHECK(route(router, context, {PointerEdge{PointerButton::left, handle, true}}).commands.empty());
  const auto drag = route(router, context, {PointerMotion{{320, 160}, {-64, 40}}});
  CHECK(drag.camera.empty());
  CHECK(drag.auto_steer_dragging);
  REQUIRE(drag.commands.size() == 1);
  const auto aim = std::get<world::AimAutoSteer>(drag.commands.front());
  CHECK(aim.angle_rad == Catch::Approx(-std::numbers::pi / 2.0));
  const auto release =
      route(router, context, {PointerEdge{PointerButton::left, {320, 160}, false}});
  CHECK(release.picks.empty());
  CHECK_FALSE(release.auto_steer_dragging);

  const Vec2d prograde{320, 280.0 / 3.0};
  const auto hold = route(
      router,
      context,
      {
          PointerEdge{PointerButton::left, prograde, true},
          PointerEdge{PointerButton::left, prograde, false},
      }
  );
  CHECK(hold.camera.empty());
  CHECK(hold.picks.empty());
  REQUIRE(hold.commands.size() == 1);
  const auto selected = std::get<world::SelectAutoSteerHold>(hold.commands.front());
  CHECK(selected.mode == AutoSteerMode::prograde);
  CHECK(selected.angle_rad == Catch::Approx(std::numbers::pi / 2.0));

  const auto cross = grid.to_drawable(widget.layout.buttons.back().center);
  const Vec2d flight_maneuver{
      cross.x * logical.width / drawable.width, cross.y * logical.height / drawable.height
  };
  const auto burn = route(
      router,
      context,
      {PointerEdge{PointerButton::left, flight_maneuver, true},
       PointerEdge{PointerButton::left, flight_maneuver, false}}
  );
  REQUIRE(burn.commands.size() == 1);
  CHECK(
      std::get<world::SelectAutoSteerHold>(burn.commands.front()).mode == AutoSteerMode::maneuver
  );

  (void)route(router, context, {PointerEdge{PointerButton::left, handle, true}});
  const auto stale =
      route(router, context, {WindowInput::resized, PointerMotion{{320, 160}, {-64, 40}}});
  CHECK(stale.commands.empty());
  CHECK_FALSE(stale.auto_steer_dragging);
}

TEST_CASE("Only the pilot of the displayed craft can use its autosteer widget") {
  const auto subject = world::CraftId{1};
  const auto other = GENERATE(world::CraftId::invalid, world::CraftId{2});
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  const Viewport size{1280, 720};
  const auto grid = UiGrid::make(size).value();
  const AutoSteerDraw draw{
      subject,
      {640, 360},
      0,
      true,
      craft::AutoSteerMode::manual,
      {0, 1},
      {1, 0},
      {0, -1},
      AutoSteerPlacement::craft_center
  };
  const PresentedAutoSteer widget{size, layout_auto_steer(draw, {1.0}, size, grid).value()};
  const Vec2d handle = grid.to_drawable(widget.layout.buttons.front().center);
  const Vec2d hold = grid.to_drawable(widget.layout.buttons[1].center);
  const Vec2d delta{30, 30};
  PresentedMap map{MapViewport::full(size, size), size, {size, 2.0}, {}};
  map.subject = subject;
  InputRouteContext context{mode, size, size, mode == ViewMode::map ? &map : nullptr};
  context.presented_auto_steer = &widget;
  InputRouter router;
  const PointerEdge press{PointerButton::left, handle, true};
  const PointerMotion move{handle + delta, delta};
  const PointerEdge release{PointerButton::left, handle + delta, false};
  const PointerEdge press_hold{PointerButton::left, hold, true};
  const PointerEdge release_hold{PointerButton::left, hold, false};

  context.pilot = other;
  const auto denied = route(router, context, {press_hold, release_hold, press, move, release});
  CHECK(denied.commands.empty());
  CHECK(denied.camera.empty());
  CHECK(denied.picks.empty());
  CHECK_FALSE(denied.auto_steer_hovered);
  CHECK_FALSE(denied.auto_steer_dragging);

  context.pilot = subject;
  REQUIRE(route(router, context, {press, move}).auto_steer_dragging);
  context.pilot = other;
  const auto lost = route(router, context, {move, release});
  CHECK_FALSE(lost.auto_steer_dragging);
  CHECK(lost.commands.empty());

  context.pilot = subject;
  (void)route(router, context, {press_hold});
  context.pilot = other;
  CHECK(route(router, context, {release_hold}).commands.empty());
}

TEST_CASE("Full-map autosteer captures its buttons before map interactions") {
  using craft::AutoSteerMode;
  const auto id = static_cast<world::CraftId>(1);
  const Viewport drawable{1280, 720};
  const auto grid = UiGrid::make(drawable).value();
  AutoSteerDraw draw{
      id,
      {},
      0.0,
      true,
      AutoSteerMode::manual,
      {0, 1},
      {1, 0},
      {0, -1},
      AutoSteerPlacement::bottom_right,
  };
  PresentedAutoSteer widget{drawable, layout_auto_steer(draw, {1.0}, drawable, grid).value()};
  const Vec2d prograde = grid.to_drawable(widget.layout.buttons[1].center);
  const Vec2d handle = grid.to_drawable(widget.layout.buttons.front().center);
  PresentedMap full{
      MapViewport::full(drawable, drawable),
      drawable,
      {drawable, 2.0},
      {},
  };
  full.labels.push_back({
      Focus{std::string("Root")},
      {static_cast<int>(prograde.x) - 4, static_cast<int>(prograde.y) - 4, 8, 8},
      {},
  });

  InputRouteContext context{ViewMode::map, drawable, drawable, &full};
  context.pilot = widget.layout.craft;
  context.presented_auto_steer = &widget;
  InputRouter router;
  const auto select = route(
      router,
      context,
      {
          PointerWheel{prograde, 1},
          PointerEdge{PointerButton::left, prograde, true},
          PointerEdge{PointerButton::left, prograde, false},
      }
  );
  CHECK(select.camera.empty());
  CHECK(select.picks.empty());
  CHECK(select.selection.pinned.empty());
  CHECK_FALSE(select.selection.hovered);
  REQUIRE(select.commands.size() == 1);
  CHECK(std::holds_alternative<world::SelectAutoSteerHold>(select.commands.front()));

  draw.maneuver = draw.prograde;
  widget.layout = layout_auto_steer(draw, {1.0}, drawable, grid).value();
  const auto &cross = widget.layout.buttons.back();
  const auto &prograde_button = widget.layout.buttons[1];
  CHECK((cross.center - widget.layout.center).length() == Catch::Approx(40));
  CHECK(cross.center == prograde_button.center);
  CHECK(prograde_button.direction == Vec2d{1, 0});
  const auto maneuver = grid.to_drawable(cross.center);
  const auto burn = route(
      router,
      context,
      {PointerEdge{PointerButton::left, maneuver, true},
       PointerEdge{PointerButton::left, maneuver, false}}
  );
  REQUIRE(burn.commands.size() == 1);
  const auto held = std::get<world::SelectAutoSteerHold>(burn.commands.front());
  CHECK(held.mode == AutoSteerMode::maneuver);
  CHECK(held.angle_rad == Catch::Approx(-std::numbers::pi / 2));
  CHECK(burn.picks.empty());

  const auto drag = route(
      router,
      context,
      {
          PointerEdge{PointerButton::left, handle, true},
          PointerMotion{handle + Vec2d{-30, -30}, {-30, -30}},
      }
  );
  CHECK(drag.camera.empty());
  REQUIRE(drag.commands.size() == 1);
  CHECK(std::holds_alternative<world::AimAutoSteer>(drag.commands.front()));

  const auto switched = route(
      router,
      context,
      {
          KeyInput{InputKey::m, true},
          PointerMotion{handle, {30, 30}},
          PointerEdge{PointerButton::left, handle, false},
      }
  );
  CHECK(switched.active == ViewMode::flight);
  CHECK(switched.commands.empty());
  CHECK_FALSE(switched.auto_steer_dragging);

  auto inset = full;
  inset.viewport.destination = {800, 400, 450, 280};
  context.presented_map = &inset;
  const auto uncovered = route(
      router,
      context,
      {
          PointerEdge{PointerButton::left, prograde, true},
          PointerEdge{PointerButton::left, prograde, false},
      }
  );
  CHECK(uncovered.commands.empty());
  REQUIRE(uncovered.selection.pinned.size() == 1);
}

TEST_CASE("Map pilot requests use the displayed craft without changing focus or targeting") {
  const auto a = world::CraftId{1};
  const auto b = world::CraftId{2};
  auto frame = presented;
  frame.viewport = MapViewport::full({800, 600}, {800, 600});
  frame.logical = {400, 300};
  frame.subject = a;
  frame.labels = {
      {Focus{b}, {80, 80, 16, 16}, {}, Vec2d{88, 88}},
      {Focus{a}, {320, 320, 16, 16}, {}, Vec2d{328, 328}},
      {Focus{std::string{"Moon"}}, {640, 480, 16, 16}, {}, Vec2d{648, 488}}
  };
  InputRouteContext context{ViewMode::map, frame.logical, frame.viewport.drawable, &frame};
  context.pilot = a;
  InputRouter router;
  const KeyInput pilot{InputKey::p, true};
  const Vec2d neighbor{44, 44};
  const auto requested = route(router, context, {PointerMotion{neighbor, {}}, pilot});
  CHECK(requested.switch_to == b);
  CHECK(requested.camera.empty());
  CHECK_FALSE(requested.selection.target);
  CHECK_FALSE(route(router, context, {PointerMotion{{164, 164}, {}}, pilot}).switch_to);
  CHECK_FALSE(route(router, context, {PointerMotion{{324, 244}, {}}, pilot}).switch_to);
  context.selection.pinned = {Focus{b}};
  CHECK(route(router, context, {PointerMotion{{205, 125}, {}}, pilot}).switch_to == b);
  context.field_focused = true;
  CHECK_FALSE(route(router, context, {pilot}).switch_to);
  context.field_focused = false;
  const auto opened = route(router, context, {PointerEdge{PointerButton::right, neighbor, true}});
  REQUIRE(opened.context_menu);
  REQUIRE(opened.context_menu->rows.size() == 3);
  CHECK(opened.context_menu->rows.back().shortcut == InputKey::p);
  const auto grid = map_ui_grid(frame.viewport);
  REQUIRE(grid);
  const auto layout = opened.context_menu->layout(*grid, frame.labels);
  REQUIRE(layout);
  const auto &rect = layout->bounds;
  const auto click = grid->to_drawable({rect.x + 2.0, rect.y + rect.height - 2.0}) / 2;
  const auto clicked = route(
      router,
      context,
      {PointerEdge{PointerButton::left, click, true},
       PointerEdge{PointerButton::left, click, false}}
  );
  CHECK(clicked.switch_to == b);
  CHECK_FALSE(clicked.context_menu);
  CHECK(clicked.camera.empty());
  CHECK(clicked.picks.empty());
}

TEST_CASE("Map label shortcuts and context menus act on the same object") {
  const bool spacecraft = GENERATE(false, true);
  CAPTURE(spacecraft);
  const Focus first = spacecraft ? Focus{world::CraftId{1}} : Focus{std::string{"Kerbin"}};
  const Focus second = std::string{"Mun"};
  auto frame = presented;
  frame.viewport = MapViewport::full({800, 600}, {800, 600});
  frame.logical = {400, 300};
  frame.labels = {
      {first, {80, 80, 16, 16}, {100, 80, 48, 16}, Vec2d{88, 88}},
      {second, {650, 480, 16, 16}, {670, 480, 48, 16}, Vec2d{658, 488}}
  };
  const InputRouteContext context{ViewMode::map, frame.logical, frame.viewport.drawable, &frame};
  InputRouter router;

  const auto opened = route(router, context, {PointerEdge{PointerButton::right, {52, 42}, true}});
  REQUIRE(opened.context_menu);
  REQUIRE(opened.context_menu->rows.size() == 2);
  CHECK(opened.context_menu->rows[0].shortcut == InputKey::f);
  CHECK(opened.context_menu->rows[1].shortcut == InputKey::t);
  CHECK(opened.context_menu->rows[0].text == "[F] Focus");
  CHECK(opened.context_menu->rows[1].text == "[T] Target");
  const auto focused =
      route(router, context, {PointerMotion{{326, 242}, {}}, KeyInput{InputKey::f, true}});
  CHECK_FALSE(focused.context_menu);
  REQUIRE(focused.camera.size() == 1);
  CHECK(focused.camera.front().focus == first);

  const auto targeted = route(
      router,
      context,
      {PointerEdge{PointerButton::right, {42, 42}, true},
       PointerMotion{{326, 242}, {}},
       KeyInput{InputKey::t, true}}
  );
  CHECK(targeted.selection.target == first);
  CHECK_FALSE(targeted.context_menu);

  auto with_target = context;
  with_target.selection = targeted.selection;
  const auto reopened =
      route(router, with_target, {PointerEdge{PointerButton::right, {42, 42}, true}});
  REQUIRE(reopened.context_menu);
  CHECK(reopened.context_menu->rows[1].text == "[T] Clear target");
  const auto narrow_grid = UiGrid::make({200, 120});
  REQUIRE(narrow_grid);
  const auto wrapped = reopened.context_menu->layout(*narrow_grid, frame.labels);
  REQUIRE(wrapped);
  CHECK(wrapped->rows[1].extent.y == 2 * font7x9::line_height);
  const auto box = wrapped->bounds;
  CHECK(wrapped->row_at({double(box.x + 1), double(box.y + box.height - 1)}) == 1);
  const auto cleared = route(
      router,
      with_target,
      {PointerEdge{PointerButton::left, {46, 62}, true},
       PointerEdge{PointerButton::left, {46, 62}, false}}
  );
  CHECK_FALSE(cleared.context_menu);
  CHECK_FALSE(cleared.selection.target);
  CHECK(cleared.selection.pinned.empty());
  CHECK(cleared.picks.empty());
  CHECK(cleared.camera.empty());

  const auto hovered = route(
      router,
      context,
      {PointerMotion{{52, 42}, {}}, KeyInput{InputKey::f, true}, KeyInput{InputKey::t, true}}
  );
  CHECK_FALSE(hovered.context_menu);
  REQUIRE(hovered.camera.size() == 1);
  CHECK(hovered.camera.front().focus == first);
  CHECK(hovered.selection.target == first);
}

TEST_CASE("The visible planet disc can be focused when its icon and center are outside the crop") {
  const Focus planet = std::string{"Hamswell"};
  auto frame = presented;
  frame.viewport = {{800, 600}, {800, 600}, {460, 20, 320, 220}, {240, 190, 320, 220}};
  frame.logical = {400, 300};
  const MapBodyDisc disc{{220, 300}, 100};
  const auto anchor = frame.viewport.to_drawable_unclipped(disc.center_pixels);
  REQUIRE(anchor);
  CHECK_FALSE(frame.viewport.to_drawable(disc.center_pixels));
  frame.labels = {{planet, {}, {}, anchor, disc}};
  InputRouteContext context{ViewMode::flight, frame.logical, frame.viewport.drawable, &frame};
  context.pilot = world::CraftId{1};
  const Vec2d surface{250, 65};
  InputRouter router;

  SECTION("F uses the disc under the pointer") {
    for (const auto outside : {Vec2d{225, 65}, Vec2d{260, 105}}) {
      const auto missed =
          route(router, context, {PointerMotion{outside, {}}, KeyInput{InputKey::f, true}});
      CHECK(missed.camera.empty());
    }
    const auto focused =
        route(router, context, {PointerMotion{surface, {}}, KeyInput{InputKey::f, true}});
    REQUIRE(focused.camera.size() == 1);
    CHECK(focused.camera.front().view == ViewMode::map);
    CHECK(focused.camera.front().focus == planet);
  }

  SECTION("Right-click offers a single clickable Focus action") {
    const auto opened = route(router, context, {PointerEdge{PointerButton::right, surface, true}});
    REQUIRE(opened.context_menu);
    REQUIRE(opened.context_menu->rows.size() == 1);
    CHECK(opened.context_menu->rows.front().text == "[F] Focus");
    const auto grid = map_ui_grid(frame.viewport);
    REQUIRE(grid);
    const auto layout = opened.context_menu->layout(*grid, frame.labels);
    REQUIRE(layout);
    const auto click = grid->to_drawable({layout->bounds.x + 1.0, layout->bounds.y + 1.0}) / 2;
    const auto focused = route(
        router,
        context,
        {PointerEdge{PointerButton::left, click, true},
         PointerEdge{PointerButton::left, click, false}}
    );
    REQUIRE(focused.camera.size() == 1);
    CHECK(focused.camera.front().focus == planet);
    CHECK_FALSE(focused.context_menu);
    CHECK(focused.picks.empty());
  }

  SECTION("A craft symbol takes priority over the disc") {
    const Focus craft = static_cast<world::CraftId>(1);
    frame.labels.push_back({craft, {495, 125, 10, 10}, {}, Vec2d{500, 130}});
    const auto opened = route(router, context, {PointerEdge{PointerButton::right, surface, true}});
    REQUIRE(opened.context_menu);
    CHECK(opened.context_menu->label == MapLabelId{craft});
    REQUIRE(opened.context_menu->rows.size() == 2);
    const auto focused = route(router, context, {KeyInput{InputKey::f, true}});
    CHECK_FALSE(focused.context_menu);
    REQUIRE(focused.camera.size() == 1);
    CHECK(focused.camera.front().focus == craft);
  }
}

TEST_CASE("The minimap menu stays within its crop and lets outside input through") {
  const Focus first = std::string{"Kerbin"};
  const Focus second = std::string{"Mun"};
  auto frame = presented;
  frame.viewport = {{800, 600}, {800, 600}, {460, 20, 320, 220}, {240, 190, 320, 220}};
  frame.logical = {400, 300};
  frame.labels = {
      {first, {760, 220, 16, 16}, {700, 220, 48, 16}, Vec2d{768, 228}},
      {second, {470, 34, 16, 16}, {490, 34, 48, 16}, Vec2d{478, 42}}
  };
  InputRouteContext context{ViewMode::flight, frame.logical, frame.viewport.drawable, &frame};
  context.pilot = world::CraftId{1};
  InputRouter router;

  const auto opened = route(
      router,
      context,
      {PointerEdge{PointerButton::right, {381, 111}, true}, PointerMotion{{180, 190}, {}}}
  );
  REQUIRE(opened.context_menu);
  CHECK(opened.inset_hovered);
  const auto grid = map_ui_grid(frame.viewport);
  REQUIRE(grid);
  const auto layout = opened.context_menu->layout(*grid, frame.labels);
  REQUIRE(layout);
  CHECK(layout->bounds.x + layout->bounds.width == grid->extent.width);
  CHECK(layout->bounds.y + layout->bounds.height == grid->extent.height);

  const auto controls = route(
      router,
      context,
      {PointerWheel{{380, 110}, 1}, KeyInput{InputKey::w, true}, KeyInput{InputKey::escape, true}}
  );
  CHECK_FALSE(controls.context_menu);
  CHECK_FALSE(controls.scheduler.toggle_pause);
  CHECK(throttle_rate(controls) == 1);
  REQUIRE(controls.camera.size() == 1);
  CHECK(controls.camera.front().view == ViewMode::map);

  const auto replaced = route(
      router,
      context,
      {PointerEdge{PointerButton::right, {351, 111}, true},
       PointerEdge{PointerButton::right, {250, 20}, true},
       KeyInput{InputKey::f, true}}
  );
  REQUIRE(replaced.camera.size() == 1);
  CHECK(replaced.camera.front().focus == second);
  CHECK_FALSE(replaced.context_menu);

  const auto pinned = route(
      router,
      context,
      {PointerEdge{PointerButton::right, {381, 111}, true},
       PointerEdge{PointerButton::left, {236, 18}, true},
       PointerEdge{PointerButton::left, {236, 18}, false}}
  );
  CHECK_FALSE(pinned.context_menu);
  CHECK(pinned.selection.pinned == std::vector<MapLabelId>{second});
}

TEST_CASE("A context menu follows the presented label and keeps its moved rows clickable") {
  const Focus planet = std::string{"Mun"};
  auto frame = presented;
  frame.viewport = MapViewport::full({800, 600}, {800, 600});
  frame.logical = {400, 300};
  frame.labels = {{planet, {80, 80, 16, 16}, {100, 80, 48, 16}, Vec2d{88, 88}}};
  const InputRouteContext context{ViewMode::map, frame.logical, frame.viewport.drawable, &frame};
  const auto grid = map_ui_grid(frame.viewport);
  REQUIRE(grid);
  InputRouter router;

  const auto opened = route(router, context, {PointerEdge{PointerButton::right, {52, 42}, true}});
  REQUIRE(opened.context_menu);
  const auto initial = opened.context_menu->layout(*grid, frame.labels);
  REQUIRE(initial);
  CHECK(initial->bounds.x == 52);
  CHECK(initial->bounds.y == 42);

  const auto moved_camera = route(
      router,
      context,
      {PointerWheel{{260, 200}, 1},
       PointerEdge{PointerButton::left, {260, 200}, true},
       PointerMotion{{280, 220}, {20, 20}},
       PointerEdge{PointerButton::left, {280, 220}, false}}
  );
  REQUIRE(moved_camera.context_menu);
  REQUIRE(moved_camera.camera.size() == 2);
  CHECK(moved_camera.camera[0].input.zoom == 1);
  CHECK(moved_camera.camera[1].input.pan_x == 40);
  // Like a zoomed-offscreen label, this anchor can be presented without any pickable geometry.
  frame.labels = {{planet, {}, {}, Vec2d{-150, 228}}};
  const auto clamped = moved_camera.context_menu->layout(*grid, frame.labels);
  REQUIRE(clamped);
  CHECK(clamped->bounds.x == 0);
  CHECK(clamped->bounds.y == 112);

  frame.labels = {{planet, {360, 220, 16, 16}, {}, Vec2d{368, 228}}};
  const auto moved = moved_camera.context_menu->layout(*grid, frame.labels);
  REQUIRE(moved);
  CHECK(moved->bounds.x == 192);
  CHECK(moved->bounds.y == 112);
  const auto selected = route(
      router,
      context,
      {PointerEdge{PointerButton::left, {200, 132}, true},
       PointerEdge{PointerButton::left, {200, 132}, false}}
  );
  CHECK(selected.selection.target == planet);
  CHECK_FALSE(selected.context_menu);
  CHECK(selected.camera.empty());
  CHECK(selected.picks.empty());
}

TEST_CASE("keyboard actions resolve only while a pilot is bound and never follow view focus") {
  InputRouter router;
  InputRouteContext context{ViewMode::flight, {100, 60}, {200, 180}};
  const auto keys = {
      InputEvent{KeyInput{InputKey::z, true}},
      InputEvent{KeyInput{InputKey::e, true}},
      InputEvent{KeyInput{InputKey::w, true}}
  };
  // With no pilot bound, keyboard piloting resolves to nothing.
  const auto spectator = route(router, context, keys);
  CHECK(spectator.commands.empty());
  CHECK(spectator.pilot.empty());

  // With a pilot bound, Z is a full-throttle pilot action, W a throttle rate, and E an autosteer
  // toggle command. The router resolves the actions; the craft is supplied later by the session.
  context.pilot = world::CraftId{5};
  const auto a = route(router, context, keys);
  CHECK(throttle_set(a) == 1.0);
  CHECK(throttle_rate(a) == 1);
  REQUIRE(a.commands.size() == 1);
  CHECK(std::holds_alternative<world::ToggleAutoSteer>(a.commands.front()));

  context.pilot = world::CraftId{9};
  const auto b = route(router, context, {KeyInput{InputKey::x, true}});
  CHECK(throttle_set(b) == 0.0);
  CHECK(b.commands.empty());
  CHECK(route(router, context, {WindowInput::focus_lost}).release_pilot);
}
