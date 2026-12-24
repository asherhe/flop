#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <tuple>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/view/announcement.hpp"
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

TEST_CASE("Pointer capture separates a click from a drag and rejects a stale map frame") {
  InputRouter router;
  const Vec2d point{25, 20};
  const auto expected = presented.pick(point);
  REQUIRE(expected);
  REQUIRE_FALSE(expected->approx(presented.camera_position_meters));
  const auto down = route(router, map, {PointerEdge{PointerButton::left, point, true}});
  CHECK(down.picks.empty());
  const auto click = route(router, map, {PointerEdge{PointerButton::left, point, false}});
  REQUIRE(click.picks.size() == 1);
  REQUIRE(click.picks.front().map_position_meters);
  CHECK(click.picks.front().map_position_meters->approx(*expected));
  CHECK(click.camera.empty());

  (void)route(router, map, {PointerEdge{PointerButton::left, {25, 20}, true}});
  const auto drag = route(
      router,
      map,
      {PointerWheel{{25, 20}, 2},
       PointerMotion{{29, 20}, {4, 0}},
       PointerEdge{PointerButton::left, {29, 20}, false}}
  );
  CHECK(drag.picks.empty());
  REQUIRE(drag.camera.size() == 2);
  CHECK(drag.camera[0].view == ViewMode::map);
  CHECK(drag.camera[0].input.zoom == 2);
  CHECK(drag.camera[1].view == ViewMode::map);
  CHECK(drag.camera[1].input.pan_x != 0);

  (void)route(router, map, {PointerEdge{PointerButton::left, {25, 20}, true}});
  const auto stale = route(
      router,
      map,
      {WindowInput::resized,
       PointerMotion{{35, 20}, {10, 0}},
       PointerEdge{PointerButton::left, {35, 20}, false},
       PointerWheel{{25, 20}, 1}}
  );
  CHECK(stale.invalidate_map);
  CHECK(stale.camera.empty());
  CHECK(stale.picks.empty());
  CHECK(route(router, map, {PointerWheel{{25, 20}, 1}}).camera.size() == 1);

  InputRouter outside;
  const auto captured = route(
      outside,
      flight,
      {PointerEdge{PointerButton::left, {15, 20}, true},
       WindowInput::mouse_leave,
       PointerWheel{{15, 20}, 2},
       WindowInput::mouse_enter,
       PointerWheel{{-1, 20}, 4},
       PointerWheel{{15, 20}, 1}}
  );
  REQUIRE(captured.camera.size() == 1);
  CHECK(captured.camera.front().input.zoom == 1);
  const auto rejected = route(
      router,
      map,
      {PointerEdge{PointerButton::left, {0, 0}, true},
       PointerEdge{PointerButton::left, {0, 0}, false}}
  );
  for (const auto &pick : rejected.picks)
    CHECK(pick.view != ViewMode::map);
}

TEST_CASE("Changing views preserves the captured drag owner and the bound pilot") {
  InputRouter router;
  const auto down = route(
      router, flight, {KeyInput{InputKey::w, true}, PointerEdge{PointerButton::left, {5, 5}, true}}
  );
  CHECK(throttle_rate(down) == 1);
  const auto switched =
      route(router, flight, {KeyInput{InputKey::m, true}, PointerMotion{{15, 15}, {10, 10}}});
  CHECK(switched.active == ViewMode::map);
  REQUIRE(switched.camera.size() == 1);
  CHECK(switched.camera.front().view == ViewMode::flight);
  CHECK(throttle_rate(switched) == 1);
  const auto release = route(
      router, map, {PointerEdge{PointerButton::left, {15, 15}, false}, KeyInput{InputKey::w, false}}
  );
  CHECK(release.picks.empty());
  CHECK(throttle_rate(release) == 0);

  InputRouter reverse;
  auto inset = flight;
  inset.presented_map = &presented;
  const auto captured = route(
      reverse,
      inset,
      {KeyInput{InputKey::w, true},
       PointerEdge{PointerButton::left, {25, 20}, true},
       KeyInput{InputKey::m, true},
       PointerMotion{{5, 20}, {-20, 0}}}
  );
  REQUIRE(captured.camera.size() == 1);
  CHECK(captured.camera.front().view == ViewMode::map);
  CHECK(throttle_rate(captured) == 1);
  auto full = map;
  const auto returned = route(
      reverse,
      full,
      {KeyInput{InputKey::m, true},
       PointerMotion{{0, 20}, {-5, 0}},
       PointerEdge{PointerButton::left, {0, 20}, false},
       KeyInput{InputKey::w, false}}
  );
  CHECK(returned.active == ViewMode::flight);
  REQUIRE(returned.camera.size() == 1);
  CHECK(returned.camera.front().view == ViewMode::map);
  CHECK(returned.picks.empty());
  CHECK(throttle_rate(returned) == 0);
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
  CHECK(editing.clear_pilot_input);
  CHECK(throttle_rate(editing) == 0);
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
       KeyInput{InputKey::z, true},
       PointerEdge{PointerButton::left, {15, 20}, true},
       WindowInput::focus_lost,
       KeyInput{InputKey::w, true},
       KeyInput{InputKey::m, true},
       WindowInput::focus_gained,
       PointerEdge{PointerButton::left, {15, 20}, false}}
  );
  CHECK(actions.active == ViewMode::flight);
  CHECK(actions.invalidate_map);
  CHECK(actions.clear_pilot_input);
  CHECK_FALSE(throttle_set(actions));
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
  CHECK_FALSE(click.camera.front().preserve_span);
  CHECK(click.selection.hovered == MapLabelId{body});
  CHECK(click.selection.pinned == std::vector<MapLabelId>{body});
  CHECK(click.selection.target == body);
  MapDrawData draw;
  draw.labels.push_back({body, "Child", {56, 76}});
  click.selection.update_names(draw);
  CHECK(draw.labels.front().state == MapNameState::target);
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

  // The captured craft wins over an overlapping body and remains the menu target
  // when the pointer moves away. Outside input still reaches the flight view.
  const Focus planet{std::string{"Hamswell"}};
  const Focus craft{world::CraftId{2}};
  auto inset = presented;
  inset.viewport = {{800, 600}, {800, 600}, {460, 20, 320, 220}, {240, 190, 320, 220}};
  inset.logical = {400, 300};
  const MapBodyDisc disc{{220, 300}, 100};
  const auto anchor = inset.viewport.to_drawable_unclipped(disc.center_pixels);
  REQUIRE(anchor);
  inset.labels = {{planet, {}, {}, anchor, disc}, {craft, {495, 125, 10, 10}, {}, Vec2d{500, 130}}};
  InputRouteContext inset_context{ViewMode::flight, inset.logical, inset.viewport.drawable, &inset};
  inset_context.pilot = world::CraftId{1};
  InputRouter menu_router;
  const auto opened =
      route(menu_router, inset_context, {PointerEdge{PointerButton::right, {250, 65}, true}});
  REQUIRE(opened.context_menu);
  CHECK(opened.context_menu->label == MapLabelId{craft});
  const auto target = route(
      menu_router, inset_context, {PointerMotion{{180, 190}, {}}, KeyInput{InputKey::t, true}}
  );
  CHECK(target.selection.target == craft);
  CHECK(target.commands.empty());
  const auto outside = route(menu_router, inset_context, {PointerWheel{{100, 190}, 1}});
  REQUIRE(outside.camera.size() == 1);
  CHECK(outside.camera.front().view == ViewMode::flight);
}

TEST_CASE("Forecast pins preserve identity only across an unambiguous refresh") {
  const world::CraftId craft{1};
  const orbit::OriginId planet{1}, moon{2};
  std::array<MapOrbitMarkerDraw, 3> markers{};
  markers[0].id = {craft, planet, OrbitMarkerKind::periapsis, 10};
  markers[0].ut_sec = 20;
  markers[0].forecast_interval = {10, 100};
  markers[0].recurring = true;
  markers[0].anchor_pixels = {20, 30};
  markers[1].id = {craft, moon, OrbitMarkerKind::soi_escape, 70};
  markers[1].id.crossing = SoiCrossing{moon, planet};
  markers[1].ut_sec = 70;
  markers[1].forecast_interval = {10, 70};
  markers[1].anchor_pixels = markers[0].anchor_pixels;
  markers[2] = markers[1];
  markers[2].id.origin_id = planet;
  markers[2].forecast_interval = {70, 100};
  MapMarkerTracker tracker;
  CHECK(tracker.update(markers, 10, craft, {}, {}).empty());
  const auto apsis_pin = pin_id(markers[0].id);
  const auto crossing_pin = pin_id(markers[1].id);
  CHECK(markers[1].id != markers[2].id);
  CHECK(crossing_pin == pin_id(markers[2].id));
  CHECK(apsis_pin != crossing_pin);
  markers[0].id.epoch = 25;
  markers[0].ut_sec = 35;
  markers[0].forecast_interval = {25, 110};
  for (auto *marker : {&markers[1], &markers[2]}) {
    marker->id.epoch = 75;
    marker->ut_sec = 75;
  }
  CHECK(tracker.update(markers, 25, craft, {}, {110}).empty());
  CHECK(pin_id(markers[0].id) == apsis_pin);
  CHECK(pin_id(markers[1].id) == crossing_pin);
  CHECK(pin_id(markers[2].id) == crossing_pin);

  std::array<MapOrbitMarkerDraw, 2> ambiguous{};
  ambiguous[0].id = {craft, planet, OrbitMarkerKind::soi_capture, 20};
  ambiguous[0].id.crossing = SoiCrossing{planet, moon};
  ambiguous[0].ut_sec = 20;
  ambiguous[0].forecast_interval = {0, 100};
  ambiguous[1] = ambiguous[0];
  ambiguous[1].ut_sec = 40;
  MapMarkerTracker other;
  CHECK(other.update(ambiguous, 0, craft, {}, {100}).empty());
  const auto first = ambiguous[0].id.event_serial;
  const auto second = ambiguous[1].id.event_serial;
  REQUIRE(first != second);
  ambiguous[0].ut_sec = 30;
  const auto retired = other.update(std::span{ambiguous}.first(1), 0, craft, {}, {100});
  REQUIRE(retired.size() == 2);
  CHECK(std::ranges::find(retired, first) != retired.end());
  CHECK(std::ranges::find(retired, second) != retired.end());
  CHECK(ambiguous[0].id.event_serial != first);
  CHECK(ambiguous[0].id.event_serial != second);
}

TEST_CASE("Autosteer exclusively consumes its controls in flight and map") {
  using craft::AutoSteerMode;
  const auto id = world::CraftId{1};
  const Viewport size{1280, 720};
  const auto grid = UiGrid::make(size).value();
  const AutoSteerDraw draw{
      id,
      {640, 360},
      std::numbers::pi / 2,
      true,
      AutoSteerMode::manual,
      {1, 0},
      {0, -1},
      {1, 0},
      AutoSteerPlacement::craft_center,
      Vec2d{1, 0}
  };
  const PresentedAutoSteer widget{size, layout_auto_steer(draw, {1.0}, size, grid).value()};
  const Vec2d handle = grid.to_drawable(widget.layout.buttons.front().center);
  const Vec2d hold = grid.to_drawable(widget.layout.buttons[1].center);
  PresentedMap shown{MapViewport::full(size, size), size, {size, 2.0}, {}};
  shown.labels.push_back(
      {Focus{std::string("Root")},
       {static_cast<int>(hold.x) - 4, static_cast<int>(hold.y) - 4, 8, 8},
       {}}
  );
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  InputRouteContext context{mode, size, size, mode == ViewMode::map ? &shown : nullptr};
  context.pilot = id;
  context.presented_auto_steer = &widget;
  InputRouter router;
  const auto toggle =
      route(router, context, {KeyInput{InputKey::e, true}, KeyInput{InputKey::e, false}});
  REQUIRE(toggle.commands.size() == 1);
  CHECK(
      std::holds_alternative<world::ToggleAutoSteer>(
          std::get<world::CraftCommand>(toggle.commands.front())
      )
  );
  const auto selected = route(
      router,
      context,
      {PointerEdge{PointerButton::left, hold, true}, PointerEdge{PointerButton::left, hold, false}}
  );
  REQUIRE(selected.commands.size() == 1);
  const auto action = std::get<world::SelectAutoSteerHold>(
      std::get<world::CraftCommand>(selected.commands.front())
  );
  CHECK(action.mode == AutoSteerMode::prograde);
  CHECK(selected.camera.empty());
  CHECK(selected.picks.empty());
  CHECK(selected.selection.pinned.empty());
  (void)route(router, context, {PointerEdge{PointerButton::left, handle, true}});
  const Vec2d aimed = grid.to_drawable(widget.layout.center + Vec2d{0, 40});
  const auto drag = route(router, context, {PointerMotion{aimed, aimed - handle}});
  REQUIRE(drag.commands.size() == 1);
  const auto aim =
      std::get<world::AimAutoSteer>(std::get<world::CraftCommand>(drag.commands.front()));
  CHECK(aim.angle_rad == Catch::Approx(-std::numbers::pi / 2));
  CHECK(drag.auto_steer_dragging);
  CHECK(drag.camera.empty());
  CHECK(drag.picks.empty());
  const auto release = route(router, context, {PointerEdge{PointerButton::left, aimed, false}});
  CHECK_FALSE(release.auto_steer_dragging);
  CHECK(release.picks.empty());
  const auto unclaimed = route(router, context, {PointerWheel{{10, 10}, 1}});
  REQUIRE(unclaimed.camera.size() == 1);
  CHECK(unclaimed.camera.front().view == mode);
}

TEST_CASE("Only the pilot of the displayed craft can use its autosteer widget") {
  const auto subject = world::CraftId{1};
  const auto other = world::CraftId{2};
  const auto mode = ViewMode::map;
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
  const Focus target{std::string{"Moon"}};
  context.selection.target = target;
  context.selection.pinned = {target};
  InputRouter router;
  const KeyInput pilot{InputKey::p, true};
  const Vec2d neighbor{44, 44};
  const auto requested = route(router, context, {PointerMotion{neighbor, {}}, pilot});
  CHECK(requested.switch_to == b);
  CHECK(requested.camera.empty());
  CHECK(requested.selection.target == target);
  CHECK(requested.selection.pinned == std::vector<MapLabelId>{target});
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

TEST_CASE("keyboard actions resolve only while a pilot is bound and never follow view focus") {
  InputRouter router;
  InputRouteContext context{ViewMode::flight, {100, 60}, {200, 180}};
  const auto keys = {
      InputEvent{KeyInput{InputKey::z, true}},
      InputEvent{KeyInput{InputKey::e, true}},
      InputEvent{KeyInput{InputKey::e, false}},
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
  CHECK(
      std::holds_alternative<world::ToggleAutoSteer>(
          std::get<world::CraftCommand>(a.commands.front())
      )
  );

  context.pilot = world::CraftId{9};
  const auto b = route(router, context, {KeyInput{InputKey::x, true}});
  CHECK(throttle_set(b) == 0.0);
  CHECK(b.commands.empty());
  CHECK(route(router, context, {WindowInput::focus_lost}).clear_pilot_input);
}


TEST_CASE("Autosteer tap resolves on release without entering aim") {
  InputRouter router;
  auto context = flight;
  const auto down = route(router, context, {KeyInput{InputKey::e, true}});
  CHECK(down.commands.empty());
  REQUIRE(down.auto_steer_aim.size() == 1);
  CHECK(std::holds_alternative<ShowAutoSteerAim>(down.auto_steer_aim[0]));
  context.real_elapsed = input::gesture_hold_threshold_sec / 2;
  const auto up = route(router, context, {KeyInput{InputKey::e, false}});
  REQUIRE(up.commands.size() == 1);
  CHECK(
      std::holds_alternative<world::ToggleAutoSteer>(std::get<world::CraftCommand>(up.commands[0]))
  );
  REQUIRE(up.auto_steer_aim.size() == 1);
  CHECK(std::holds_alternative<CancelAutoSteerAim>(up.auto_steer_aim[0]));
}

TEST_CASE("Autosteer aim follows the pointer relative to the pilot in both views") {
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  const bool by_motion = GENERATE(false, true);
  const Viewport logical{100, 60}, drawable{200, 180};
  PresentedMap shown{MapViewport::full(drawable, drawable), logical, {drawable, 2.0}, {}};
  InputRouteContext context{mode, logical, drawable, mode == ViewMode::map ? &shown : nullptr};
  context.pilot = world::CraftId{1};
  context.pilot_pixels = Vec2d{80, 90};
  context.camera_orientation_rad = 0.3;
  context.pointer_position = Vec2d{60, 20};
  InputRouter router;
  const auto down = route(router, context, {KeyInput{InputKey::e, true}});
  CHECK(down.commands.empty());
  REQUIRE(down.auto_steer_aim.size() == 1);
  CHECK(std::holds_alternative<ShowAutoSteerAim>(down.auto_steer_aim[0]));
  RoutedInput held;
  if (by_motion) {
    const auto slight = route(router, context, {PointerMotion{{65, 17.5}, {5, -2.5}}});
    CHECK(slight.auto_steer_aim.empty());
    CHECK(slight.commands.empty());
    held = route(router, context, {PointerMotion{{80, 10}, {15, -7.5}}});
  } else {
    context.real_elapsed = input::gesture_hold_threshold_sec;
    held = route(router, context, {});
  }
  REQUIRE(held.auto_steer_aim.size() == 1);
  const auto begin = std::get<BeginAutoSteerAim>(held.auto_steer_aim[0]);
  CHECK(begin.angle_rad == Catch::Approx(std::atan2(30.0, 40.0) + 0.3 - std::numbers::pi / 2));
  REQUIRE(held.commands.size() == 1);
  CHECK(
      std::get<world::BeginAutoSteerAim>(std::get<world::CraftCommand>(held.commands[0]))
          .angle_rad == Catch::Approx(begin.angle_rad)
  );
  context.real_elapsed = 0;
  CHECK(route(router, context, {}).commands.empty());
  const auto moved = route(router, context, {PointerMotion{{50, 40}, {-10, 20}}});
  REQUIRE(moved.auto_steer_aim.size() == 1);
  const auto direction = std::get<SetAutoSteerAimDirection>(moved.auto_steer_aim[0]);
  const double expected = std::atan2(-30.0, 20.0) + 0.3 - std::numbers::pi / 2;
  CHECK(direction.angle_rad == Catch::Approx(expected));
  REQUIRE(moved.commands.size() == 1);
  CHECK(
      std::get<world::AimAutoSteer>(std::get<world::CraftCommand>(moved.commands[0])).angle_rad ==
      Catch::Approx(expected)
  );
  const auto released = route(router, context, {KeyInput{InputKey::e, false}});
  REQUIRE(released.commands.size() == 1);
  const auto &command = std::get<world::CraftCommand>(released.commands[0]);
  CHECK(std::get<world::CommitAutoSteerAim>(command).angle_rad == Catch::Approx(expected));
  REQUIRE(released.auto_steer_aim.size() == 1);
  CHECK(std::holds_alternative<world::CommitAutoSteerAim>(released.auto_steer_aim[0]));
}

TEST_CASE("Autosteer aim cancellation consumes escape or right click and restores the target") {
  const bool escape = GENERATE(true, false);
  const bool confirmed = GENERATE(true, false);
  InputRouter router;
  auto context = flight;
  context.pilot_pixels = Vec2d{80, 90};
  (void)route(router, context, {PointerMotion{{60, 20}, {}}, KeyInput{InputKey::e, true}});
  if (confirmed) {
    context.real_elapsed = input::gesture_hold_threshold_sec;
    REQUIRE(route(router, context, {}).commands.size() == 1);
    context.real_elapsed = 0;
  }
  const auto cancelled =
      escape ? route(router, context, {KeyInput{InputKey::escape, true}})
             : route(router, context, {PointerEdge{PointerButton::right, {60, 20}, true}});
  REQUIRE(cancelled.auto_steer_aim.size() == 1);
  CHECK(std::holds_alternative<CancelAutoSteerAim>(cancelled.auto_steer_aim[0]));
  if (confirmed) {
    REQUIRE(cancelled.commands.size() == 1);
    CHECK(
        std::holds_alternative<world::CancelAutoSteerAim>(
            std::get<world::CraftCommand>(cancelled.commands[0])
        )
    );
  } else CHECK(cancelled.commands.empty());
  CHECK_FALSE(cancelled.toggle_pause);
  const auto release = route(router, context, {KeyInput{InputKey::e, false}});
  CHECK(release.commands.empty());
  CHECK(release.auto_steer_aim.empty());
}

TEST_CASE("Autosteer gesture ends on focus loss, view switch and widget consumption") {
  const int scenario = GENERATE(0, 1, 2);
  InputRouter router;
  auto context = flight;
  context.pilot_pixels = Vec2d{80, 90};
  if (scenario == 2) context.field_focused = true;
  (void)route(router, context, {PointerMotion{{60, 20}, {}}, KeyInput{InputKey::e, true}});
  context.real_elapsed = input::gesture_hold_threshold_sec;
  const auto held = route(router, context, {});
  if (scenario == 2) CHECK(held.commands.empty());
  else REQUIRE(held.commands.size() == 1);
  context.real_elapsed = 0;
  if (scenario == 0) {
    const auto lost = route(router, context, {WindowInput::focus_lost});
    REQUIRE(lost.auto_steer_aim.size() == 1);
    CHECK(std::holds_alternative<CancelAutoSteerAim>(lost.auto_steer_aim[0]));
    (void)route(router, context, {WindowInput::focus_gained});
  } else if (scenario == 1) {
    const auto switched = route(router, context, {KeyInput{InputKey::m, true}});
    REQUIRE(switched.auto_steer_aim.size() == 1);
    CHECK(std::holds_alternative<CancelAutoSteerAim>(switched.auto_steer_aim[0]));
    context.active = ViewMode::map;
  } else {
    context.field_focused = false;
  }
  CHECK(route(router, context, {KeyInput{InputKey::e, false}}).commands.empty());
}

TEST_CASE("Refocus routes a single press to the active view and respects text focus") {
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  InputRouter router;
  auto context = mode == ViewMode::flight ? flight : map;
  const auto result = route(
      router,
      context,
      {KeyInput{InputKey::f, true}, KeyInput{InputKey::f, true, true}, KeyInput{InputKey::f, false}}
  );
  REQUIRE(result.camera.size() == 1);
  CHECK(result.camera[0].view == mode);
  CHECK(result.camera[0].focus == Focus{context.pilot});
  CHECK(result.camera[0].preserve_span);
  context.field_focused = true;
  CHECK(route(router, context, {KeyInput{InputKey::f, true}}).camera.empty());
  context.field_focused = false;
  context.pilot = world::CraftId::invalid;
  CHECK(route(router, context, {KeyInput{InputKey::f, true}}).camera.empty());
}

TEST_CASE("Map focus takes precedence over craft refocus in the same input batch") {
  InputRouter router;
  auto shown = presented;
  const Focus body{std::string("Child")};
  shown.labels.push_back({body, {40, 60, 32, 32}, {}});
  auto context = map;
  context.presented_map = &shown;
  const auto result = route(
      router,
      context,
      {KeyInput{InputKey::f, true}, PointerMotion{{20, 20}, {}}, KeyInput{InputKey::f, true}}
  );
  REQUIRE(result.camera.size() == 1);
  CHECK(result.camera.front().focus == body);
  CHECK_FALSE(result.camera.front().preserve_span);
}

TEST_CASE("V routes a camera view cycle only for an unconsumed press") {
  InputRouter router;
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  auto context = mode == ViewMode::flight ? flight : map;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State camera{std::string{"Root"}};
  camera.offset = {1000, 0};
  using camera::Reference;
  for (const auto expected :
       {Reference::surface, mode == ViewMode::flight ? Reference::craft : Reference::free}) {
    const auto routed = route(router, context, {KeyInput{InputKey::v, true}});
    REQUIRE(routed.camera.size() == 1);
    CHECK(routed.camera.front().view == mode);
    REQUIRE(routed.camera.front().cycle_view);
    const double previous = camera.orientation_rad;
    camera.cycle_reference(routed.camera.front().view, world);
    CHECK(camera.reference() == expected);
    CHECK(camera.orientation_rad == previous);
    camera.advance_focus(0.125, world);
    CHECK(camera.orientation_rad != previous);
    camera.advance_focus(0.125, world);
    CHECK(route(router, context, {KeyInput{InputKey::v, true, true}}).camera.empty());
    CHECK(route(router, context, {KeyInput{InputKey::v, false}}).camera.empty());
  }
  if (mode == ViewMode::flight) {
    const auto routed = route(router, context, {KeyInput{InputKey::v, true}});
    REQUIRE(routed.camera.size() == 1);
    camera.cycle_reference(routed.camera.front().view, world);
    CHECK(camera.reference() == Reference::free);
  }
  context.field_focused = true;
  const auto typed = route(router, context, {KeyInput{InputKey::v, true}});
  CHECK(typed.camera.empty());
  CHECK(typed.field.size() == 1);
}

TEST_CASE("V targets the minimap camera under the pointer") {
  InputRouter router;
  auto context = flight;
  context.presented_map = &presented;
  world::Universe world({.bodies = {{"Root", 1000, 1, 100, {}}}});
  camera::State flight_camera{std::string{"Root"}};
  camera::State map_camera{std::string{"Root"}};
  using camera::Reference;
  Announcement announcement;
  const auto apply = [&](const RoutedInput &input,
                         std::initializer_list<std::string_view> expected) {
    REQUIRE(input.camera.size() == expected.size());
    auto text = expected.begin();
    for (const auto &gesture : input.camera) {
      REQUIRE(gesture.cycle_view);
      auto &camera = gesture.view == ViewMode::map ? map_camera : flight_camera;
      const auto message = gesture.apply_reference(camera, world);
      REQUIRE(message);
      announcement.show(std::string(*message));
      CHECK(announcement.draw().text == *text++);
    }
  };

  const auto inside = route(
      router,
      context,
      {PointerMotion{{25, 20}, {}},
       KeyInput{InputKey::v, true},
       KeyInput{InputKey::v, true},
       KeyInput{InputKey::v, true}}
  );
  REQUIRE(inside.camera.size() == 3);
  for (const auto &gesture : inside.camera)
    CHECK(gesture.view == ViewMode::map);
  apply(inside, {"Surface view", "Free view", "Surface view"});
  CHECK(map_camera.reference() == Reference::surface);
  CHECK(flight_camera.reference() == Reference::free);

  const auto outside = route(
      router,
      context,
      {PointerMotion{{1, 1}, {}},
       KeyInput{InputKey::v, true},
       KeyInput{InputKey::v, true},
       KeyInput{InputKey::v, true}}
  );
  REQUIRE(outside.camera.size() == 3);
  for (const auto &gesture : outside.camera)
    CHECK(gesture.view == ViewMode::flight);
  apply(outside, {"Surface view", "Craft view", "Free view"});
  CHECK(flight_camera.reference() == Reference::free);
  CHECK(map_camera.reference() == Reference::surface);

  context.field_focused = true;
  const auto consumed =
      route(router, context, {PointerMotion{{25, 20}, {}}, KeyInput{InputKey::v, true}});
  CHECK(consumed.camera.empty());
  REQUIRE(consumed.field.size() == 1);
  CHECK(announcement.draw().text == "Free view");
  CHECK(map_camera.reference() == Reference::surface);
  CHECK(flight_camera.reference() == Reference::free);
}

TEST_CASE("Refocus follows the pointer into the minimap without bypassing to flight") {
  // In flight with the pointer over the inset, F is a view-targeted command that must act on
  // the hovered map. It never emits a flight-targeted gesture, so the refocus cannot land
  // invisibly in the active view the user was not aiming at.
  InputRouter router;
  auto context = flight;
  context.presented_map = &presented;
  const auto hovered =
      route(router, context, {PointerMotion{{25, 20}, {}}, KeyInput{InputKey::f, true}});
  REQUIRE(hovered.camera.size() == 1);
  CHECK(hovered.camera.front().view == ViewMode::map);
  CHECK(hovered.camera.front().focus == Focus{context.pilot});
  CHECK(hovered.camera.front().preserve_span);

  // With the pointer outside every view, the same key refocuses the active flight view.
  const auto away =
      route(router, context, {PointerMotion{{1, 1}, {}}, KeyInput{InputKey::f, true}});
  REQUIRE(away.camera.size() == 1);
  CHECK(away.camera.front().view == ViewMode::flight);
  CHECK(away.camera.front().focus == Focus{context.pilot});
}

TEST_CASE("Global piloting keys ignore the hovered minimap and act on the craft") {
  // Throttle and steering are global: resting the pointer on the inset must not block them,
  // or the craft would feel unresponsive while the cursor is parked over the map.
  InputRouter router;
  auto context = flight;
  context.presented_map = &presented;
  const auto held = route(
      router,
      context,
      {PointerMotion{{25, 20}, {}}, KeyInput{InputKey::w, true}, KeyInput{InputKey::a, true}}
  );
  CHECK(throttle_rate(held) == 1);
  CHECK(steering(held) == 1);
  CHECK(held.camera.empty());
}

TEST_CASE("A map-only key does nothing when flight is the target") {
  // The maneuver shortcut (N) is map-only. With flight targeted and no maneuver editor to consume
  // it, routing blocks the key rather than letting it reach any flight dispatch.
  InputRouter router;
  const auto blocked = route(router, flight, {KeyInput{InputKey::n, true}});
  CHECK(blocked.commands.empty());
  CHECK(blocked.camera.empty());
  CHECK(blocked.picks.empty());
  CHECK_FALSE(blocked.switch_to);
  CHECK(blocked.pilot.size() == 2); // the per-frame throttle-rate and steering levels only
}

TEST_CASE("HUD reference and autosteer controls capture clicks and hover") {
  const Viewport size{1280, 720};
  const auto id = world::CraftId{1};
  HudDrawData hud;
  hud.velocity_reference_text = hud.text.size();
  hud.text.push_back({"SURF", HudAnchor::bottom_right, {-100, -8}});
  hud.altitude_reference_text = hud.text.size();
  hud.text.push_back({"ASL", HudAnchor::bottom_right, {-100, -22}});
  hud.auto_steer_status_text = hud.text.size();
  hud.text.push_back({"AUTO\nOFF", HudAnchor::bottom_center, {116, -8}});
  const auto shown = layout_hud_controls(hud, id, size, size);
  REQUIRE(shown);
  REQUIRE(shown->velocity_reference);
  REQUIRE(shown->altitude_reference);
  REQUIRE(shown->auto_steer);
  const std::array buttons{
      *shown->velocity_reference, *shown->altitude_reference, *shown->auto_steer
  };
  const auto point = [&](std::size_t index) {
    return shown->grid.to_drawable(buttons[index].position + Vec2d{2, 2});
  };
  const auto mode = GENERATE(ViewMode::flight, ViewMode::map);
  PresentedMap map_frame{MapViewport::full(size, size), size, {size, 2.0}, {}};
  InputRouteContext context{mode, size, size, mode == ViewMode::map ? &map_frame : nullptr};
  context.pilot = id;
  context.presented_hud_controls = &*shown;
  InputRouter router;
  for (std::size_t i = 0; i < buttons.size(); ++i) {
    const auto pos = point(i);
    const auto hover = route(router, context, {PointerMotion{pos, {0, 0}}});
    CHECK(hover.hud_control_hovered == buttons[i].control);
    const auto click = route(
        router,
        context,
        {
            PointerEdge{PointerButton::left, pos, true},
            PointerEdge{PointerButton::left, pos, false},
        }
    );
    REQUIRE(click.commands.size() == 1);
    const auto &command = std::get<world::CraftCommand>(click.commands.front());
    if (i == 0) CHECK(std::holds_alternative<world::ToggleVelocityReference>(command));
    else if (i == 1) CHECK(std::holds_alternative<world::ToggleAltitudeReference>(command));
    else CHECK(std::holds_alternative<world::ToggleAutoSteer>(command));
    CHECK(click.picks.empty());
    CHECK(click.camera.empty());
  }
  const auto pos = point(0);
  const auto dragged = route(
      router,
      context,
      {
          PointerEdge{PointerButton::left, pos, true},
          PointerMotion{pos + Vec2d{20, 0}, {20, 0}},
          PointerEdge{PointerButton::left, pos + Vec2d{20, 0}, false},
      }
  );
  CHECK(dragged.commands.empty());
  CHECK(dragged.picks.empty());
  CHECK(dragged.camera.empty());
  const auto edge =
      shown->grid.to_drawable(buttons[0].position + Vec2d{buttons[0].extent.x - 0.25, 2});
  const auto released_outside = route(
      router,
      context,
      {PointerEdge{PointerButton::left, edge, true},
       PointerEdge{PointerButton::left, edge + Vec2d{1, 0}, false}}
  );
  CHECK(released_outside.commands.empty());
  (void)route(router, context, {PointerEdge{PointerButton::left, pos, true}});
  auto resized = context;
  resized.drawable.width += 2;
  const auto stale = route(router, resized, {PointerEdge{PointerButton::left, pos, false}});
  CHECK(stale.commands.empty());
  context.pilot = world::CraftId{2};
  const auto spectator = route(
      router,
      context,
      {
          PointerEdge{PointerButton::left, pos, true},
          PointerEdge{PointerButton::left, pos, false},
      }
  );
  CHECK(spectator.commands.empty());
  CHECK(spectator.picks.empty());
}

TEST_CASE("Space delivers one global stage command for a key press") {
  InputRouter router;
  const auto staged = route(
      router,
      map,
      {
          KeyInput{InputKey::space, true, false},
          KeyInput{InputKey::space, true, true},
          KeyInput{InputKey::space, false, false},
      }
  );
  REQUIRE(staged.commands.size() == 1);
  const auto *command = std::get_if<world::CraftCommand>(&staged.commands.front());
  REQUIRE(command);
  CHECK(std::holds_alternative<world::ActivateStage>(*command));
}
