#include <limits>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/craft/control.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugins.hpp"

#include "support/stub_craft_context.hpp"
#include "support/stub_universe_context.hpp"

namespace {

flop::orbit::RefFrameManager frames() {
  return flop::orbit::RefFrameManager(
      {{"Hamswell", 8.82e13, {}, {}, std::numeric_limits<double>::infinity()}}
  );
}

flop::craft::CraftConfig basic_config() {
  return {
      "Test Craft",
      flop::craft::CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {2.7, -1000},
      {{"Pod", "pod_1", "Pod", {0, 0}, 0, {}}}
  };
}

std::vector<flop::craft::PartTypeConfig> basic_types() {
  return {{"Pod", "Pod", 800, true, {{"bottom", {0, -1}}}}};
}

} // namespace

TEST_CASE("CraftControl clamps throttle into [0, 1]") {
  flop::craft::CraftControl control;
  CHECK(control.throttle() == 0.0);

  control.set_throttle(0.5);
  CHECK(control.throttle() == 0.5);

  control.set_throttle(1.5);
  CHECK(control.throttle() == 1.0);

  control.set_throttle(-0.5);
  CHECK(control.throttle() == 0.0);
}

TEST_CASE("CraftControl clamps steering into [-1, 1]") {
  flop::craft::CraftControl control;
  CHECK(control.steering() == 0.0);

  control.set_steering(0.5);
  CHECK(control.steering() == 0.5);

  control.set_steering(1.5);
  CHECK(control.steering() == 1.0);

  control.set_steering(-1.5);
  CHECK(control.steering() == -1.0);
}

TEST_CASE("CraftControl integrates throttle and clamps the accumulation") {
  flop::craft::CraftControl control;

  control.integrate_throttle(0.4);
  CHECK(control.throttle() == 0.4);

  control.integrate_throttle(0.4);
  CHECK(control.throttle() == 0.8);

  // accumulation saturates at the upper bound rather than overshooting
  control.integrate_throttle(0.4);
  CHECK(control.throttle() == 1.0);

  // a negative rate backs the throttle down and saturates at zero
  control.integrate_throttle(-1.5);
  CHECK(control.throttle() == 0.0);
}

TEST_CASE("Craft exposes a control channel that starts neutral and round-trips writes") {
  auto config = basic_config();
  const flop::testing::StubUniverseContext context(frames());
  flop::craft::Craft craft(config, context, basic_types());

  CHECK(craft.control().throttle() == 0.0);
  CHECK(craft.control().steering() == 0.0);

  craft.control().set_throttle(0.5);
  CHECK(craft.control().throttle() == 0.5);

  // writes clamp at the boundary like any other control write
  craft.control().set_throttle(1.5);
  CHECK(craft.control().throttle() == 1.0);

  // the const accessor observes the same state
  const flop::craft::Craft &const_craft = craft;
  CHECK(const_craft.control().throttle() == 1.0);
}

TEST_CASE("StubCraftContext control() throws until wired and then returns the backing control") {
  flop::testing::StubCraftContext ctx;
  CHECK_THROWS_AS(ctx.control(), std::logic_error);

  flop::craft::CraftControl control;
  ctx.with_control(control);
  ctx.control().set_throttle(0.25);
  CHECK(control.throttle() == 0.25);
}

TEST_CASE("CommandPlugin leaves throttle and steering to the universe") {
  flop::craft::CraftControl control;
  flop::testing::StubCraftContext ctx;
  ctx.with_control(control);
  control.set_throttle(0.4);
  control.set_steering(-0.3);

  flop::craft::plugin::CommandPlugin command({}, true);
  command.set_auto_steer_enabled(true, 0.0);
  CHECK_FALSE(command.auto_steer_enabled());
  command.tick(ctx, {0.0, 1.0});

  CHECK(control.throttle() == 0.4);
  CHECK(control.steering() == -0.3);
}

TEST_CASE("CommandPlugin ticks in the control phase") {
  const flop::craft::plugin::CommandPlugin command({}, true);
  CHECK(command.tick_phase() == flop::craft::plugin::TickPhase::control);
}

TEST_CASE("Autosteer wraps attitude error and normalizes against enabled wheels") {
  using Catch::Approx;
  using namespace flop::craft;
  using namespace flop::craft::plugin;

  const flop::testing::StubUniverseContext context(frames());
  std::vector<Part> parts(1);
  auto &part = parts.front();
  part.plugins = {
      {"ReactionWheelPlugin", true, ReactionWheelConfig{40.0}, "first"},
      {"ReactionWheelPlugin", true, ReactionWheelConfig{60.0}, "second"},
      {"ReactionWheelPlugin", false, ReactionWheelConfig{80.0}, "disabled"},
  };
  part.install_plugins(context.resources(), 0);
  CraftControl control;
  control.set_throttle(0.4);
  CraftNewtonian newtonian;
  flop::testing::StubCraftContext ctx;
  ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(
      MassProperties{100.0, {0, 0}, 100.0}
  );

  CommandPlugin command(CommandConfig{true, 1.0, 0.0, 1.0}, true);
  CHECK_FALSE(command.auto_steer_enabled());
  command.set_auto_steer_enabled(true, newtonian.angle_rad());
  CHECK(command.auto_steer_target_rad() == newtonian.angle_rad());

  command.set_auto_steer_target(-0.2);
  command.tick(ctx, {0.0, 1.0});
  CHECK(control.steering() == Approx(-0.2));
  CHECK(control.throttle() == 0.4);

  control.set_steering(0.3);
  command.set_auto_steer_target(-0.8);
  command.tick(ctx, {1.0, 1.0});
  CHECK(control.steering() == 0.3);

  control.set_steering(0.0);
  command.set_auto_steer_target(-0.7);
  command.tick(ctx, {.ut_sec = 2.0, .dt_sec = 1.0, .pilot_locked = true});
  CHECK(control.steering() == 0.0);

  command.set_auto_steer_target(-0.1);
  command.tick(ctx, {2.5, 0.5});
  CHECK(control.steering() == Approx(0.1));

  command.set_auto_steer_enabled(false, 0.0);
  command.set_auto_steer_enabled(true, 0.0);
  command.set_auto_steer_target(0.2);
  command.tick(ctx, {3.0, 0.5});
  CHECK(control.steering() == Approx(0.2));

  part.find_plugin(PluginId("first"))->set_enabled(false);
  part.find_plugin(PluginId("second"))->set_enabled(false);
  command.tick(ctx, {3.5, 0.5});
  CHECK(control.steering() == 0.0);

  part.find_plugin(PluginId("first"))->set_enabled(true);
  ctx.with_mass_properties(MassProperties{100.0, {0, 0}, 0.0});
  command.tick(ctx, {4.0, 0.5});
  CHECK(control.steering() == 0.0);
}

TEST_CASE("Autosteer integral skips saturation and resets after crossing the target") {
  using Catch::Approx;
  using namespace flop::craft;
  using namespace flop::craft::plugin;

  const flop::testing::StubUniverseContext context(frames());
  std::vector<Part> parts(1);
  parts.front().plugins = {{"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}}};
  parts.front().install_plugins(context.resources(), 0);
  CraftControl control;
  CraftNewtonian newtonian;
  flop::testing::StubCraftContext ctx;
  ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(
      MassProperties{100.0, {0, 0}, 100.0}
  );

  CommandPlugin command(CommandConfig{true, 1.0, 1.0, 0.0}, true);
  command.set_auto_steer_enabled(true, 0.0);
  command.set_auto_steer_target(1.5);
  command.tick(ctx, {0.0, 1.0});
  CHECK(control.steering() == 1.0);

  command.set_auto_steer_target(0.25);
  command.tick(ctx, {1.0, 1.0});
  CHECK(control.steering() == Approx(0.25));

  command.set_auto_steer_target(-0.125);
  command.tick(ctx, {2.0, 1.0});
  CHECK(control.steering() == Approx(0.125));
  command.tick(ctx, {3.0, 1.0});
  CHECK(control.steering() == Approx(-0.25));
}

TEST_CASE("Orbital autosteer holds use the native velocity and signed orbit orientation") {
  using Catch::Approx;
  using flop::Vec2d;
  using flop::craft::AutoSteerMode;
  using namespace flop::craft::plugin;
  constexpr double pi = std::numbers::pi;

  CommandPlugin command(CommandConfig{true}, true);
  command.set_auto_steer_enabled(true, 0.0);
  StepState step{.ut_sec = 1.0, .dt_sec = 1.0, .pilot_locked = true};
  flop::testing::StubCraftContext ctx;
  const auto target_for = [&](AutoSteerMode mode, Vec2d velocity, int orientation) {
    step.state.velocity = velocity;
    step.orbital_orientation = orientation;
    command.set_auto_steer_mode(mode);
    command.tick(ctx, step);
    return command.auto_steer_target_rad();
  };

  CHECK(target_for(AutoSteerMode::prograde, {0, 2}, 1) == 0.0);
  CHECK(target_for(AutoSteerMode::retrograde, {0, 2}, 1) == Approx(pi));
  CHECK(target_for(AutoSteerMode::prograde, {0, -2}, -1) == Approx(pi));
  CHECK(target_for(AutoSteerMode::retrograde, {0, -2}, -1) == 0.0);
  CHECK(target_for(AutoSteerMode::radial_out, {0, 2}, 1) == Approx(1.5 * pi));
  CHECK(target_for(AutoSteerMode::radial_out, {0, -2}, -1) == Approx(1.5 * pi));
  CHECK(target_for(AutoSteerMode::radial_in, {0, 2}, 1) == Approx(0.5 * pi));
  CHECK(target_for(AutoSteerMode::radial_in, {2, 0}, 0) == Approx(pi));
  CHECK(target_for(AutoSteerMode::radial_out, {2, 0}, 0) == 0.0);
  CHECK(target_for(AutoSteerMode::radial_out, {}, 0) == 0.0);
  CHECK(target_for(AutoSteerMode::prograde, {}, 0) == Approx(1.5 * pi));
  CHECK(target_for(AutoSteerMode::manual, {0, 2}, 1) == Approx(1.5 * pi));
}
