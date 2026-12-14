#include <limits>
#include <numbers>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/craft/control.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"

#include "support/stub_craft_context.hpp"
#include "support/stub_universe_context.hpp"

namespace {

flop::orbit::OriginHierarchy origins() {
  return flop::orbit::OriginHierarchy(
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
  const flop::testing::StubUniverseContext context(origins());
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

TEST_CASE("Autosteer captures attitude and brakes sustained spins") {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  const flop::testing::StubUniverseContext context(origins());
  std::vector<Part> parts(1);
  parts.front().plugins = {{"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}}};
  parts.front().install_plugins(context.resources(), 0);
  const MassProperties mass{100.0, {0, 0}, 100.0};

  for (const double initial_rate : {-5.0, 0.0, 5.0}) {
    CraftControl control;
    CraftNewtonian newtonian(CraftAttitudeConfig{0.0, initial_rate * mass.moment_of_inertia_kg_m2});
    flop::testing::StubCraftContext ctx;
    ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(
        mass
    );
    CommandPlugin command(CommandConfig{true}, true);
    command.set_auto_steer_enabled(true, 0.0);
    command.set_auto_steer_target(1.0);
    flop::Vec2d velocity{};
    constexpr double dt = 0.01;
    for (int i = 0; i < 3000; ++i) {
      newtonian.coast(mass.moment_of_inertia_kg_m2, dt);
      control.reset_steering();
      command.tick(ctx, {i * dt, dt});
      if (initial_rate == 0.0) {
        CHECK(flop::shortest_angle_delta(newtonian.angle_rad(), 1.0) >= -1e-6);
      }
      if (initial_rate != 0.0 && std::abs(newtonian.angular_velocity_rad_per_s()) > 2.6) {
        CHECK(control.steering() * initial_rate < 0.0);
      }
      newtonian.apply_torque_at_part(0, 100.0 * control.steering());
      newtonian.apply_impulse(parts, mass, velocity, dt);
    }
    CHECK(std::abs(flop::shortest_angle_delta(newtonian.angle_rad(), 1.0)) < 0.01);
    CHECK(std::abs(newtonian.angular_velocity_rad_per_s()) < 0.01);
  }
}

TEST_CASE("Autosteer captures without overshoot at larger simulation steps") {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  const flop::testing::StubUniverseContext context(origins());
  std::vector<Part> parts(1);
  parts.front().plugins = {{"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}}};
  parts.front().install_plugins(context.resources(), 0);
  for (const double dt : {0.02, 0.1, 0.2, 0.4}) {
    for (const double inertia : {10.0, 100.0, 1000.0}) {
      INFO("dt=" << dt << " inertia=" << inertia);
      const MassProperties mass{100.0, {0, 0}, inertia};
      CraftControl control;
      CraftNewtonian newtonian;
      flop::testing::StubCraftContext ctx;
      ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(
          mass
      );
      CommandPlugin command(CommandConfig{true}, true);
      command.set_auto_steer_enabled(true, 0.0);
      command.set_auto_steer_target(1.0);
      flop::Vec2d velocity{};
      int previous_direction = 0;
      int rapid_reversals = 0;
      int last_direction_tick = -100;
      for (int i = 0; i < static_cast<int>(120.0 / dt); ++i) {
        newtonian.coast(inertia, dt);
        control.reset_steering();
        command.tick(ctx, {i * dt, dt});
        const int direction = control.steering() > 0.9 ? 1 : control.steering() < -0.9 ? -1 : 0;
        if (direction != 0) {
          if (previous_direction != 0 && direction != previous_direction) {
            if (i - last_direction_tick <= 2) ++rapid_reversals;
            last_direction_tick = i;
          } else if (previous_direction == 0) {
            last_direction_tick = i;
          }
          previous_direction = direction;
        }
        CHECK(flop::shortest_angle_delta(newtonian.angle_rad(), 1.0) >= -1e-6);
        newtonian.apply_torque_at_part(0, 100.0 * control.steering());
        newtonian.apply_impulse(parts, mass, velocity, dt);
      }
      CHECK(std::abs(flop::shortest_angle_delta(newtonian.angle_rad(), 1.0)) < 0.01);
      CHECK(std::abs(newtonian.angular_velocity_rad_per_s()) < 0.01);
      CHECK(rapid_reversals <= 1);
    }
  }
}

TEST_CASE("Autosteer replans committed braking after disturbances") {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  const flop::testing::StubUniverseContext context(origins());
  for (const int scenario : {0, 1, 2, 3, 4}) {
    INFO("scenario=" << scenario);
    std::vector<Part> parts(1);
    parts.front().plugins = {{"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}}};
    parts.front().install_plugins(context.resources(), 0);
    const MassProperties mass{100.0, {0, 0}, 100.0};
    CraftControl control;
    CraftNewtonian newtonian;
    flop::testing::StubCraftContext ctx;
    ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(
        mass
    );
    CommandPlugin command(CommandConfig{true}, true);
    command.set_auto_steer_enabled(true, 0.0);
    command.set_auto_steer_target(2.0);
    flop::Vec2d velocity{};
    constexpr double dt = 0.02;
    bool disturbed = false;
    bool recovered = false;
    int brake_ticks = 0;
    for (int i = 0; i < 500; ++i) {
      newtonian.coast(100.0, dt);
      control.reset_steering();
      command.tick(ctx, {i * dt, dt});
      const double steering = control.steering();
      newtonian.apply_torque_at_part(0, 100.0 * steering);
      if (!disturbed && steering == -1.0 && newtonian.angular_velocity_rad_per_s() > 0.5) {
        ++brake_ticks;
        if (brake_ticks < 3) {
          newtonian.apply_impulse(parts, mass, velocity, dt);
          continue;
        }
        disturbed = true;
        if (scenario == 0) {
          // Collision removes most of the spin, well before the target.
          newtonian.apply_torque_at_part(
              0, -0.8 * newtonian.angular_velocity_rad_per_s() * 100.0 / dt
          );
        } else if (scenario == 1) {
          // An external impulse reverses the spin.
          newtonian.apply_torque_at_part(
              0, -1.5 * newtonian.angular_velocity_rad_per_s() * 100.0 / dt
          );
        } else if (scenario == 2) {
          command.set_auto_steer_target(3.0);
        } else if (scenario == 3) {
          parts.front().installed_plugins().front()->set_enabled(false);
        } else {
          newtonian.apply_torque_at_part(
              0, 0.5 * newtonian.angular_velocity_rad_per_s() * 100.0 / dt
          );
        }
      } else if (disturbed) {
        if ((scenario == 0 || scenario == 1) && steering > 0.0) recovered = true;
        if (scenario == 2 && steering > 0.0) recovered = true;
        if (scenario == 3 && steering == 0.0) recovered = true;
        if (scenario == 4 && steering == -1.0) recovered = true;
      }
      newtonian.apply_impulse(parts, mass, velocity, dt);
      if (recovered) break;
    }
    CHECK(brake_ticks >= 3);
    CHECK(disturbed);
    CHECK(recovered);
  }
}

TEST_CASE("Autosteer follows a moving target across angle wrap and resets on handoff") {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  const flop::testing::StubUniverseContext context(origins());
  std::vector<Part> parts(1);
  parts.front().plugins = {{"ReactionWheelPlugin", true, ReactionWheelConfig{100.0}}};
  parts.front().install_plugins(context.resources(), 0);
  const MassProperties mass{100.0, {0, 0}, 100.0};
  CraftControl control;
  CraftNewtonian newtonian(CraftAttitudeConfig{6.0, 20.0});
  flop::testing::StubCraftContext ctx;
  ctx.with_parts(parts).with_control(control).with_newtonian(newtonian).with_mass_properties(mass);
  CommandPlugin command(CommandConfig{true}, true);
  command.set_auto_steer_enabled(true, 6.0);
  command.set_auto_steer_mode(AutoSteerMode::prograde);
  flop::Vec2d velocity{};
  constexpr double dt = 0.01;
  for (int i = 0; i < 1000; ++i) {
    const double target = 6.0 + 0.2 * i * dt;
    newtonian.coast(mass.moment_of_inertia_kg_m2, dt);
    control.reset_steering();
    StepState step{.ut_sec = i * dt, .dt_sec = dt};
    step.state.velocity = {
        std::cos(target + std::numbers::pi / 2), std::sin(target + std::numbers::pi / 2)
    };
    command.tick(ctx, step);
    newtonian.apply_torque_at_part(0, 100.0 * control.steering());
    newtonian.apply_impulse(parts, mass, velocity, dt);
  }
  CHECK(std::abs(flop::shortest_angle_delta(newtonian.angle_rad(), 6.0 + 0.2 * 9.99)) < 0.01);
  CHECK(newtonian.angular_velocity_rad_per_s() == Catch::Approx(0.2).margin(0.01));

  control.set_steering(0.5);
  command.tick(ctx, {.ut_sec = 10.0, .dt_sec = dt});
  CHECK(control.steering() == 0.5);
  control.set_steering(0.0);
  command.set_auto_steer_mode(AutoSteerMode::manual);
  command.set_auto_steer_target(newtonian.angle_rad());
  command.tick(ctx, {.ut_sec = 20.0, .dt_sec = dt});
  CHECK(control.steering() < 0.0);
  ctx.with_mass_properties(MassProperties{100.0, {0, 0}, 0.0});
  command.tick(ctx, {.ut_sec = 20.01, .dt_sec = dt});
  CHECK(control.steering() == 0.0);
  ctx.with_mass_properties(mass);
  parts.front().installed_plugins().front()->set_enabled(false);
  command.tick(ctx, {.ut_sec = 20.02, .dt_sec = dt});
  CHECK(control.steering() == 0.0);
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
