#include <algorithm>
#include <cmath>
#include <numbers>

#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"

namespace flop::craft::plugin {
namespace {

constexpr double hold_transition_sec = 0.1;

double available_steering_torque(const CraftContext &ctx) {
  double torque = 0.0;
  for (const auto &part : ctx.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      if (const auto *wheel = dynamic_cast<const ReactionWheelPlugin *>(plugin.get());
          wheel && wheel->enabled()) {
        torque += wheel->config().torque_newton_meters;
      }
    }
  }
  return torque;
}

std::optional<Vec2d> hold_direction(AutoSteerMode mode, const StepState &step) {
  if (mode == AutoSteerMode::manual || mode == AutoSteerMode::maneuver) return std::nullopt;

  const auto directions = auto_steer_directions(step.state.velocity, step.orbital_orientation);
  switch (mode) {
  case AutoSteerMode::manual:
  case AutoSteerMode::maneuver: return std::nullopt;
  case AutoSteerMode::prograde: return directions.prograde;
  case AutoSteerMode::retrograde: return -directions.prograde;
  case AutoSteerMode::radial_out: return directions.radial_out;
  case AutoSteerMode::radial_in: return -directions.radial_out;
  }
  return std::nullopt;
}

} // namespace

void CommandPlugin::set_auto_steer_enabled(bool enabled, double current_angle_rad) noexcept {
  if (!config_.auto_steerable || auto_steer_enabled_ == enabled) return;

  auto_steer_enabled_ = enabled;
  hold_transition_.reset();
  previous_target_.reset();
  previous_target_time_.reset();
  if (enabled) set_auto_steer_target(current_angle_rad);
  else if (auto_steer_mode_ == AutoSteerMode::maneuver) set_auto_steer_mode(AutoSteerMode::manual);
}

void CommandPlugin::set_auto_steer_mode(AutoSteerMode mode) noexcept {
  auto_steer_mode_ = mode;
  hold_transition_.reset();
  previous_target_.reset();
  previous_target_time_.reset();
}

void CommandPlugin::select_auto_steer_hold(AutoSteerMode mode, double angle_rad) noexcept {
  if (mode == auto_steer_mode_ || mode == AutoSteerMode::manual) {
    set_auto_steer_mode(AutoSteerMode::manual);
    return;
  }

  set_auto_steer_mode(mode);
  hold_transition_ = HoldTransition{
      auto_steer_target_rad_, shortest_angle_delta(auto_steer_target_rad_, wrap_angle(angle_rad))
  };
}

void CommandPlugin::advance_auto_steer(double real_dt_sec) noexcept {
  if (!hold_transition_ || !(real_dt_sec > 0.0)) return;

  previous_target_.reset();
  previous_target_time_.reset();
  auto &transition = *hold_transition_;
  transition.elapsed_sec = std::min(transition.elapsed_sec + real_dt_sec, hold_transition_sec);
  const double remaining = 1.0 - transition.elapsed_sec / hold_transition_sec;
  const double progress = 1.0 - remaining * remaining * remaining;
  auto_steer_target_rad_ = wrap_angle(transition.start_rad + transition.delta_rad * progress);
  if (transition.elapsed_sec == hold_transition_sec) hold_transition_.reset();
}

void CommandPlugin::track_maneuver_direction(std::optional<Vec2d> global_direction) noexcept {
  if (!auto_steer_enabled_ || auto_steer_mode_ != AutoSteerMode::maneuver) return;
  if (!global_direction || !is_finite(*global_direction) || *global_direction == Vec2d{}) {
    set_auto_steer_mode(AutoSteerMode::manual);
  } else if (!hold_transition_) {
    auto_steer_target_rad_ =
        wrap_angle(std::atan2(global_direction->y, global_direction->x) - std::numbers::pi / 2);
  }
}

void CommandPlugin::set_auto_steer_target(double angle_rad) noexcept {
  if (!std::isfinite(angle_rad)) return;
  auto_steer_target_rad_ = wrap_angle(angle_rad);
  previous_target_.reset();
  previous_target_time_.reset();
}

void CommandPlugin::tick(CraftContext &ctx, const StepState &step) {
  if (!auto_steer_enabled_) return;

  if (!hold_transition_) {
    if (const auto direction = hold_direction(auto_steer_mode_, step)) {
      // The craft's nose points along local +Y at zero attitude.
      auto_steer_target_rad_ =
          wrap_angle(std::atan2(direction->y, direction->x) - std::numbers::pi / 2.0);
    }
  }
  if (step.pilot_locked) {
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  auto &control = ctx.control();
  if (control.manual_steering() != 0.0) {
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  const double torque = available_steering_torque(ctx);
  const double inertia = ctx.mass_properties().moment_of_inertia_kg_m2;
  if (!positive_finite(torque) || !positive_finite(inertia) || !positive_finite(step.dt_sec)) {
    control.set_automatic_steering(0.0);
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  const double error = shortest_angle_delta(ctx.newtonian().angle_rad(), auto_steer_target_rad_);
  // Target samples are taken at simulation timestamps. Explicit retargets and
  // control handoffs clear history, so they cannot appear as a target spin.
  double target_rate = 0.0;
  const bool sampled_target = !hold_transition_ && auto_steer_mode_ != AutoSteerMode::manual &&
                              auto_steer_mode_ != AutoSteerMode::maneuver;
  if (sampled_target && previous_target_ && previous_target_time_) {
    const double elapsed = step.ut_sec - *previous_target_time_;
    if (positive_finite(elapsed)) {
      target_rate = shortest_angle_delta(*previous_target_, auto_steer_target_rad_) / elapsed;
    }
  }
  if (sampled_target) {
    previous_target_ = auto_steer_target_rad_;
    previous_target_time_ = step.ut_sec;
  } else {
    // Transition and maneuver targets are updated on render frames, not at
    // simulation timestamps; treating them as tick samples aliases their rate.
    previous_target_.reset();
    previous_target_time_.reset();
  }

  const double rate = ctx.newtonian().angular_velocity_rad_per_s() - target_rate;
  const double acceleration = torque / inertia;
  if (!std::isfinite(error) || !std::isfinite(rate) || !positive_finite(acceleration)) {
    control.set_automatic_steering(0.0);
    return;
  }

  // Beyond a half-turn of stopping distance, commit to detumbling: changing
  // shortest-angle signs must never make a fast spin accelerate again.
  const double stopping = rate * std::abs(rate) / (2.0 * acceleration);
  if (std::abs(stopping) >= std::numbers::pi) {
    control.set_automatic_steering(-std::copysign(1.0, rate));
    return;
  }

  // Bang-bang switching surface, softened close to capture. The rate feedback
  // prevents discrete ticks from repeatedly switching at full wheel torque.
  constexpr double capture_angle = 0.1;
  const double capture_rate = std::sqrt(2.0 * acceleration * capture_angle);
  double output;
  if (std::abs(error) < capture_angle && std::abs(rate) < capture_rate) {
    const double gain = std::min(acceleration / capture_angle, 0.25 / (step.dt_sec * step.dt_sec));
    const double damping = 2.0 * std::sqrt(gain);
    output = (gain * error - damping * rate) / acceleration;
  } else {
    // Start braking before the ideal switching boundary so the capture
    // controller enters with enough time to settle without crossing. The
    // extra tick accounts for the coast before the next control impulse.
    const double braking_distance = 2.0 * stopping + rate * step.dt_sec;
    output = std::copysign(1.0, error - braking_distance);
  }
  control.set_automatic_steering(output);
}

} // namespace flop::craft::plugin
