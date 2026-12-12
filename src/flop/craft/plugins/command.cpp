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
  previous_error_.reset();
  integral_error_ = 0.0;
  if (enabled) set_auto_steer_target(current_angle_rad);
  else if (auto_steer_mode_ == AutoSteerMode::maneuver) set_auto_steer_mode(AutoSteerMode::manual);
}

void CommandPlugin::set_auto_steer_mode(AutoSteerMode mode) noexcept {
  auto_steer_mode_ = mode;
  hold_transition_.reset();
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

  auto &transition = *hold_transition_;
  transition.elapsed_sec = std::min(transition.elapsed_sec + real_dt_sec, hold_transition_sec);
  const double remaining = 1.0 - transition.elapsed_sec / hold_transition_sec;
  const double progress = 1.0 - remaining * remaining * remaining;
  set_auto_steer_target(transition.start_rad + transition.delta_rad * progress);
  if (transition.elapsed_sec == hold_transition_sec) hold_transition_.reset();
}

void CommandPlugin::track_maneuver_direction(std::optional<Vec2d> global_direction) noexcept {
  if (!auto_steer_enabled_ || auto_steer_mode_ != AutoSteerMode::maneuver) return;
  if (!global_direction || !is_finite(*global_direction) || *global_direction == Vec2d{}) {
    set_auto_steer_mode(AutoSteerMode::manual);
  } else if (!hold_transition_) {
    set_auto_steer_target(
        std::atan2(global_direction->y, global_direction->x) - std::numbers::pi / 2
    );
  }
}

void CommandPlugin::set_auto_steer_target(double angle_rad) noexcept {
  if (std::isfinite(angle_rad)) auto_steer_target_rad_ = wrap_angle(angle_rad);
}

void CommandPlugin::tick(CraftContext &ctx, const StepState &step) {
  if (!auto_steer_enabled_) return;

  if (!hold_transition_) {
    if (const auto direction = hold_direction(auto_steer_mode_, step)) {
      // The craft's nose points along local +Y at zero attitude.
      set_auto_steer_target(std::atan2(direction->y, direction->x) - std::numbers::pi / 2.0);
    }
  }
  if (step.pilot_locked) return;

  auto &control = ctx.control();
  if (control.manual_steering() != 0.0) return;

  const double torque = available_steering_torque(ctx);
  const double inertia = ctx.mass_properties().moment_of_inertia_kg_m2;
  if (!positive_finite(torque) || !positive_finite(inertia) || !positive_finite(step.dt_sec)) {
    control.set_automatic_steering(0.0);
    return;
  }

  const double error = shortest_angle_delta(ctx.newtonian().angle_rad(), auto_steer_target_rad_);
  const double previous = previous_error_.value_or(error);
  const double derivative = (error - previous) / step.dt_sec;
  const double pid = config_.kp * error + config_.ki * integral_error_ + config_.kd * derivative;
  const double output = (inertia / torque) * pid;
  if (!std::isfinite(output)) {
    control.set_automatic_steering(0.0);
    return;
  }
  control.set_automatic_steering(output);

  if (error * previous < 0.0) integral_error_ = 0.0;
  if (std::abs(control.steering()) < 1.0) integral_error_ += error * step.dt_sec;
  previous_error_ = error;
}

} // namespace flop::craft::plugin
