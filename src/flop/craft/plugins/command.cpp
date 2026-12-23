#include <algorithm>
#include <cmath>
#include <numbers>

#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"

namespace flop::craft::plugin {
namespace {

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

  const auto velocity =
      step.steering_reference ? step.steering_reference->velocity : step.state.velocity;
  const auto orientation = step.steering_reference
                               ? orbit::orbital_orientation(*step.steering_reference)
                               : step.orbital_orientation;
  const auto directions = auto_steer_directions(velocity, orientation);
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
  previous_target_.reset();
  previous_target_time_.reset();
  braking_.reset();
  capturing_ = false;
  if (enabled) set_auto_steer_target(current_angle_rad);
  else if (auto_steer_mode_ == AutoSteerMode::maneuver) set_auto_steer_mode(AutoSteerMode::manual);
}

void CommandPlugin::set_auto_steer_mode(AutoSteerMode mode) noexcept {
  auto_steer_mode_ = mode;
  previous_target_.reset();
  previous_target_time_.reset();
  braking_.reset();
  capturing_ = false;
}

void CommandPlugin::select_auto_steer_hold(AutoSteerMode mode, double angle_rad) noexcept {
  // The hold switch is immediate: set the mode and let the next physics step sample its
  // direction. The angle seeds the target so capture starts from the committed attitude.
  if (mode == auto_steer_mode_ || mode == AutoSteerMode::manual) {
    set_auto_steer_mode(AutoSteerMode::manual);
    return;
  }
  set_auto_steer_mode(mode);
  set_auto_steer_target(angle_rad);
}

void CommandPlugin::track_maneuver_direction(std::optional<Vec2d> global_direction) noexcept {
  // Guidance aims autosteer in maneuver mode and never changes the mode. An absent or
  // degenerate direction holds the current target.
  if (!auto_steer_enabled_ || auto_steer_mode_ != AutoSteerMode::maneuver) return;
  if (!global_direction || !is_finite(*global_direction) || *global_direction == Vec2d{}) return;
  auto_steer_target_rad_ =
      wrap_angle(std::atan2(global_direction->y, global_direction->x) - std::numbers::pi / 2);
}

void CommandPlugin::set_auto_steer_target(double angle_rad) noexcept {
  if (!std::isfinite(angle_rad)) return;
  auto_steer_target_rad_ = wrap_angle(angle_rad);
  braking_.reset();
  capturing_ = false;
  previous_target_.reset();
  previous_target_time_.reset();
}

CommandPlugin::CommandPlugin(const CommandPlugin &source) :
    PartPlugin(source.enabled()), config_(source.config_),
    auto_steer_enabled_(source.auto_steer_enabled_), auto_steer_mode_(source.auto_steer_mode_),
    auto_steer_target_rad_(source.auto_steer_target_rad_),
    previous_target_(source.previous_target_), previous_target_time_(source.previous_target_time_),
    braking_(source.braking_), capturing_(source.capturing_) {}

void CommandPlugin::preview_steering(
    const CraftContext &ctx, CraftControl &control, const StepState &step
) const {
  CommandPlugin preview(*this);
  if (preview.prepare_steering(step)) preview.steer(ctx, control, step);
}

void CommandPlugin::tick(CraftContext &ctx, const StepState &step) {
  if (prepare_steering(step)) steer(ctx, ctx.control(), step);
}

void CommandPlugin::suspend_steering() noexcept {
  braking_.reset();
  capturing_ = false;
  previous_target_.reset();
  previous_target_time_.reset();
}

bool CommandPlugin::prepare_steering(const StepState &step) {
  if (!auto_steer_enabled_) return false;

  if (!step.autosteer_actuation_permitted) {
    suspend_steering();
    return false;
  }

  if (const auto direction = hold_direction(auto_steer_mode_, step)) {
    // The craft's nose points along local +Y at zero attitude.
    auto_steer_target_rad_ =
        wrap_angle(std::atan2(direction->y, direction->x) - std::numbers::pi / 2.0);
  }
  if (step.pilot_locked) {
    suspend_steering();
    return false;
  }
  return true;
}

void CommandPlugin::steer(const CraftContext &ctx, CraftControl &control, const StepState &step) {
  if (control.manual_steering() != 0.0) {
    braking_.reset();
    capturing_ = false;
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  const double torque = available_steering_torque(ctx);
  const double inertia = ctx.mass_properties().moment_of_inertia_kg_m2;
  if (!positive_finite(torque) || !positive_finite(inertia) || !positive_finite(step.dt_sec)) {
    control.set_automatic_steering(0.0);
    braking_.reset();
    capturing_ = false;
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  const double error = shortest_angle_delta(ctx.newtonian().angle_rad(), auto_steer_target_rad_);
  // Target samples are taken at simulation timestamps. Explicit retargets and
  // control handoffs clear history, so they cannot appear as a target spin.
  double target_rate = 0.0;
  const bool sampled_target =
      auto_steer_mode_ != AutoSteerMode::manual && auto_steer_mode_ != AutoSteerMode::maneuver;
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
    // Maneuver targets are supplied as guidance between simulation steps, not at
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

  // The capture region expands when one physics tick can cover a large angle.
  const double capture_angle = std::max(0.1, 4.0 * acceleration * step.dt_sec * step.dt_sec);
  const double gain = std::min(acceleration / capture_angle, 0.25 / (step.dt_sec * step.dt_sec));
  const double capture_rate = std::sqrt(gain);
  const auto capture_output = [&] {
    return (gain * error - 2.0 * capture_rate * rate) / acceleration;
  };

  if (capturing_) {
    if (std::abs(error) < 2.0 * capture_angle &&
        rate * rate / (2.0 * acceleration) < capture_angle) {
      control.set_automatic_steering(capture_output());
      return;
    }
    capturing_ = false;
  }

  if (braking_) {
    auto &plan = *braking_;
    const double elapsed = step.ut_sec - plan.previous_time;
    const double target_change = shortest_angle_delta(plan.previous_target, auto_steer_target_rad_);
    if (!positive_finite(elapsed) || std::abs(target_change) > 0.5 ||
        std::abs(acceleration / plan.acceleration - 1.0) > 0.05) {
      braking_.reset();
    } else {
      // The coast uses this tick's measured spin; unlike shortest-angle
      // subtraction this remains valid across repeated complete revolutions.
      plan.remaining += target_change - ctx.newtonian().angular_velocity_rad_per_s() * elapsed;
      plan.previous_target = auto_steer_target_rad_;
      plan.previous_time = step.ut_sec;
      const double along_rate = plan.direction * rate;
      const double remaining = plan.direction * plan.remaining;
      const double stopping_distance = along_rate * along_rate / (2.0 * acceleration);
      if (along_rate <= acceleration * step.dt_sec && remaining > 0.0 &&
          remaining < 2.0 * capture_angle) {
        braking_.reset();
        capturing_ = true;
        control.set_automatic_steering(capture_output());
        return;
      } else if (along_rate <= 0.0) {
        braking_.reset();
      } else if (
          remaining > 0.0 && remaining < capture_angle &&
          along_rate <= remaining / (step.dt_sec + 1.0 / capture_rate)
      ) {
        braking_.reset();
        capturing_ = true;
        control.set_automatic_steering(capture_output());
        return;
      } else {
        // A sustained, substantial shortfall signals an outside disturbance.
        // The margin and consecutive samples avoid toggling at the boundary.
        const double margin = std::max(0.15, 2.0 * along_rate * step.dt_sec);
        if (remaining - stopping_distance > margin) ++plan.shortfall_ticks;
        else plan.shortfall_ticks = 0;
        if (plan.shortfall_ticks >= 3) {
          braking_.reset();
        } else {
          control.set_automatic_steering(-plan.direction);
          return;
        }
      }
    }
  }

  const double stopping = rate * std::abs(rate) / (2.0 * acceleration);
  if (std::abs(stopping) >= std::numbers::pi) {
    control.set_automatic_steering(-std::copysign(1.0, rate));
    return;
  }

  if (std::abs(error) < capture_angle &&
      std::abs(rate) <= std::abs(error) / (step.dt_sec + 1.0 / capture_rate)) {
    capturing_ = true;
    control.set_automatic_steering(capture_output());
    return;
  }

  const double direction = std::copysign(1.0, error);
  const double along_rate = direction * rate;
  // Brake early enough to arrive at the capture boundary with a low rate.
  const double braking_distance = along_rate > 0.0
                                      ? along_rate * along_rate / (2.0 * acceleration) +
                                            along_rate * step.dt_sec + 0.5 * capture_angle
                                      : 0.0;
  if (along_rate > 0.0 && braking_distance >= std::abs(error)) {
    braking_ = BrakingPlan{direction, error, auto_steer_target_rad_, step.ut_sec, acceleration};
    control.set_automatic_steering(-direction);
  } else {
    control.set_automatic_steering(direction);
  }
}

} // namespace flop::craft::plugin
