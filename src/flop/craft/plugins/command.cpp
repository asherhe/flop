#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>
#include <vector>

#include "flop/craft/parts/part.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"

namespace flop::craft::plugin {
namespace {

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

// one burning gimbaling engine as the controller sees it: slew state and
// limits from the engine, signed torque per radian at current throttle
struct LaggedGimbal {
  GimbalConfig config;
  GimbalMotion motion;
  double torque_per_rad_newton_meters;
};

// smith predictor over committed gimbal motion. steering demand is shared
// by every actuator and gimbal torque arrives only after the slew, so the
// controller acts on the attitude the craft will reach once the gimbals
// settle back to zero demand instead of the delayed present state. each
// engine is simulated with its own lag response through the same
// acceleration-limited integrator the engine advances with, and craft
// rotation integrates the torque that deflection produces. instant
// actuators such as reaction wheels contribute nothing here, so wheel-only
// craft see the unmodified state
std::pair<double, double> predict_committed_state(
    const CraftContext &ctx, double error_rad, double rate_rad_per_s, double inertia_kg_m2,
    double dt_sec
) {
  std::vector<LaggedGimbal> gimbals;
  for (const auto &part : ctx.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      if (!plugin->enabled()) continue;
      const auto *engine = dynamic_cast<const EnginePlugin *>(plugin.get());
      if (!engine || !engine->has_gimbal()) continue;
      const double torque_per_rad = engine->gimbal_torque_per_rad_newton_meters(ctx);
      if (torque_per_rad == 0.0) continue;
      // a settled gimbal has no committed motion to predict, and an
      // instantaneous gimbal has no lag; neither may inject phantom
      // prediction time into the state
      if (engine->gimbal_angle_rad() == 0.0 && engine->gimbal_rate_rad_per_s() == 0.0)
        continue;
      if (!(engine->gimbal_max_rate_rad_per_s() > 0.0) ||
          !(engine->gimbal_max_rate_time_sec() > 0.0))
        continue;
      gimbals.push_back({
          GimbalConfig{
              .max_angle_rad = engine->gimbal_max_angle_rad(),
              .max_rate_rad_per_s = engine->gimbal_max_rate_rad_per_s(),
              .max_rate_time_sec = engine->gimbal_max_rate_time_sec(),
          },
          {engine->gimbal_angle_rad(), engine->gimbal_rate_rad_per_s()},
          torque_per_rad,
      });
    }
  }
  if (gimbals.empty()) return {error_rad, rate_rad_per_s};

  // bound the simulation: step at the physics dt, coarsened only enough to
  // keep a slow slew within a fixed step budget
  double settle_bound_sec = 0.0;
  for (const auto &gimbal : gimbals) {
    const double max_rate = gimbal.config.max_rate_rad_per_s;
    if (!(max_rate > 0.0)) continue;
    const double accel = gimbal.config.max_rate_time_sec > 0.0
                             ? max_rate / gimbal.config.max_rate_time_sec
                             : 0.0;
    double bound = std::abs(gimbal.motion.angle_rad) / max_rate +
                   gimbal.config.max_rate_time_sec;
    if (accel > 0.0) bound += std::abs(gimbal.motion.rate_rad_per_s) / accel;
    settle_bound_sec = std::max(settle_bound_sec, bound);
  }
  const double step_sec = std::max(dt_sec, settle_bound_sec / 512.0);

  double predicted_rate = rate_rad_per_s;
  double travelled_rad = 0.0;
  // the step budget covers eight times the settle bound at the coarsened
  // step; exhaustion is deterministic, returning the prediction accumulated
  // over the budget rather than depending on wall time or iteration luck
  for (int step = 0; step < 4096; ++step) {
    bool settled = true;
    double torque_newton_meters = 0.0;
    for (auto &gimbal : gimbals) {
      // thrust in a step uses the angle that step commits to, so torque is
      // sampled after advancing the slew over the step
      gimbal.motion = advance_gimbal_motion(gimbal.config, gimbal.motion, 0.0, step_sec);
      torque_newton_meters += gimbal.torque_per_rad_newton_meters * gimbal.motion.angle_rad;
      if (gimbal.motion.angle_rad != 0.0 || gimbal.motion.rate_rad_per_s != 0.0)
        settled = false;
    }
    predicted_rate += torque_newton_meters / inertia_kg_m2 * step_sec;
    travelled_rad += predicted_rate * step_sec;
    if (settled) break;
  }
  return {error_rad - travelled_rad, predicted_rate};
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

  // polled steering authority at the present moment, including gimbal torque
  // while burning, so controller gains match the torque demand will produce
  const double torque = craft::actuation_capacity(ctx).steering_torque_newton_meters;
  const double inertia = ctx.mass_properties().moment_of_inertia_kg_m2;
  if (!positive_finite(torque) || !positive_finite(inertia) || !positive_finite(step.dt_sec)) {
    control.set_automatic_steering(0.0);
    braking_.reset();
    capturing_ = false;
    previous_target_.reset();
    previous_target_time_.reset();
    return;
  }

  const double measured_error =
      shortest_angle_delta(ctx.newtonian().angle_rad(), auto_steer_target_rad_);
  double error = measured_error;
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

  double rate = ctx.newtonian().angular_velocity_rad_per_s() - target_rate;
  // act on the predicted state once committed gimbal motion settles, not
  // the delayed present state. rate is relative to the target, so target
  // motion over the prediction horizon is already accounted for
  std::tie(error, rate) =
      predict_committed_state(ctx, error, rate, inertia, step.dt_sec);
  // the braking plan tracks remaining angle in the measured frame, where
  // tick-to-tick updates subtract measured displacement; the prediction
  // correction is applied consistently on top when evaluating the plan, so
  // a changing prediction horizon never mixes reference states
  const double prediction_correction = error - measured_error;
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
      const double remaining = plan.direction * (plan.remaining + prediction_correction);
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
    braking_ =
        BrakingPlan{direction, measured_error, auto_steer_target_rad_, step.ut_sec, acceleration};
    control.set_automatic_steering(-direction);
  } else {
    control.set_automatic_steering(direction);
  }
}

} // namespace flop::craft::plugin
