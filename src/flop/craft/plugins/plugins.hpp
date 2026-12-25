#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <utility>

#include "flop/craft/autosteer.hpp"
#include "flop/craft/control.hpp"
#include "flop/craft/craft_context.hpp"
#include "flop/craft/newtonian.hpp"
#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/part_plugin.hpp"

namespace flop::craft::plugin {

// The pilot supplies throttle and manual steering. The command pod can write
// automatic steering during the control phase when manual steering is neutral.
class CommandPlugin : public PartPlugin {
public:
  CommandPlugin(CommandConfig config, bool enabled) :
      PartPlugin(enabled), config_(std::move(config)) {}

  void tick(CraftContext &ctx, const StepState &step) override;

  [[nodiscard]] TickPhase tick_phase() const noexcept override { return TickPhase::control; }
  void preview_steering(
      const CraftContext &ctx, CraftControl &control, const StepState &step
  ) const;
  void suspend_steering() noexcept;

  [[nodiscard]] const CommandConfig &config() const noexcept { return config_; }
  [[nodiscard]] bool auto_steer_enabled() const noexcept { return auto_steer_enabled_; }
  [[nodiscard]] AutoSteerMode auto_steer_mode() const noexcept { return auto_steer_mode_; }
  void set_auto_steer_mode(AutoSteerMode mode) noexcept;
  void select_auto_steer_hold(AutoSteerMode mode, double angle_rad) noexcept;
  void track_maneuver_direction(std::optional<Vec2d> global_direction) noexcept;
  void clear_maneuver_guidance() noexcept {}
  [[nodiscard]] double auto_steer_target_rad() const noexcept { return auto_steer_target_rad_; }

  // Targets use the same attitude convention as CraftNewtonian::angle_rad().
  void set_auto_steer_enabled(bool enabled, double current_angle_rad) noexcept;
  void set_auto_steer_target(double angle_rad) noexcept;

private:
  explicit CommandPlugin(const CommandPlugin &source);
  [[nodiscard]] bool prepare_steering(const StepState &step);
  void steer(const CraftContext &ctx, CraftControl &control, const StepState &step);

  struct BrakingPlan {
    double direction;
    double remaining;
    double previous_target;
    double previous_time;
    double acceleration;
    int shortfall_ticks{};
  };

  CommandConfig config_;
  bool auto_steer_enabled_{};
  AutoSteerMode auto_steer_mode_{AutoSteerMode::manual};
  double auto_steer_target_rad_{};
  std::optional<double> previous_target_;
  std::optional<double> previous_target_time_;
  std::optional<BrakingPlan> braking_;
  bool capturing_{};
};

class DecouplerPlugin : public PartPlugin {
public:
  explicit DecouplerPlugin(DecouplerConfig config, bool enabled = true) :
      PartPlugin(enabled), config_(std::move(config)), consumed_(config_.consumed) {}

  void tick(CraftContext &, const StepState &) override {}
  [[nodiscard]] const DecouplerConfig &config() const noexcept { return config_; }
  [[nodiscard]] bool consumed() const noexcept { return consumed_; }
  bool consume() noexcept {
    if (!enabled() || consumed_) return false;
    consumed_ = true;
    return true;
  }

private:
  DecouplerConfig config_;
  bool consumed_;
};

// applies the rated torque to its host part, scaled by the shared steering level
class ReactionWheelPlugin : public PartPlugin {
public:
  ReactionWheelPlugin(ReactionWheelConfig config, bool enabled) :
      PartPlugin(enabled), config_(config) {}

  void tick(CraftContext &ctx, const StepState &step) override {
    const double torque = steering_torque(ctx.control().steering());
    if (!step.pilot_locked && torque != 0.0) {
      ctx.newtonian().apply_torque_at_part(part_index(), torque);
    }
  }

  [[nodiscard]] ActuationCapability available_actuation(const CraftContext &) const override {
    return {.can_actuate_steering = config_.torque_newton_meters != 0.0};
  }

  [[nodiscard]] ActuationCapacity actuation_capacity(const CraftContext &) const override {
    return {.steering_torque_newton_meters = std::abs(config_.torque_newton_meters)};
  }

  [[nodiscard]] const ReactionWheelConfig &config() const noexcept { return config_; }

private:
  [[nodiscard]] double steering_torque(double steering) const noexcept {
    return config_.torque_newton_meters * steering;
  }

  ReactionWheelConfig config_;
};

// render-only in the full game; a no-op in the headless simulation
class SpritePlugin : public PartPlugin {
public:
  SpritePlugin(SpriteConfig config, bool enabled) :
      PartPlugin(enabled), quad_(config.quad),
      config_(std::make_shared<const SpriteConfig>(std::move(config))) {}

  void tick(CraftContext & /*ctx*/, const StepState & /*step*/) override {}

  [[nodiscard]] const SpriteConfig &config() const noexcept { return *config_; }
  [[nodiscard]] const std::shared_ptr<const SpriteConfig> &visual() const noexcept {
    return config_;
  }

  // live quad geometry, starting at the authored placement. another plugin
  // may drive it, as an engine drives its nozzle sprite about the gimbal
  // pivot. rendering reads this state as-is
  [[nodiscard]] const SpriteQuad &quad() const noexcept { return quad_; }
  void set_quad(SpriteQuad quad) noexcept { quad_ = quad; }

  // the quad's four corners in part axes, lower-left, lower-right, upper-right,
  // upper-left, from the live quad state
  [[nodiscard]] std::array<Vec2d, 4> corners() const {
    const auto &quad = quad_;
    const Vec2d half = quad.size_meters * 0.5;
    const std::array<Vec2d, 4> local{{
        {-half.x, -half.y},
        {half.x, -half.y},
        {half.x, half.y},
        {-half.x, half.y},
    }};
    std::array<Vec2d, 4> result;
    for (std::size_t i = 0; i < local.size(); ++i) {
      result[i] = quad.center_meters + local[i].rotate(quad.angle_rad);
    }
    return result;
  }

private:
  SpriteQuad quad_;
  std::shared_ptr<const SpriteConfig> config_;
};

// render-only in the full game; a no-op in the headless simulation
class LightPlugin : public PartPlugin {
public:
  LightPlugin(LightConfig config, bool enabled) :
      PartPlugin(enabled), config_(std::move(config)), strength_(enabled ? config_.strength : 0.0) {
  }

  void tick(CraftContext & /*ctx*/, const StepState & /*step*/) override {}

  [[nodiscard]] const LightConfig &config() const noexcept { return config_; }
  void set_strength(double value) noexcept { strength_ = value; }
  [[nodiscard]] double strength() const noexcept { return strength_; }

private:
  void on_enabled() noexcept override { strength_ = config_.strength; }
  void on_disabled() noexcept override { strength_ = 0.0; }
  LightConfig config_;
  double strength_;
};

// emitter configuration and the command produced during the current step
class ParticlePlugin : public PartPlugin {
public:
  ParticlePlugin(ParticleConfig config, bool enabled) :
      PartPlugin(enabled), config_(std::make_shared<const ParticleConfig>(std::move(config))) {}

  void tick(CraftContext &, const StepState &) override {}
  void reset_step() override { emission_strength_ = 0.0; }
  void set_emission_strength(double value) noexcept { emission_strength_ = value; }
  [[nodiscard]] double emission_strength() const noexcept { return emission_strength_; }
  [[nodiscard]] const ParticleConfig &config() const noexcept { return *config_; }
  [[nodiscard]] const std::shared_ptr<const ParticleConfig> &emitter_config() const noexcept {
    return config_;
  }

private:
  void on_disabled() noexcept override { emission_strength_ = 0.0; }
  std::shared_ptr<const ParticleConfig> config_;
  double emission_strength_{};
};

} // namespace flop::craft::plugin
