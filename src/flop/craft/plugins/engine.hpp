#pragma once

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "flop/craft/plugins/config.hpp"
#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/math/vec2.hpp"
#include "flop/world/coord_frame.hpp"

namespace flop::craft {
class ResourceRegistry;
} // namespace flop::craft

namespace flop::craft::plugin {

enum class ParticleEmitterRole { core, trail };

// animated gimbal state: the working angle and its slew rate
struct GimbalMotion {
  double angle_rad{};
  double rate_rad_per_s{};
};

// advance a gimbal motion toward its target over dt with the engine's
// acceleration-limited integrator, without touching engine state, so a
// controller can simulate the same slew response the engine will produce
[[nodiscard]] GimbalMotion advance_gimbal_motion(
    const GimbalConfig &config, GimbalMotion motion, double target_rad, double dt_sec
) noexcept;

// a rocket engine. while the throttle is open it burns its configured
// propellant mixture at the rate the rocket equation demands, scales thrust
// down to whatever propellant it can actually draw, drains that propellant from
// the parts it can reach, and applies the resulting thrust at its mounting
// point. a starved engine shuts down and requires explicit re-enabling.
class EnginePlugin : public PartPlugin {
public:
  EnginePlugin(EngineConfig config, const ResourceRegistry &registry, bool enabled);

  void tick(CraftContext &ctx, const StepState &step) override;
  void settle_prepared(CraftContext &ctx, double committed_dt_sec) override;
  [[nodiscard]] ActuationCapability available_actuation(const CraftContext &ctx) const override;
  [[nodiscard]] ActuationCapacity actuation_capacity(const CraftContext &ctx) const override;
  [[nodiscard]] BurnEstimate burn_estimate(const CraftContext &ctx) const override;
  // When thrust is demanded, latch a dry engine off at the simulation boundary.
  void shutdown_if_starved(const CraftContext &ctx);
  void reset_step() override {
    clear_effect_strengths();
    prepared_mixture_scale_per_sec_ = 0.0;
    prepared_duration_sec_ = 0.0;
    prepared_gimbal_duration_sec_ = 0.0;
    prepared_thrust_newtons_ = 0.0;
    prepared_load_index_.reset();
  }

  [[nodiscard]] const EngineConfig &config() const noexcept { return config_; }
  [[nodiscard]] double output_fraction() const noexcept { return output_fraction_; }
  [[nodiscard]] bool drives_particle(const PluginId &id) const noexcept;
  [[nodiscard]] std::optional<ParticleEmitterRole> particle_role(const PluginId &id) const noexcept;
  [[nodiscard]] bool needs_nozzle_frame() const;
  // Called after a successful world tick when a consumer needs the frame.
  void update_nozzle_frame(const world::CoordFrameSnapshot &part_frame);
  [[nodiscard]] world::CoordFrameHandle nozzle_frame() const noexcept {
    return world::CoordFrameHandle(nozzle_frame_);
  }

  // whether this engine has an authored gimbal
  [[nodiscard]] bool has_gimbal() const noexcept { return config_.gimbal.has_value(); }
  // the current animated gimbal angle, in radians; zero without a gimbal
  [[nodiscard]] double gimbal_angle_rad() const noexcept { return gimbal_angle_rad_; }
  // the current animated gimbal slew rate, in radians per second
  [[nodiscard]] double gimbal_rate_rad_per_s() const noexcept {
    return gimbal_rate_rad_per_s_;
  }
  // the gimbal target captured from the last steering demand, in radians
  [[nodiscard]] double gimbal_target_rad() const noexcept { return gimbal_target_rad_; }
  // authored gimbal limits, zero without a gimbal
  [[nodiscard]] double gimbal_max_angle_rad() const noexcept {
    return config_.gimbal ? config_.gimbal->max_angle_rad : 0.0;
  }
  [[nodiscard]] double gimbal_max_rate_rad_per_s() const noexcept {
    return config_.gimbal ? config_.gimbal->max_rate_rad_per_s : 0.0;
  }
  [[nodiscard]] double gimbal_max_rate_time_sec() const noexcept {
    return config_.gimbal ? config_.gimbal->max_rate_time_sec : 0.0;
  }
  // signed steering torque per radian of gimbal deflection at the thrust
  // application point, at the current throttle; zero when not burning, so
  // torque from deflection is this times the animated angle. the sign
  // carries placement: a positive angle may torque either way
  [[nodiscard]] double gimbal_torque_per_rad_newton_meters(
      const CraftContext &ctx
  ) const;
  // nominal thrust direction in part axes at the current animated gimbal:
  // opposite the nozzle exhaust (nozzle local +y)
  [[nodiscard]] Vec2d thrust_direction() const noexcept { return thrust_direction_part(); }
  // nozzle mount in part axes, with the animated gimbal applied: the mount
  // position rotates about the gimbal pivot and the gimbal angle adds to the
  // nozzle angle. the nozzle's positive y axis is the exhaust direction.
  [[nodiscard]] world::CoordPose nozzle_pose() const noexcept {
    return nozzle_pose(gimbal_angle_rad_);
  }
  [[nodiscard]] world::CoordPose nozzle_pose(double gimbal) const noexcept {
    const Vec2d pivot = config_.gimbal ? config_.gimbal->pivot_meters : Vec2d{};
    return {
        config_.nozzle_position_meters.rotate_around(pivot, gimbal),
        config_.nozzle_angle_rad + gimbal
    };
  }

private:
  void on_enabled() noexcept override;
  void on_disabled() noexcept override;
  void clear_effect_strengths() noexcept;
  // thrust direction in part axes for the current animated gimbal: opposite the
  // nozzle exhaust, so a positive nozzle +y exhaust pushes the craft the other way
  [[nodiscard]] Vec2d thrust_direction_part() const noexcept;
  [[nodiscard]] Vec2d thrust_direction_part(double gimbal_angle_rad) const noexcept;
  // advance the animated gimbal toward its target over dt, acceleration-limited
  void advance_gimbal(double dt_sec) noexcept;
  // write the bound nozzle sprite quad from the animated gimbal angle: the
  // authored centroid rotates about the gimbal pivot and the authored angle
  // offsets by the gimbal angle. the engine owns this state, rendering reads
  // the sprite quad as-is
  void drive_nozzle_sprite() noexcept;
  // signed torque sensitivity per radian of gimbal deflection at full rated
  // thrust, from the moving thrust application point and the rotating thrust
  // direction together. the one calculation demand signing, steering
  // capacity, and lag prediction all derive from; zero without a gimbal
  [[nodiscard]] double gimbal_torque_sensitivity_newton_meters_per_rad(
      const CraftContext &ctx
  ) const;
  [[nodiscard]] bool has_usable_mixture() const noexcept;
  [[nodiscard]] bool has_usable_propellant(const CraftContext &ctx) const;
  [[nodiscard]] double available_propellant_fraction(
      const CraftContext &ctx, double mixture_scale
  ) const;
  // one propellant in the mixture, with its ratio expressed in resource units
  struct Propellant {
    std::string resource_id;
    double ratio;
  };

  EngineConfig config_;
  std::shared_ptr<world::FixedCoordFrame> nozzle_frame_;
  std::vector<PluginId> particle_emitters_;
  std::vector<Propellant> propellants_;
  // total propellant mass consumed if the configured ratios are burned once
  double mixture_mass_kg_{};
  double output_fraction_{};
  // prepared consumption from the last tick: mixture scale per second and
  // the not-yet-settled duration it may be charged for
  double prepared_mixture_scale_per_sec_{};
  double prepared_duration_sec_{};
  // gimbal actuation state: the animated angle is the working angle shared by
  // thrust, particles, and the nozzle sprite; the rate carries inertia across
  // steps; the target is the clamped steering demand captured for this step
  double gimbal_angle_rad_{};
  double gimbal_rate_rad_per_s_{};
  double gimbal_target_rad_{};
  // committed duration still owed to the gimbal integrator, like propellant
  double prepared_gimbal_duration_sec_{};
  // the prepared thrust load, resampled to the settled gimbal angle when an
  // interval commits shorter than prepared, so force, application point,
  // sprite, and particles describe one gimbal trajectory
  double prepared_thrust_newtons_{};
  std::optional<std::size_t> prepared_load_index_;
};

} // namespace flop::craft::plugin
