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
  // When thrust is demanded, latch a dry engine off at the simulation boundary.
  void shutdown_if_starved(const CraftContext &ctx);
  void reset_step() override {
    clear_effect_strengths();
    prepared_mixture_scale_per_sec_ = 0.0;
    prepared_duration_sec_ = 0.0;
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
  // nozzle mount in part axes; the nozzle's positive y axis is the exhaust direction
  [[nodiscard]] world::CoordPose nozzle_pose() const noexcept {
    return {config_.nozzle_position_meters, config_.nozzle_angle_rad};
  }

private:
  void on_enabled() noexcept override;
  void on_disabled() noexcept override;
  void clear_effect_strengths() noexcept;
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
};

} // namespace flop::craft::plugin
