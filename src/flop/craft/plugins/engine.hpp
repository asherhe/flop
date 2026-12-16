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
// point. running a propellant dry shuts the engine down for the rest of the
// flight.
class EnginePlugin : public PartPlugin {
public:
  EnginePlugin(EngineConfig config, const ResourceRegistry &registry, bool enabled);

  void tick(CraftContext &ctx, const StepState &step) override;
  [[nodiscard]] bool requires_controllable_warp(
      const CraftContext &ctx, const CraftControl &command
  ) const override;
  void reset_step() override { clear_effect_strengths(); }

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
};

} // namespace flop::craft::plugin
