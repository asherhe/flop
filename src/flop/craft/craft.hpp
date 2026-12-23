#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "flop/craft/autosteer.hpp"
#include "flop/craft/config.hpp"
#include "flop/craft/control.hpp"
#include "flop/craft/craft_context.hpp"
#include "flop/craft/newtonian.hpp"
#include "flop/craft/parts/part.hpp"
#include "flop/craft/resources.hpp"
#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/orbit/propagators/universal.hpp"
#include "flop/world/coord_frame.hpp"
#include "flop/world/universe_context.hpp"

namespace flop::world {
class ComovingFrame;
class Universe;
class PhysicsManager;
namespace test {
struct UniverseTickAccess;
}
} // namespace flop::world

namespace flop::craft {

namespace plugin {
class CommandPlugin;
struct StepState;
} // namespace plugin

enum class AltitudeReference { datum, terrain };

// owns one craft's parts, orbit and prediction
class Craft : public CraftContext {
public:
  Craft(
      CraftConfig config,
      const world::UniverseContext &context,
      std::vector<PartTypeConfig> part_types = {},
      std::uint64_t runtime_id = 0
  );

  [[nodiscard]] std::string_view name() const noexcept { return name_; }
  [[nodiscard]] VelocityReference velocity_reference() const noexcept {
    return velocity_reference_;
  }
  void set_velocity_reference(VelocityReference reference) noexcept;
  [[nodiscard]] AltitudeReference altitude_reference() const noexcept {
    return altitude_reference_;
  }
  void set_altitude_reference(AltitudeReference reference) noexcept {
    altitude_reference_ = reference;
  }
  [[nodiscard]] orbit::StateVectors reference_state(
      orbit::OriginId origin_id, orbit::StateVectors state
  ) const noexcept;
  [[nodiscard]] plugin::StepState steering_step(const plugin::StepState &step) const noexcept;
  [[nodiscard]] std::uint64_t runtime_id() const noexcept override { return runtime_id_; }
  [[nodiscard]] const orbit::OrbitState &orbit_state() const noexcept { return orbit_state_; }
  [[nodiscard]] std::uint64_t seed_revision() const noexcept { return seed_revision_; }
  // patch pointers are valid until the forecast changes
  [[nodiscard]] const orbit::OrbitForecast &forecast() const noexcept { return forecast_; }
  [[nodiscard]] std::span<const Part> parts() const noexcept override { return parts_; }
  [[nodiscard]] std::vector<physics::PartColliders> part_colliders() const;
  [[nodiscard]] std::span<Part> mutable_parts() noexcept override { return parts_; }
  [[nodiscard]] const Part &part(std::string_view id) const;
  // mutable access to an installed part, for feeding pilot input into a part's
  // plugins (e.g. a command pod's throttle/steering)
  [[nodiscard]] Part &part(std::string_view id);

  // the installed part with the given id, or nullptr if this craft has none.
  // unlike part(id), this does not throw, so a queued command targeting a part
  // that no longer exists fails cleanly.
  [[nodiscard]] const Part *find_part(const PartId &part_id) const;
  [[nodiscard]] Part *find_part(const PartId &part_id);

  [[nodiscard]] const plugin::CommandPlugin *find_auto_steer_command() const;
  [[nodiscard]] plugin::CommandPlugin *find_auto_steer_command();

  // whether the craft installs a command plugin at all, regardless of whether it is enabled or
  // auto-steerable. a craft with no command plugin cannot be controlled through a session.
  [[nodiscard]] bool has_command_plugin() const;

  [[nodiscard]] ActuationCapability actuation_capability() const;

  [[nodiscard]] const CraftControl &control() const noexcept override { return control_; }
  [[nodiscard]] CraftControl &control() noexcept override { return control_; }

  [[nodiscard]] const CraftResources &resources() const noexcept override { return resources_; }
  [[nodiscard]] CraftResources &resources() noexcept override { return resources_; }

  [[nodiscard]] const CraftNewtonian &newtonian() const noexcept override { return newtonian_; }
  [[nodiscard]] CraftNewtonian &newtonian() noexcept override { return newtonian_; }

  [[nodiscard]] std::span<const double> part_specific_inertias_m2() const noexcept {
    return part_inertia_per_mass_m2_;
  }

  [[nodiscard]] MassProperties mass_properties() const override {
    return resources_.mass_properties(*this, part_inertia_per_mass_m2_);
  }

  // Coast to the given endpoint, then run controls and actuators over dt_sec.
  // Returns the velocity change in the parallel global axes.
  Vec2d step(double endpoint_ut, double dt_sec);

  // sample in the current orbit's frame, reusing the last evaluation when possible
  [[nodiscard]] orbit::StateVectors state_at(double ut_sec) const;

  // sample the authored part origins in installation order at the committed frame UT
  [[nodiscard]] std::vector<world::CoordState> sample_parts(
      const orbit::OrbitState &center_of_mass, const world::CoordFrameSnapshot &frame
  ) const;

  [[nodiscard]] std::vector<world::CoordState> sample_parts(
      const orbit::OrbitState &center_of_mass,
      const world::CoordFrameSnapshot &frame,
      const MassProperties &mass
  ) const;

  // frame the craft's orbit is currently expressed in
  [[nodiscard]] orbit::OriginId origin_id() const noexcept { return orbit_state_.origin_id; }

  // reuse matching coverage and search forward from its end, publishing even a partial extension.
  // a request starting before cached coverage starts a new search from the live seed.
  [[nodiscard]] const orbit::OrbitForecast &predict_patches(
      double begin_ut_sec,
      double end_ut_sec,
      std::size_t step_limit = orbit::DEFAULT_ENCOUNTER_STEP_LIMIT
  );

private:
  friend class world::Universe;
  friend class world::PhysicsManager;
  friend struct world::test::UniverseTickAccess;

  Craft(const Craft &source, std::uint64_t runtime_id);
  Vec2d step(const plugin::StepState &step);
  // analytical rotational coast for one rails interval; plugin evaluation is
  // the caller's responsibility
  void coast_rails_motion(double dt_sec);
  Vec2d commit_rails_motion(const plugin::StepState &step, bool retain_loads = false);
  void tick_part_plugins(const plugin::StepState &step);
  // settle prepared consumption for a committed duration, exactly once
  void settle_prepared(double committed_dt_sec);

  void publish_forecast(orbit::OrbitPatchSegments segments);

  struct NativeOrbitSample {
    double ut_sec;
    std::uint64_t seed_revision;
    orbit::StateVectors state;
  };

  [[nodiscard]] const orbit::UniversalPropagator &propagator() const;
  void install_orbit_seed(const orbit::OrbitState &seed) noexcept;

  const world::UniverseContext *context_;
  std::uint64_t runtime_id_{};
  std::string name_;
  orbit::OrbitState orbit_state_{};
  std::uint64_t seed_revision_{};
  orbit::OrbitForecast forecast_;
  std::vector<Part> parts_;
  std::vector<std::vector<PluginId>> stages_;
  // Collider inertia per unit mass in installation order, retained for rails.
  std::vector<double> part_inertia_per_mass_m2_;
  VelocityReference velocity_reference_{VelocityReference::orbital};
  AltitudeReference altitude_reference_{AltitudeReference::datum};
  CraftControl control_;
  CraftResources resources_;
  CraftNewtonian newtonian_;
  // visual trails follow this craft independently of any physics session
  std::shared_ptr<world::ComovingFrame> effect_frame_;
  mutable std::optional<orbit::UniversalPropagator> propagator_;
  mutable std::optional<NativeOrbitSample> native_orbit_sample_;
};

} // namespace flop::craft
