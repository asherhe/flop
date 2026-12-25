#pragma once

#include <cstdint>
#include <span>

#include "flop/math/vec2.hpp"

// self-contained accessor interface for the members of one craft that its
// resource, rigid-body, and (later) plugin behavior read while stepping. kept
// free of includes beyond <span> (only forward declarations otherwise) so that
// the components implementing per-step behavior can depend on this seam rather
// than on the concrete Craft, which lets them be exercised against a stand-in
// context in tests. flop::craft::Craft implements this interface; callers that
// use the returned references include the concrete headers themselves.

namespace flop::craft {

struct Part;
struct MassProperties;
class CraftControl;
class CraftResources;
class CraftNewtonian;

// actuation available from one plugin, or summed over a craft, at the present
// moment. steering torque and thrust both reflect current throttle and
// aerodynamic state, so a throttled-down engine reports neither. disturbance
// torque from offset thrust is not steering authority and is not reported
struct ActuationCapacity {
  double steering_torque_newton_meters{};
  Vec2d thrust_newtons{};
};

// prospective full-throttle burn performance of one plugin, or summed over a
// craft, for maneuver estimation before ignition. separate from present-
// moment capacity: the planner needs rated thrust and its mass flow even at
// zero throttle
struct BurnEstimate {
  Vec2d thrust_newtons{};
  double mass_flow_kg_per_s{};
};

class CraftContext {
public:
  CraftContext() = default;
  CraftContext(const CraftContext &) = default;
  CraftContext(CraftContext &&) = default;
  CraftContext &operator=(const CraftContext &) = default;
  CraftContext &operator=(CraftContext &&) = default;
  virtual ~CraftContext() = default;

  [[nodiscard]] virtual std::uint64_t runtime_id() const noexcept = 0;

  [[nodiscard]] virtual std::span<const Part> parts() const = 0;
  [[nodiscard]] virtual std::span<Part> mutable_parts() = 0;

  // persistent control channel: the command plugin writes throttle/steering,
  // the actuators read them within the same step
  [[nodiscard]] virtual const CraftControl &control() const = 0;
  [[nodiscard]] virtual CraftControl &control() = 0;

  [[nodiscard]] virtual const CraftResources &resources() const = 0;
  [[nodiscard]] virtual CraftResources &resources() = 0;

  [[nodiscard]] virtual const CraftNewtonian &newtonian() const = 0;
  [[nodiscard]] virtual CraftNewtonian &newtonian() = 0;

  // total mass, center of mass, and rotational inertia of the craft at the
  // instant of the call, aggregated from part dry mass and live resource
  // quantities. Recomputed each call.
  [[nodiscard]] virtual MassProperties mass_properties() const = 0;
};

// summed actuation capacity of every enabled plugin on the craft, polled at
// the present moment. the one place plugin capacity is aggregated, so
// consumers never walk parts or discriminate plugin types themselves
[[nodiscard]] ActuationCapacity actuation_capacity(const CraftContext &ctx);

// summed prospective burn estimate of every enabled plugin on the craft
[[nodiscard]] BurnEstimate burn_estimate(const CraftContext &ctx);

} // namespace flop::craft
