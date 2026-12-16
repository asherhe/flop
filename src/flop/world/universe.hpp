#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "flop/craft/config.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/resource_registry.hpp"
#include "flop/physics/part_colliders.hpp"
#include "flop/world/body_id.hpp"
#include "flop/world/celestial_body.hpp"
#include "flop/world/command_router.hpp"
#include "flop/world/coord_frame.hpp"
#include "flop/world/craft_access.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/craft_interaction.hpp"
#include "flop/world/particle_manager.hpp"
#include "flop/world/universe_context.hpp"

namespace flop::physics {
class LocalPhysicsWorld;
struct WeldSettings;
} // namespace flop::physics

namespace flop::world {

namespace test {
struct UniverseTickAccess;
} // namespace test

struct RecenterThresholds;
class WarpManager;

struct WarpStatus {
  std::size_t index{};
  double warp{1.0};
  bool rails_only{};
};

struct WarpChanged {
  double ut_sec;
  double previous;
  double effective;
};

struct CraftOrbitStamp {
  orbit::OriginId primary_origin_id;
  std::uint64_t seed_revision;
  // Sign of the published seed's angular momentum in the primary frame.
  int orbital_orientation{};
};

struct LiveOrbitSample {
  double ut_sec;
  orbit::OriginId output_origin_id;
  orbit::StateVectors state;
  std::optional<CraftOrbitStamp> craft;
};

struct AppliedSOICrossing {
  CraftId craft_id;
  double ut_sec;
  orbit::OriginId from;
  orbit::OriginId to;
};

struct CollisionWarning {
  CraftId first;
  CraftId second;
  double ut_sec;
  double entry_ut_sec;
  bool enforced;
};

enum class PhysicsStopReason { interaction, incomplete_forecast };

struct PhysicsStop {
  CraftId first;
  CraftId second;
  double ut_sec;
  PhysicsStopReason reason;
  bool enforced;
};

using TickFact = std::variant<AppliedSOICrossing, WarpChanged, CollisionWarning, PhysicsStop>;

// manual assemblies keep authority until handoff. event-driven assemblies start on rails
enum class LocalPhysicsPolicy : std::uint8_t { manual, event_driven };

enum class TickBlockReason : std::uint8_t {
  incomplete_coverage,
  unresolved_endpoint,
  invalid_trajectory,
};

struct BlockedTick {
  CraftId craft_id;
  double requested_ut_sec;
  std::optional<double> searched_through;
  TickBlockReason reason;
  std::string detail;
};

struct TickResult {
  std::vector<TickFact> facts; // Chronological SOI crossings.
  std::optional<BlockedTick> blocked;
};

enum class StepRequest { due, service };

struct StepResult {
  std::vector<CommandRouter::Result> commands;
  std::vector<TickFact> facts;
  std::optional<BlockedTick> blocked;
  bool advanced{};
};

// Groups the parameters for constructing a Universe.
struct UniverseConfig {
  std::vector<BodyConfig> bodies;
  std::vector<craft::ResourceTypeConfig> resources{};
  double initial_ut_sec{};
  double gravitational_constant{6.67430e-11};
};

// describes a fullly simulated game world.
// owns universal time (UT), celestial bodies, all universal Manager instances, and every craft in
// the world. a craft retains a pointer back into this Universe (through UniverseContext) and is
// stored behind a stable owning pointer, so Universe must be constructed at its final address and
// is neither copyable nor movable: relocating it would dangle those back-pointers.
class Universe : public UniverseContext, public CraftAccess, public GravityField {
public:
  explicit Universe(UniverseConfig config);

  Universe(const Universe &) = delete;
  Universe(Universe &&) = delete;
  Universe &operator=(const Universe &) = delete;
  Universe &operator=(Universe &&) = delete;
  ~Universe() override;

  [[nodiscard]] double ut_sec() const noexcept override { return ut_sec_; }
  [[nodiscard]] double gravitational_constant() const noexcept { return gravitational_constant_; }
  [[nodiscard]] Vec2d acceleration_m_per_s2(const GravityPoint &point) const override;
  [[nodiscard]] Vec2d differential_acceleration_m_per_s2(
      const GravityPoint &point, Vec2d displacement_meters
  ) const override;
  [[nodiscard]] const craft::ResourceRegistry &resources() const noexcept override {
    return resources_;
  }

  [[nodiscard]] std::span<const CelestialBody> bodies() const noexcept { return bodies_; }
  [[nodiscard]] std::optional<BodyId> find_body_id(std::string_view name) const noexcept;
  // get CelestialBody by name
  [[nodiscard]] const CelestialBody &body(std::string_view name) const;

  [[nodiscard]] const orbit::OriginHierarchy &orbital_origins() const noexcept override {
    return origins_;
  }
  // get OriginId by celestial body name
  [[nodiscard]] orbit::OriginId origin_id(std::string_view name) const;

  // position and velocity of a body's center relative to the root at the requested UT
  [[nodiscard]] orbit::StateVectors body_state(std::string_view name, double ut_sec) const;

  // sample at committed world UT. unknown object or output frame IDs are unavailable.
  [[nodiscard]] std::optional<LiveOrbitSample> sample_live_body(
      BodyId id, orbit::OriginId output_origin_id
  ) const;
  [[nodiscard]] std::optional<LiveOrbitSample> sample_live_craft(
      CraftId id, orbit::OriginId output_origin_id
  ) const;
  // sample in the craft's committed primary frame
  [[nodiscard]] std::optional<LiveOrbitSample> sample_live_craft(CraftId id) const;

  // Installed part states in the supplied frame at committed UT.
  // Uses the active motion backend for this craft.
  [[nodiscard]] std::vector<CoordState> sample_craft_parts(
      CraftId id, const CoordFrameSnapshot &frame
  ) const;

  // build a craft from its configuration and take ownership of it, returning a stable id assigned
  // in increasing order and never reused during this world's lifetime. the craft is stored behind
  // an owning pointer, so adding more craft never relocates existing ones and outstanding ids and
  // references stay valid. the craft retains this Universe as its UniverseContext.
  CraftId add_craft(craft::CraftConfig config, std::vector<craft::PartTypeConfig> part_types = {});

  // Extend the prediction cache of a single craft without exposing mutable craft access.
  [[nodiscard]] const orbit::OrbitForecast *predict_craft(
      CraftId id, double end_ut, std::size_t search_steps
  );

  // number of craft currently in the world
  [[nodiscard]] std::size_t craft_count() const noexcept { return craft_order_.size(); }
  // an owning snapshot of craft ids, in the order they were added
  [[nodiscard]] std::vector<CraftId> craft_ids() const;

  // Borrow craft in insertion order. Keep the view alive while using its iterators.
  // Do not add or remove craft during traversal.
  [[nodiscard]] auto crafts() & {
    return std::views::transform(std::as_const(craft_order_), [this](CraftId id) -> craft::Craft & {
      return *mutable_craft(id);
    });
  }
  [[nodiscard]] auto crafts() const & {
    return std::views::transform(craft_order_, [this](CraftId id) -> const craft::Craft & {
      return craft(id);
    });
  }
  void crafts() const && = delete;

  // the craft with the given id. throws std::out_of_range for an unknown or stale id, so a retired
  // or never-assigned id fails rather than aliasing.
  [[nodiscard]] const craft::Craft &craft(CraftId id) const;
  // the craft with the given id, or nullptr if there is none
  [[nodiscard]] const craft::Craft *find_craft(CraftId id) const noexcept override;

  // available once colliders have been installed, including after release to rails
  [[nodiscard]] std::optional<double> craft_interaction_radius_meters(CraftId id) const;

  // compare committed motion and coasting forecasts without changing solver membership
  [[nodiscard]] CraftInteraction predict_craft_interaction(
      CraftId first,
      CraftId second,
      double combined_radius_meters,
      double end_ut_sec,
      std::size_t step_limit = orbit::DEFAULT_ENCOUNTER_STEP_LIMIT
  );

  // Control sessions: the only path for craft commands and held pilot input. One session per
  // craft. open_control returns nullopt if the craft is unknown, already has a session, or has
  // no CommandPlugin. The session starts attached. The universe owns session lifetimes.
  [[nodiscard]] std::optional<ControlSessionId> open_control(CraftId craft);
  void close_control(ControlSessionId id);
  // the open session controlling this craft, attached or detached, or invalid if none
  [[nodiscard]] ControlSessionId session_for_craft(CraftId craft) const noexcept;
  [[nodiscard]] ControlSession *control(ControlSessionId id) noexcept;
  [[nodiscard]] const ControlSession *control(ControlSessionId id) const noexcept;
  // apply an attached session's latched held input to its craft, once per advancing step, and
  // consume its one-shot absolute throttle set.
  CommandRouter::Status apply_held_input(ControlSessionId id);

  [[nodiscard]] const WarpStatus &warp() const noexcept;
  [[nodiscard]] static std::span<const double> warp_ladder() noexcept;
  void submit(WorldCommand command) { controls_.submit(std::move(command)); }
  // service resolves queued commands and boundaries at committed UT without offering motion.
  StepResult step(StepRequest request = StepRequest::due);

  // submit warp commands. craft commands enter only through sessions.
  [[nodiscard]] CommandRouter &controls() noexcept { return controls_; }
  [[nodiscard]] const CommandRouter &controls() const noexcept { return controls_; }

  // start a shared local world. the anchor may be a separate craft on rails
  void enable_local_physics(
      CraftId craft_id,
      CraftId anchor_id,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      const RecenterThresholds &thresholds,
      int substeps,
      LocalPhysicsPolicy policy = LocalPhysicsPolicy::manual
  );
  // join the current frame and use its substep count
  void add_local_physics_craft(
      CraftId craft_id,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      LocalPhysicsPolicy policy = LocalPhysicsPolicy::manual
  );
  // track an event-driven neighbor for the lifetime of this self-anchored local world
  void track_local_physics_craft(
      CraftId craft_id,
      std::vector<physics::PartColliders> colliders,
      const physics::WeldSettings &weld
  );
  // Switch a tracked craft into the anchor role at committed UT. On rejection
  // return the first craft that would have to leave physics but cannot.
  [[nodiscard]] std::optional<CraftId> switch_local_physics_anchor(CraftId destination);
  [[nodiscard]] std::optional<CraftId> local_physics_anchor() const noexcept;
  // a physical assembly needs a continuous quiet window before removal
  [[nodiscard]] bool can_return_to_rails(CraftId craft_id) const;
  // Request a handoff at committed UT. Returns false while the craft is ineligible.
  bool return_to_rails(CraftId craft_id);
  // high warp releases the entire world using each craft's committed aggregate
  bool return_to_rails_for_warp();
  [[nodiscard]] const physics::LocalPhysicsWorld *local_physics_world() const noexcept;
  [[nodiscard]] bool local_physics_authoritative(CraftId craft_id) const noexcept;
  [[nodiscard]] const ParticleManager &particles() const noexcept { return particles_; }

  // Return the craft-owned effect frame, creating it at committed UT if needed.
  [[nodiscard]] CoordFrameHandle effect_frame(CraftId craft);

  // legacy entry point for the app scheduler and diagnostic tools
  TickResult tick(double dt_sec);

private:
  friend struct test::UniverseTickAccess;
  friend class WarpManager;

  TickResult advance_motion(double dt_sec, bool pilot_locked, bool drain_craft_commands = false);

  // drain commands in submission order. zero duration applies commands only.
  // positive duration preflights motion, advances craft, and publishes the new UT.
  // if preflight blocks, drained commands stay applied.
  TickResult tick_exact(double dt_sec);

  struct LocalPhysics;
  struct EncounterCache {
    std::uint64_t first_revision;
    std::uint64_t second_revision;
    double searched_through_ut_sec;
    std::vector<CraftApproach> approaches;
  };
  struct CraftEntry {
    std::unique_ptr<craft::Craft> craft;
    orbit::OrbitState published_seed;
    std::uint64_t published_seed_revision;
    std::vector<physics::PartColliders> colliders{};
  };

  [[nodiscard]] LiveOrbitSample sample_craft_orbit(
      const CraftEntry &entry, orbit::OriginId output_origin_id
  ) const;
  void release_local_craft(CraftId id);
  void publish_rails_motion(CraftId id);
  void publish_tick(double ut_sec) noexcept;
  void update_nozzle_frames();

  std::span<const CraftId> craft_order() const noexcept override { return craft_order_; }
  // mutable lookup is available to the control component through CraftAccess
  [[nodiscard]] craft::Craft *mutable_craft(CraftId id) noexcept override;
  [[nodiscard]] CraftId session_craft(ControlSessionId id) const noexcept override;

  double ut_sec_;
  double gravitational_constant_;
  std::vector<CelestialBody> bodies_;
  orbit::OriginHierarchy origins_;
  std::vector<orbit::OriginId> body_origin_ids_;
  orbit::OriginId root_origin_id_;
  craft::ResourceRegistry resources_;
  // owning craft storage keyed by id. owning pointers keep each craft at a stable address as the
  // map grows. craft_order_ preserves insertion order for deterministic enumeration.
  std::unordered_map<CraftId, CraftEntry> craft_;
  std::vector<CraftId> craft_order_;
  std::map<std::pair<CraftId, CraftId>, EncounterCache> encounters_;
  // next craft id to assign; increments on every add and is never reset
  std::uint64_t next_craft_id_{1};
  CommandRouter controls_{*this};
  std::vector<CommandRouter::Result> close_results_;
  // control sessions, behind owning pointers so handed-out ControlSession* stay stable. one
  // session per craft; ids increase and are never reused.
  std::unordered_map<ControlSessionId, std::unique_ptr<ControlSession>> sessions_;
  std::unordered_map<CraftId, ControlSessionId> craft_sessions_;
  std::uint64_t next_session_id_{1};
  std::unique_ptr<LocalPhysics> local_physics_;
  std::unique_ptr<WarpManager> warp_manager_;
  ParticleManager particles_;
};

} // namespace flop::world
