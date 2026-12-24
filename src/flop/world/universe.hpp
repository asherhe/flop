#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <ranges>
#include <set>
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
#include "flop/world/part_collision.hpp"
#include "flop/world/particle_manager.hpp"
#include "flop/world/physics_settings.hpp"
#include "flop/world/terrain_forecast.hpp"
#include "flop/world/universe_context.hpp"

namespace flop::physics {
class PhysicsNeighborhood;
struct WeldSettings;
} // namespace flop::physics

namespace flop::world {

namespace test {
struct UniverseTickAccess;
struct UniversePhysicsAccess;
} // namespace test

struct RecenterThresholds;
class WarpManager;
class PhysicsManager;

enum class WarpLimitReason : std::uint8_t {
  actuation,
  pending_part_load,
  contact,
  settling,
  interaction,
  incomplete_forecast,
  atmosphere,
};

struct WarpLimit {
  CraftId first;
  std::optional<CraftId> second;
  double ceiling;
  std::size_t ceiling_index;
  WarpLimitReason reason;
};

struct WarpStatus {
  std::size_t index{};
  double warp{1.0};
  bool rails_only{};
  std::vector<WarpLimit> limits;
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

enum class AtmosphericPredictionStatus : std::uint8_t {
  no_passage,
  passage,
  immediate_contact,
  incomplete_coverage,
  failed,
};

struct EncounterInterval {
  orbit::EncounterArc arc;
  double begin_ut_sec;
  double end_ut_sec;
};

struct AtmosphericPrediction {
  orbit::OrbitPatchSegments incoming;
  std::vector<orbit::OrbitState> passage;
  orbit::OrbitPatchSegments outgoing;
  AtmosphericPredictionStatus status{AtmosphericPredictionStatus::incomplete_coverage};
  double end_angle_rad{};
  double end_spin_rad_per_s{};

  // sampled intervals borrow their knots from this prediction
  [[nodiscard]] std::vector<EncounterInterval> encounter_intervals(
      const orbit::OrbitPatchSegments &ballistic
  ) const;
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

struct NumericalFallback {
  CraftId craft_id;
  double ut_sec;
  bool neighborhood_frame{};
};

enum class TickBlockReason : std::uint8_t {
  incomplete_coverage,
  unresolved_endpoint,
  invalid_trajectory,
  world_capacity,
  terrain_unresolved,
  atmospheric_integration_failed,
};

struct BlockedTick {
  CraftId craft_id;
  double requested_ut_sec;
  std::optional<double> searched_through;
  TickBlockReason reason;
  std::string detail;
};

struct FrozenCraft {
  BlockedTick failure;
  double ut_sec;
  std::optional<double> last_valid_ut_sec;
};

struct EncounterReforecast {
  double ut_sec;
  std::size_t changed_craft;
  std::size_t candidate_pairs;
  std::size_t searched_pairs;
};

struct RecoveredCraft {
  CraftId craft_id;
  double ut_sec;
};

struct ActuationCeased {
  CraftId craft_id;
  double ut_sec;
  bool throttle{};
  bool steering{};
  bool autosteer{};
};

struct LandedState {
  BodyId body;
  Vec2d position_meters;
  double attitude_rad;
  // part poses relative to the landed center and attitude, in installed part order
  std::vector<CoordPose> part_poses{};
};

enum class LandedWakeReason {
  actuation,
  encounter,
  control_acquisition,
  authority_change,
  staging
};

struct LandedSettlement {
  CraftId craft_id;
  LandedState residence;
  double ut_sec;
};

struct LandedWake {
  CraftId craft_id;
  LandedState residence;
  double ut_sec;
  LandedWakeReason reason;
};

struct LandedWakeDiagnostic {
  CraftId craft_id;
  BodyId body;
  double ut_sec;
  LandedWakeReason reason;
  TickBlockReason failure;
};

struct SurfaceAdmission {
  enum class Decision { enter, retain, release, refuse };

  CraftId craft_id;
  BodyId body;
  double ut_sec;
  Decision decision;
  double clearance_meters;
  double surface_speed_m_per_s;
  double closing_speed_m_per_s;
  double part_speed_m_per_s;
  double extent_meters;
  std::optional<double> approach_ut_sec;
};

struct SurfaceGrouping {
  enum class Reason { mandatory, proximity };
  enum class Decline { distance, body, motion, extent, representability };

  CraftId first;
  CraftId second;
  double ut_sec;
  Reason reason;
  double distance_meters;
  double extent_meters;
  std::optional<Decline> decline;
};

struct TerrainCollisionDiagnostic {
  CraftId craft_id;
  BodyId body;
  double ut_sec;
  TerrainForecast::Fallback reason;
};

using TickFact = std::variant<
    AppliedSOICrossing,
    WarpChanged,
    CollisionWarning,
    PhysicsStop,
    NumericalFallback,
    FrozenCraft,
    EncounterReforecast,
    RecoveredCraft,
    ActuationCeased,
    PartCollision,
    ContactRefinementDiagnostic,
    SurfaceAdmission,
    SurfaceGrouping,
    TerrainContact,
    TerrainCollisionDiagnostic,
    LandedSettlement,
    LandedWake,
    LandedWakeDiagnostic,
    InstantCollisionDiagnostic,
    InstantScanDiagnostic>;

enum class TimedEventReason {
  admission_opportunity,
  coverage_limit,
  localized_collision,
  policy_stop
};

struct TimedEventCandidate {
  double ut_sec;
  TimedEventReason reason;
  CraftId craft_id;
  std::optional<CraftId> peer;
  std::optional<BodyId> body;
  std::optional<TerrainForecast::Contact> terrain_contact;
  std::optional<SurfaceAdmission> surface_admission;
  bool instant_ground{};
};

struct TickResult {
  std::vector<TickFact> facts; // Chronological facts from the committed tick.
  std::optional<BlockedTick> blocked;
  std::vector<TimedEventCandidate> candidates;
};

enum class StepRequest { due, service, paused };

struct StepResult {
  std::vector<CommandRouter::Result> commands;
  std::vector<TickFact> facts;
  std::optional<BlockedTick> blocked;
  bool advanced{};
  std::vector<TimedEventCandidate> candidates;
};

// Groups the parameters for constructing a Universe.
struct UniverseConfig {
  std::vector<BodyConfig> bodies;
  std::vector<craft::ResourceTypeConfig> resources{};
  double initial_ut_sec{};
  double gravitational_constant{6.67430e-11};
  PhysicsSettings physics{};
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
  [[nodiscard]] double body_rotation_rate_rad_per_s(
      orbit::OriginId origin_id
  ) const noexcept override;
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
  [[nodiscard]] const CelestialBody &body(orbit::OriginId id) const;
  [[nodiscard]] std::shared_ptr<const AtmosphericPrediction> predict_atmosphere(
      CraftId id,
      const orbit::OrbitPatchSegments &ballistic,
      double end_ut_sec,
      std::size_t search_steps = orbit::DEFAULT_ENCOUNTER_STEP_LIMIT
  ) const;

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

  [[nodiscard]] const LandedState *landed_state(CraftId id) const noexcept;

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
  [[nodiscard]] bool craft_is_frozen(CraftId id) const noexcept;
  [[nodiscard]] bool craft_has_sustained_support(CraftId id) const;
  // the craft with the given id, or nullptr if there is none
  [[nodiscard]] const craft::Craft *find_craft(CraftId id) const noexcept override;
  [[nodiscard]] std::uint64_t automatic_surface_reference_revision(CraftId id) const noexcept;

  // Re-align a craft's velocity and altitude reference mode to the scenario by
  // evaluating its current altitude against the boundary. Call this on craft
  // selection and on reload so the reference ui state matches the newly active
  // craft. Unlike the automatic in-flight evaluation, this overrides a manual
  // reference choice and does not drive the camera reference conversion.
  void reset_reference_mode(CraftId id) noexcept;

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
  // craft. A session is a request to simulate the craft at full detail; it does not imply the
  // craft can accept pilot commands. open_control returns nullopt only if the craft is unknown
  // or already has a session; command capability is enforced at the craft's end when a command
  // is delivered. The session starts attached. The universe owns session lifetimes.
  [[nodiscard]] std::optional<ControlSessionId> open_control(CraftId craft);
  void close_control(ControlSessionId id);
  // the open session controlling this craft, attached or detached, or invalid if none
  [[nodiscard]] ControlSessionId session_for_craft(CraftId craft) const noexcept;
  [[nodiscard]] ControlSession *control(ControlSessionId id) noexcept;
  [[nodiscard]] const ControlSession *control(ControlSessionId id) const noexcept;

  [[nodiscard]] const WarpStatus &warp() const noexcept;
  [[nodiscard]] bool autosteer_actuation_permitted(CraftId craft) const noexcept;
  [[nodiscard]] static std::span<const double> warp_ladder() noexcept;
  void submit(WorldCommand command) { controls_.submit(std::move(command)); }
  // Address a craft command by session ID. A stale ID reports missing_target at delivery.
  void submit(ControlSessionId session, CraftCommand command) {
    controls_.submit(session, std::move(command));
  }
  // Service resolves queued commands and boundaries without advancing time.
  // Paused service reconciles control at committed UT while leaving commands queued.
  StepResult step(StepRequest request = StepRequest::due);


  [[nodiscard]] const ParticleManager &particles() const noexcept { return particles_; }

  // Return the craft-owned effect frame, creating it at committed UT if needed.
  [[nodiscard]] CoordFrameHandle effect_frame(CraftId craft);

private:
  friend struct test::UniverseTickAccess;
  friend class PhysicsManager;
  friend class ParticleManager;
  friend struct test::UniversePhysicsAccess;
  friend class ControlSession;

  using AdvanceInterval = TickResult (*)(Universe &, double, bool, bool);
  StepResult step(StepRequest request, AdvanceInterval advance_interval);
  void select_warp(std::size_t index, StepResult &result);
  void discard_held_input();
  CommandRouter::Status apply_held_input(ControlSessionId id);
  void reconcile_actuation(std::vector<TickFact> &facts);
  void expire_detached_controls();

  struct MotionBoundaries;
  TickResult advance_motion(
      double dt_sec,
      bool pilot_locked,
      bool drain_craft_commands,
      bool apply_held = false,
      bool recover = false,
      MotionBoundaries *boundaries = nullptr,
      std::size_t atmospheric_search_steps = orbit::DEFAULT_ENCOUNTER_STEP_LIMIT
  );
  struct MotionInterval {
    double start;
    double duration;
    bool pilot_locked;
    bool apply_held;
    bool recover;
    bool subdivided{};
    bool actuation_prepared{};
    std::set<CraftId> changed;
    std::vector<TimedEventCandidate> terrain_candidates;
    std::set<CraftId> refused_surface_admission;
  };
  std::optional<BlockedTick> advance_motion_segment(
      double end_ut_sec, MotionInterval &interval, std::vector<TickFact> &facts
  );
  void prepare_plugin_interval(double duration, bool pilot_locked, bool subdivided);
  void prepare_subdivided_actuation(MotionInterval &interval, std::vector<TickFact> &facts);
  void apply_interval_input(MotionInterval &interval, std::vector<TickFact> &facts);
  void drain_landed_facts(std::vector<TickFact> &facts);
  void finish_motion_effects(double dt_sec, std::vector<TickFact> &facts);

  // drain commands in submission order. zero duration applies commands only.
  // positive duration preflights motion, advances craft, and publishes the new UT.
  // if preflight blocks, drained commands stay applied.
  TickResult tick_exact(double dt_sec);

  struct EncounterCache {
    std::uint64_t first_revision;
    std::uint64_t second_revision;
    double searched_through_ut_sec;
    std::vector<CraftApproach> approaches;
  };
  struct FrozenState {
    std::optional<orbit::OrbitState> last_valid;
    std::uint64_t seed_revision;
  };
  enum class MotionAuthority : std::uint8_t { rails, neighborhood, compound, landed };

  struct ReferenceAltitudeSample {
    orbit::OrbitState orbit;
    std::uint64_t seed_revision;
    bool below;
  };

  struct AtmosphericCache;
  struct CraftEntry {
    std::unique_ptr<craft::Craft> craft;
    orbit::OrbitState published_seed;
    std::uint64_t published_seed_revision;
    std::vector<physics::PartColliders> colliders{};
    std::optional<orbit::OrbitState> last_valid;
    std::optional<FrozenState> frozen;
    MotionAuthority motion_authority{MotionAuthority::rails};
    std::optional<LandedState> landed{};
    std::optional<std::pair<ControlSessionId, std::uint64_t>> landed_control{};
    std::optional<double> last_airtime_reset_ut_sec{};
    std::optional<TerrainContact> pending_touchdown{};
    std::optional<ReferenceAltitudeSample> reference_altitude{};
    std::uint64_t automatic_surface_reference_revision{};
    mutable std::shared_ptr<AtmosphericCache> atmosphere{};

    [[nodiscard]] bool solver_owns_motion() const noexcept {
      return motion_authority == MotionAuthority::neighborhood ||
             motion_authority == MotionAuthority::compound;
    }
  };

  [[nodiscard]] CoordFrameSnapshot landed_frame(const LandedState &landed, double ut_sec) const;
  [[nodiscard]] LiveOrbitSample sample_craft_orbit(
      const CraftEntry &entry, orbit::OriginId output_origin_id
  ) const;
  struct StageRelease {
    std::size_t part_index;
    std::size_t other_index;
    craft::PartAttachmentConfig link;
    Vec2d point_meters;
    Vec2d direction;
    double impulse_kg_m_per_s;
  };
  StageResult activate_stage(CraftId id) override;
  void separate_craft(CraftId id, std::span<const StageRelease> releases);
  void invalidate_prepared_plugins(CraftId id) noexcept;
  void publish_tick(double ut_sec) noexcept;
  void update_velocity_references() noexcept;
  void update_velocity_reference(
      CraftEntry &entry,
      const orbit::OrbitState &sample,
      std::uint64_t seed_revision,
      bool coast,
      bool reset = false
  ) noexcept;
  [[nodiscard]] CoordFrameHandle effect_frame(CraftId craft, bool create);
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
  std::unique_ptr<PhysicsManager> physics_manager_;
  // Keep prepared neighborhood inputs across a retry of the same interval.
  // Each map entry identifies an evaluated craft and its pre-burn inertia.
  struct PreparedPluginInterval {
    double start_ut_sec;
    double dt_sec;
    bool pilot_locked;
    bool subdivided;
    struct NeighborhoodActuation {
      double start_inertia;
      bool settled{};
      std::vector<double> load_angles;
      std::vector<craft::PartLoad> rotated_loads;
    };
    std::map<CraftId, NeighborhoodActuation> neighborhoods;
    std::set<CraftId> settled_rails;
  };
  std::vector<TickFact> landed_facts_;
  std::optional<PreparedPluginInterval> prepared_plugins_;
  std::unique_ptr<WarpManager> warp_manager_;
  ParticleManager particles_;
};

} // namespace flop::world
