#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <variant>
#include <vector>

#include "flop/physics/instant_response.hpp"
#include "flop/physics/physics_neighborhood.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/surface_frame.hpp"
#include "flop/world/terrain_forecast.hpp"
#include "flop/world/universe.hpp"

namespace flop::world {

// manual assemblies keep authority until handoff. event-driven assemblies start on rails
enum class LocalPhysicsPolicy : std::uint8_t { manual, event_driven };

inline constexpr double RAILS_QUIET_SEC = 0.25;

// coordinates the shared solver and each craft's handoff between physics and rails
class PhysicsManager {
  friend class Universe;

public:
  explicit PhysicsManager(PhysicsSettings settings);

  struct SolvedLocalMotion {
    orbit::OrbitState center_of_mass;
    double angular_momentum_kg_m2_per_s;
  };

  struct Outcome {
    double rails_start_inertia{};
    bool physics_event{};
    std::optional<SolvedLocalMotion> motion;

    void coast_if_needed(craft::Craft &craft, double dt_sec) const;
  };

  struct Active;

  struct PreparedFrameStep {
    std::variant<ComovingFrame::PreparedStep, SurfaceFrame::PreparedStep> step;

    [[nodiscard]] const CoordFrameStep &motion() const {
      return std::visit(
          [](const auto &prepared) -> const CoordFrameStep & { return prepared.motion(); }, step
      );
    }

    [[nodiscard]] std::optional<CoordFrameSnapshot> snapshot_at(double ut) const {
      return std::visit([ut](const auto &prepared) { return prepared.snapshot_at(ut); }, step);
    }

    void limit_to(double ut) {
      std::visit([ut](auto &prepared) { prepared.limit_to(ut); }, step);
    }
  };

  struct NeighborhoodStep {
    std::optional<PreparedFrameStep> frame_step;
    physics::AssemblySteps inputs;
    std::map<CraftId, orbit::OrbitState> certified_coast;
    std::map<CraftId, Outcome> outcomes;
    std::vector<physics::NeighborhoodContactSample> contacts;
    bool ground_certified{};
    std::optional<std::pair<BodyId, double>> terrain_coverage;
  };

  struct Step {
    std::vector<std::pair<Active *, NeighborhoodStep>> neighborhoods;
    std::vector<SurfaceGrouping> surface_grouping;
    std::map<CraftId, LandedWakeReason> landed_wakes;
    double reached_ut{};
    std::set<CraftId> changed;

    [[nodiscard]] bool contains(CraftId id) const;
    [[nodiscard]] const Outcome *outcome(CraftId id) const;
  };

  struct Member {
    physics::WeldSettings weld;
    LocalPhysicsPolicy policy;
    std::optional<double> quiet_since_ut{};
    bool managed{};
    double shadow_quiet_real_sec{};
    bool shadow_quiet_interrupted{};
  };

  struct Active {
    CraftId anchor_id;
    int substeps;
    RecenterThresholds recenter;
    using Frame = std::variant<ComovingFrame, SurfaceFrame>;
    Frame frame;
    physics::PhysicsNeighborhood world;
    std::map<CraftId, Member> members;
    bool surface_admitted{};

    Active(
        CraftId anchor,
        int count,
        const orbit::OriginHierarchy &origins,
        const orbit::OrbitState &state,
        const RecenterThresholds &thresholds,
        CollisionRepresentation representation = CollisionRepresentation::detailed,
        std::optional<Frame> requested_frame = {}
    );

    Active(
        const Active &source,
        const orbit::OriginHierarchy &origins,
        CollisionRepresentation representation,
        std::optional<Frame> replacement = {}
    );
    [[nodiscard]] std::optional<PreparedFrameStep> prepare_frame(
        const orbit::OriginHierarchy &origins, double next_ut_sec, bool retry
    ) const;
    [[nodiscard]] bool compound() const noexcept {
      return world.representation() == CollisionRepresentation::compound;
    }

    void add(
        Universe::CraftEntry &entry,
        const orbit::OrbitState &center,
        std::span<const physics::PartColliders> colliders,
        const physics::WeldSettings &weld,
        LocalPhysicsPolicy policy
    );

    [[nodiscard]] std::optional<BlockedTick> prepare(
        Universe &universe,
        NeighborhoodStep &step,
        double next_ut_sec,
        bool retry,
        std::span<const CraftId> excluded
    );
    // Harvest prepared loads and current masses. Plugin evaluation is owned
    // by Universe and has already run for this interval
    void collect_inputs(Universe &universe, NeighborhoodStep &step);
    [[nodiscard]] std::set<CraftId> solve(
        Universe &universe, NeighborhoodStep &step, bool checkpoint = false
    );
    void finish(
        Universe &universe,
        NeighborhoodStep &step,
        double next_ut_sec,
        const std::set<CraftId> *changed = nullptr
    );

  private:
    void commit(
        CraftId id,
        Universe::CraftEntry &entry,
        const Outcome &outcome,
        double next_ut_sec,
        bool publish_motion
    );
  };

  [[nodiscard]] const physics::PhysicsNeighborhood *neighborhood(CraftId id) const noexcept;
  void collect_inputs(Universe &universe, Step &step);
  void settle_supported_craft(Universe &universe);
  [[nodiscard]] bool wake_landed(Universe &universe, CraftId id, LandedWakeReason reason);
  [[nodiscard]] bool resolve_ground_event(
      Universe &universe, const TimedEventCandidate &event, std::vector<TickFact> &facts
  );
  [[nodiscard]] std::optional<TimedEventCandidate> instant_ground_event(
      const Universe &universe, CraftId craft_id, const TerrainForecast &forecast
  ) const;
  [[nodiscard]] std::vector<std::pair<CraftId, TerrainForecast>> forecast_ground(
      Universe &universe, const Step &step, double end_ut
  );
  [[nodiscard]] std::optional<BlockedTick> prepare_ground(
      Universe &universe,
      Step &step,
      double end_ut_sec,
      std::vector<TimedEventCandidate> &candidates
  );
  [[nodiscard]] std::vector<SurfaceAdmission> surface_admission(
      Universe &universe,
      const Step &step,
      double end_ut_sec,
      std::span<const std::pair<CraftId, TerrainForecast>> ground,
      const std::set<CraftId> &refused
  );
  [[nodiscard]] SurfaceAdmission apply_surface_admission(
      Universe &universe, SurfaceAdmission admission
  );
  [[nodiscard]] std::vector<std::pair<CraftId, CraftId>> prepared_clear_pass_links(
      const Universe &universe
  ) const;
  [[nodiscard]] std::optional<double> interaction_radius(
      const Universe &universe, CraftId id
  ) const;
  [[nodiscard]] std::optional<BlockedTick> prepare(
      Universe &universe,
      Step &step,
      double next_ut_sec,
      bool retry,
      std::span<const CraftId> excluded,
      const std::map<CraftId, orbit::OrbitState> &waking,
      std::span<const std::pair<CraftId, CraftId>> forced_links = {},
      bool checkpoint = false,
      std::span<const std::pair<CraftId, CraftId>> prepared_links = {}
  );
  [[nodiscard]] std::optional<BlockedTick> solve(
      Universe &universe,
      Step &step,
      double end_ut_sec,
      double limit,
      const std::function<std::optional<BlockedTick>(double)> &prepare_prefix
  );
  [[nodiscard]] std::optional<BlockedTick> reconsider_checkpoint(
      Universe &universe,
      const std::set<CraftId> &changed,
      double end_ut,
      std::vector<TickFact> &facts
  );
  void synchronize_committed_masses(Universe &universe, Step &step, const std::set<CraftId> &craft);
  void finish(Universe &universe, Step &step, double next_ut_sec, std::vector<TickFact> &facts);
  // Replace the resident neighborhood's frame at committed UT. A body selects
  // its surface frame. An empty selection returns the group to comoving flight.
  [[nodiscard]] bool transfer_frame(
      Universe &universe, CraftId member, std::optional<std::string_view> body
  );
  void select_regime(Universe &universe, bool rails_only);
  void update_shadow_residency(Universe &universe, double elapsed_real_sec);
  void session_expired(Universe &universe, CraftId id);
  [[nodiscard]] std::vector<WarpLimit> warp_limits(Universe &universe, bool preview_held);
  struct Subdivision {
    int intervals;
    double dt_sec;
  };
  [[nodiscard]] Subdivision subdivision(const WarpStatus &warp) const;

  using Pair = std::pair<CraftId, CraftId>;

  // A rapid pass whose contact falls inside the requested interval. The
  // caller advances to the contact epoch, resolves it against the committed
  // authorities, then advances the remainder.
  struct InstantEvent {
    Pair pair;
    double ut_sec;
  };
  [[nodiscard]] std::vector<InstantEvent> next_instant_events(
      Universe &universe, double end_ut_sec, std::vector<TickFact> &facts
  );
  [[nodiscard]] bool resolve_instant_event(
      Universe &universe, const InstantEvent &event, std::vector<TickFact> &facts
  );

  enum class BoundaryKind { physics, incomplete, warning };
  struct Boundary {
    Pair pair;
    double ut_sec;
    BoundaryKind kind;
    double entry_ut_sec{};
  };
  [[nodiscard]] std::vector<Boundary> boundaries(
      Universe &universe, double end_ut_sec, std::vector<TickFact> *facts = nullptr
  );
  // Published craft motion and order can change even when UT stays fixed.
  void invalidate_encounter_envelopes() noexcept { envelope_rows_.clear(); }
  [[nodiscard]] bool boundary_stops(Universe &universe, const Boundary &boundary) const;
  [[nodiscard]] bool report_boundaries(
      Universe &universe, std::span<const Boundary> boundaries, StepResult &result
  );

private:
  friend struct test::UniversePhysicsAccess;
  struct Transfer {
    CraftId id;
    Active *source;
    Active *destination;
    std::vector<physics::PartColliders> geometry{};
    std::map<CraftId, Member>::node_type incoming;
  };
  [[nodiscard]] std::unique_ptr<Active> make_landed_neighbor(
      Universe &universe, CraftId id, bool register_geometry = true
  );
  void complete_landed_wake(Universe &universe, CraftId id, Active &local, LandedWakeReason reason);
  [[nodiscard]] std::unique_ptr<Active> make_managed_shadow(
      Universe &universe,
      CraftId id,
      const orbit::OrbitState &center,
      std::optional<orbit::OriginId> surface_origin,
      CollisionRepresentation representation = CollisionRepresentation::detailed,
      bool register_geometry = true
  );
  void ensure_members(
      Universe &universe,
      CraftId &current,
      std::span<const CraftId> excluded,
      const std::map<CraftId, orbit::OrbitState> &waking,
      std::vector<CraftId> &deferred
  );
  [[nodiscard]] std::optional<BlockedTick> stage_regrouping(
      Universe &universe,
      Step &step,
      double next_ut_sec,
      std::vector<Transfer> &transfers,
      CraftId &current,
      bool retry,
      std::span<const CraftId> excluded,
      const std::map<CraftId, orbit::OrbitState> &waking,
      std::span<const Pair> forced_links,
      std::map<Pair, double> &linked_until,
      std::set<Pair> &mandatory_links,
      std::set<Pair> &proximity_links,
      bool checkpoint,
      std::span<const Pair> prepared_links
  );
  void commit_transfers(Universe &universe, Step &step, std::span<Transfer> transfers);
  void certify_coast(
      Universe &universe, const Active &local, NeighborhoodStep &step, double end_ut
  );
  void choose_anchor(const Universe &universe, Active &local) const;
  [[nodiscard]] std::optional<BlockedTick> rebound_links(
      Universe &universe,
      const std::set<CraftId> &changed,
      double end_ut_sec,
      std::vector<Pair> &links,
      std::vector<TickFact> &facts
  );
  static void copy_assembly(
      const Universe &universe,
      CraftId id,
      const physics::PhysicsNeighborhood &source,
      physics::PhysicsNeighborhood &destination
  );
  [[nodiscard]] bool controlled(const Universe &universe, CraftId id) const noexcept;
  [[nodiscard]] bool needs_detail(Universe &universe, CraftId id) const;
  [[nodiscard]] bool pair_needs_detail(Universe &universe, const Pair &pair) const;
  static bool has_geometry(const craft::Craft &craft);
  enum class MandatoryReason : std::uint8_t {
    actuation = 1u << 0,
    autosteer = 1u << 1,
    pending_part_load = 1u << 2,
    contact = 1u << 3,
    settling = 1u << 4,
    atmosphere = 1u << 5,
  };
  using MandatoryReasons = std::uint8_t;
  [[nodiscard]] static constexpr MandatoryReasons reason_bit(MandatoryReason reason) noexcept {
    return static_cast<MandatoryReasons>(reason);
  }
  [[nodiscard]] MandatoryReasons mandatory_reasons(
      Universe &universe, CraftId id, bool preview_held
  ) const;
  [[nodiscard]] bool requires_physics(Universe &universe, CraftId id, bool preview_held) const {
    return mandatory_reasons(universe, id, preview_held) != 0;
  }
  void start(
      Universe &universe,
      CraftId id,
      CraftId anchor_id,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      const RecenterThresholds &thresholds,
      int substeps,
      LocalPhysicsPolicy policy
  );
  void add_craft(
      Universe &universe,
      CraftId id,
      std::span<const physics::PartColliders> colliders,
      const physics::WeldSettings &weld,
      LocalPhysicsPolicy policy
  );
  void install_geometry(
      Universe &universe, CraftId id, std::vector<physics::PartColliders> colliders
  );
  [[nodiscard]] bool can_return_to_rails(const Universe &universe, CraftId id) const;
  bool return_to_rails(Universe &universe, CraftId id);
  bool return_to_rails_for_warp(Universe &universe);
  static void transfer_assembly(
      const Universe &universe,
      CraftId id,
      physics::PhysicsNeighborhood &source,
      physics::PhysicsNeighborhood &destination
  );
  void release_craft(Universe &universe, CraftId id);
  void handoff_to_rails(Universe &universe, CraftId id);
  static void assign_solver_authority(Universe::CraftEntry &entry, const Active &local);
  struct PhysicsSetup {
    CraftId anchor;
    int substeps;
    RecenterThresholds recenter;
    std::map<CraftId, Member> members;
  };
  PhysicsSettings settings_;
  std::map<BodyId, TerrainProfile> terrain_profiles_;
  std::map<std::pair<CraftId, BodyId>, TerrainForecast> terrain_plans_;
  [[nodiscard]] Active *primary() const noexcept;
  [[nodiscard]] Active *find(CraftId id) const noexcept;
  std::vector<std::unique_ptr<Active>> active_;
  std::map<CraftId, physics::ContactTiming> landed_support_;
  std::vector<PhysicsSetup> suspended_;
  struct EncounterEnvelope {
    Vec2d center;
    double radius;
  };
  // Entries follow Universe::craft_order() and are absent when the arc cannot be certified.
  using EnvelopeRow = std::vector<std::optional<EncounterEnvelope>>;
  [[nodiscard]] const EnvelopeRow &prepare_envelope_row(Universe &universe, double end_ut);
  [[nodiscard]] std::optional<EncounterEnvelope> build_envelope(
      const Universe &universe, CraftId id, double dt
  ) const;
  [[nodiscard]] static bool clearly_separated(
      const std::optional<EncounterEnvelope> &first,
      const std::optional<EncounterEnvelope> &second,
      double radius
  );
  std::map<double, EnvelopeRow> envelope_rows_;
  std::vector<std::optional<orbit::StateVectors>> body_samples_;
  std::optional<double> envelope_epoch_;
  std::map<Pair, double> warned_entries_;
  std::map<Pair, double> linked_until_;
  std::set<Pair> mandatory_links_;
  std::set<Pair> proximity_links_;
  // Observed when a shadow is released or deferred, for detecting a new attach request.
  // The session itself is owned by Universe and is unaffected by solver lifetime.
  struct ReleasedShadow {
    ControlSessionId session;
    std::uint64_t attachment_revision;
    std::optional<orbit::OriginId> surface_origin;
  };
  std::map<CraftId, ReleasedShadow> released_shadows_;
  void remember_released_shadow(const Universe &universe, CraftId id);
  [[nodiscard]] bool has_predicted_shadow_interaction(Universe &universe, CraftId id);
  std::map<Pair, bool> reported_physics_;
  struct CollisionEpisode {
    CollisionEpisodeId id;
    double last_contact_ut_sec;
  };
  // Craft identity outlives each solver and its Box2D contact handles.
  std::uint64_t next_collision_episode_{1};
  std::map<Pair, CollisionEpisode> collision_episodes_;
  void publish_collisions(Universe &universe, NeighborhoodStep &step, std::vector<TickFact> &facts);

  // Derived rapid-pass state, never persisted. A plan suppresses ordinary
  // admission for its pair until the pass resolves, passes clear, or is
  // recorded as unsafe. A pending event keeps a resident pair together.
  struct InstantPlanInput {
    std::uint64_t seed_revision;
    double angle_rad;
    double angular_momentum;
    craft::MassProperties mass;
    std::size_t geometry;
    std::size_t actuation;

    [[nodiscard]] bool changed_from(const InstantPlanInput &previous, double elapsed) const;
  };
  struct InstantPlan {
    enum class Kind { impact, clear_pass, unsafe_pass, resolved, ordinary_handoff };
    Kind kind{Kind::clear_pass};
    double approach_ut_sec{};
    double contact_ut_sec{};
    double relative_speed_m_per_s{};
    physics::InstantContact contact;
    InstantDiagnosticReason reason{InstantDiagnosticReason::inconclusive_localization};
    bool diagnostic_published{};
    double cast_ut_sec{};
    std::array<InstantPlanInput, 2> inputs{};

    [[nodiscard]] bool pending_event() const {
      return kind == Kind::impact || (kind == Kind::unsafe_pass && !diagnostic_published);
    }
  };
  std::map<Pair, InstantPlan> instant_plans_;
  void scan_instant_encounters(
      Universe &universe, double horizon_ut_sec, std::vector<TickFact> *facts
  );
  [[nodiscard]] bool instant_suppressed(const Pair &pair) const;
  [[nodiscard]] bool instant_participant(CraftId id, double now_ut_sec) const;
  [[nodiscard]] bool split_instant_pair(Universe &universe, const Pair &pair);
  [[nodiscard]] static std::optional<double> first_entry(
      Universe &universe,
      CraftId first,
      CraftId second,
      double radius,
      const CraftInteraction &prediction
  );
  [[nodiscard]] static orbit::StateVectors instant_trajectory_state(
      Universe &universe, CraftId id, double at, orbit::OriginId origin_id,
      double *angle_rad = nullptr, double *spin_rad_per_s = nullptr
  );
  [[nodiscard]] physics::InstantCraftState instant_state(
      Universe &universe, CraftId id, double approach_ut_sec, orbit::OriginId origin_id
  );
  struct InteractionRadius {
    Vec2d center;
    std::size_t geometry;
    double radius;
  };
  mutable std::map<CraftId, InteractionRadius> radius_cache_;
  bool rails_only_{};
};

} // namespace flop::world
