#include "flop/world/warp_manager.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <ranges>
#include <stdexcept>

#include "flop/craft/plugins/plugins.hpp"

namespace flop::world {
namespace {

// clang-format off
constexpr std::array WARP_LADDER{
    1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 300.0,
    1e3, 3e3, 1e4, 3e4, 1e5, 3e5, 1e6, 3e6, 1e7, 3e7, 1e8,
};
// clang-format on
constexpr std::size_t CONTROLLABLE_INDEX = 4;
static_assert(WARP_LADDER[CONTROLLABLE_INDEX] == CONTROLLABLE_WARP_LIMIT);

} // namespace

bool WarpManager::requires_physics(Universe &universe, CraftId id, bool preview_held) const {
  const auto &craft = universe.craft(id);
  auto control = craft.control();
  control.reset_steering();
  if (preview_held) {
    const auto *session = universe.control(universe.session_for_craft(id));
    if (session && session->attached()) {
      const auto &input = session->held();
      if (std::isfinite(input.throttle_delta) && std::isfinite(input.steering) &&
          (!input.throttle_set || std::isfinite(*input.throttle_set))) {
        if (input.throttle_set) control.set_throttle(*input.throttle_set);
        else control.integrate_throttle(input.throttle_delta);
        control.set_steering(input.steering);
      }
    }
  }

  for (const auto &part : craft.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      const auto *pod = dynamic_cast<const craft::plugin::CommandPlugin *>(plugin.get());
      if (!pod || !pod->enabled() || !pod->auto_steer_enabled()) continue;
      if (const auto sample = universe.sample_live_craft(id)) {
        pod->preview_steering(
            craft,
            control,
            {sample->ut_sec,
             NOMINAL_STEP_SEC,
             sample->output_origin_id,
             sample->state,
             false,
             orbit::orbital_orientation(sample->state)}
        );
      }
    }
  }
  // Actuator eligibility reads manual steering. Supply the realized control response.
  control.set_steering(control.steering());
  if (craft.requires_controllable_warp(control) || !craft.newtonian().pending_part_loads().empty())
    return true;

  const auto *local = universe.local_physics_.get();
  if (!local || !local->world.contains(id)) return false;
  const auto &member = local->members.at(id);
  return local->world.has_touching_contacts(id) || local->world.had_contact_impulse(id) ||
         (member.authoritative &&
          (!member.quiet_since_ut || universe.ut_sec() - *member.quiet_since_ut < RAILS_QUIET_SEC));
}

void WarpManager::discard_held_input(Universe &universe) const {
  for (const auto id : universe.craft_ids()) {
    if (auto *session = universe.control(universe.session_for_craft(id))) {
      session->held_ = {};
    }
  }
}

void WarpManager::select(Universe &universe, std::size_t index, StepResult &result) {
  const auto selected = WARP_LADDER[index];
  const bool rails_only = selected > CONTROLLABLE_WARP_LIMIT;
  if (rails_only && !status_.rails_only) {
    if (const auto *local = universe.local_physics_.get()) {
      physics_setup_.emplace(
          PhysicsSetup{
              local->anchor_id, local->substeps, local->recenter, local->members, local->waiting
          }
      );
      if (!universe.return_to_rails_for_warp()) {
        throw std::logic_error("Local physics is not at committed UT");
      }
    }
    discard_held_input(universe);
  } else if (!rails_only && status_.rails_only && physics_setup_) {
    const auto &setup = *physics_setup_;
    const auto anchor = universe.sample_live_craft(setup.anchor).value();
    auto local = std::make_unique<Universe::LocalPhysics>(
        setup.anchor,
        setup.substeps,
        universe.origins_,
        orbit::OrbitState{anchor.ut_sec, anchor.state, anchor.output_origin_id},
        setup.recenter
    );
    local->waiting = setup.waiting;
    for (const auto &[id, member] : setup.members) {
      if (member.automatic) {
        local->waiting.emplace(
            id, Universe::LocalPhysics::Member{member.weld, member.policy, false, {}, true}
        );
      } else {
        auto &entry = universe.craft_.at(id);
        const auto sample = universe.sample_live_craft(id).value();
        local->add(
            entry,
            {sample.ut_sec, sample.state, sample.output_origin_id},
            entry.colliders,
            member.weld,
            member.policy
        );
      }
    }
    universe.local_physics_ = std::move(local);
    physics_setup_.reset();
  }
  if (status_.index != index) {
    result.facts.emplace_back(WarpChanged{universe.ut_sec(), status_.warp, selected});
    status_.index = index;
    status_.warp = selected;
    status_.rails_only = rails_only;
    universe.controls_.set_pilot_locked(rails_only);
  }
}

void WarpManager::step(Universe &universe, StepRequest request, StepResult &result) {
  const bool locked_at_entry = status_.rails_only;
  if (locked_at_entry) discard_held_input(universe);

  auto index = status_.index;
  std::optional<bool> physics_required;
  for (auto &entry : result.commands) {
    if (const auto *command = std::get_if<WorldCommand>(&entry.command)) {
      if (const auto *warp = std::get_if<StepWarp>(command)) {
        const auto requested = static_cast<std::size_t>(std::clamp(
            static_cast<std::int64_t>(index) + warp->steps,
            std::int64_t{0},
            static_cast<std::int64_t>(WARP_LADDER.size() - 1)
        ));
        if (requested > CONTROLLABLE_INDEX && index <= CONTROLLABLE_INDEX) {
          if (!physics_required) {
            physics_required = std::ranges::any_of(universe.craft_ids(), [&](CraftId id) {
              return requires_physics(universe, id, !locked_at_entry);
            });
            if (!*physics_required) {
              physics_required = std::ranges::any_of(
                  boundaries(universe, universe.ut_sec()), [&](const Boundary &boundary) {
                    return boundary.kind != BoundaryKind::warning &&
                           can_admit(universe, boundary.pair, boundary.ut_sec);
                  }
              );
            }
          }
          index = *physics_required ? CONTROLLABLE_INDEX : requested;
        } else {
          index = requested;
        }
        entry.warp =
            CommandRouter::Result::WarpSelection{WARP_LADDER[requested], WARP_LADDER[index]};
      } else if (std::holds_alternative<CancelWarp>(*command)) {
        index = 0;
        entry.warp = CommandRouter::Result::WarpSelection{1.0, 1.0};
      } else if (std::holds_alternative<TogglePause>(*command)) {
        status_.paused = !status_.paused;
        result.facts.emplace_back(PauseChanged{universe.ut_sec(), status_.paused});
        if (!status_.paused) pending_single_steps_ = 0;
      } else if (status_.paused) {
        ++pending_single_steps_;
      } else {
        entry.status = CommandRouter::Status::unsupported;
      }
    }
  }
  select(universe, index, result);

  const bool offered_motion =
      status_.paused ? pending_single_steps_ > 0 : request == StepRequest::due;
  if (!offered_motion) {
    const auto due = boundaries(universe, universe.ut_sec());
    if (report_boundaries(universe, due, result)) pending_single_steps_ = 0;
    return;
  }
  if (status_.paused) --pending_single_steps_;

  bool apply_held = !locked_at_entry && !status_.rails_only;
  const double start_ut_sec = universe.ut_sec();
  const int intervals = status_.rails_only ? 1 : static_cast<int>(status_.warp);
  const double dt_sec = status_.rails_only ? status_.warp * NOMINAL_STEP_SEC : NOMINAL_STEP_SEC;
  const auto boundary_fact_count = result.facts.size();
  for (int interval = 0; interval < intervals; ++interval) {
    const double now = universe.ut_sec();
    const auto due = boundaries(universe, now + dt_sec);
    const auto stop = std::ranges::find_if(due, [&](const Boundary &boundary) {
      return boundary_stops(universe, boundary);
    });
    const double duration = stop == due.end() ? dt_sec : stop->ut_sec - now;
    const auto first_fact = result.facts.size();
    if (duration > 0) {
      if (apply_held) {
        for (const auto id : universe.craft_ids()) {
          const auto *session = universe.control(universe.session_for_craft(id));
          if (session && session->attached()) (void)universe.apply_held_input(session->id());
        }
        apply_held = false;
      }
      auto tick = universe.advance_motion(duration, status_.rails_only);
      if (tick.blocked) {
        result.facts.resize(boundary_fact_count);
        result.blocked = std::move(tick.blocked);
        pending_single_steps_ = 0;
        return;
      }
      result.facts.insert(
          result.facts.end(),
          std::make_move_iterator(tick.facts.begin()),
          std::make_move_iterator(tick.facts.end())
      );
    }
    const bool stopped = report_boundaries(universe, due, result);
    std::stable_sort(
        result.facts.begin() + first_fact,
        result.facts.end(),
        [](const TickFact &first, const TickFact &second) {
          return std::visit([](const auto &fact) { return fact.ut_sec; }, first) <
                 std::visit([](const auto &fact) { return fact.ut_sec; }, second);
        }
    );
    if (stopped) {
      pending_single_steps_ = 0;
      break;
    }
  }
  result.advanced = universe.ut_sec() > start_ut_sec;
}

} // namespace flop::world
