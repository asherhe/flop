#include "flop/world/command_router.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"

namespace flop::world {

std::vector<CommandRouter::Result> CommandRouter::apply_commands() {
  return drain(false);
}

bool CommandRouter::has_pending(ControlSessionId session) const {
  return std::ranges::any_of(pending_, [session](const auto &entry) {
    return entry.session == session;
  });
}

std::vector<CommandRouter::Result> CommandRouter::drain(
    bool include_world_commands, bool reference_only
) {
  std::erase_if(auto_steer_aims_, [&](const auto &entry) {
    return access_->session_craft(entry.first) == CraftId::invalid;
  });
  std::vector<CommandRouter::Result> results;
  results.reserve(pending_.size());
  // take the queue so commands submitted during execution (none today) wait for
  // the next drain, and so the manager is left empty afterward
  std::vector<PendingCommand> commands;
  commands.swap(pending_);

  for (auto &entry : commands) {
    if (reference_only) {
      const auto *craft_command = std::get_if<CraftCommand>(&entry.command);
      if (!craft_command ||
          (!std::holds_alternative<ToggleVelocityReference>(*craft_command) &&
           !std::holds_alternative<ToggleAltitudeReference>(*craft_command) &&
           !(pilot_locked_ && std::holds_alternative<ActivateStage>(*craft_command)))) {
        pending_.push_back(std::move(entry));
        continue;
      }
    }
    if (std::holds_alternative<WorldCommand>(entry.command)) {
      if (include_world_commands)
        results.push_back({entry.session, std::move(entry.command), Status::applied, {}});
      else pending_.push_back(std::move(entry));
      continue;
    }
    // Resolve the session's craft at delivery. A command never follows a controller to
    // another craft, and a vanished session or craft fails cleanly.
    const CraftId craft_id = access_->session_craft(entry.session);
    craft::Craft *recipient =
        craft_id == CraftId::invalid ? nullptr : access_->mutable_craft(craft_id);
    const CommandRouter::Status status =
        recipient == nullptr
            ? Status::missing_target
            : std::visit(
                  [&](auto &value) -> CommandRouter::Status {
                    using T = std::decay_t<decltype(value)>;
                    if constexpr (std::is_same_v<T, ActivateStage>) {
                      if (pilot_locked_) return Status::pilot_locked;
                      switch (access_->activate_stage(craft_id)) {
                      case StageResult::applied: return Status::applied;
                      case StageResult::pilot_locked: return Status::pilot_locked;
                      case StageResult::admission_failed: return Status::stage_admission_failed;
                      case StageResult::unsupported: return Status::unsupported;
                      }
                      return Status::unsupported;
                    } else if constexpr (std::is_same_v<T, ToggleVelocityReference>) {
                      const auto reference = recipient->velocity_reference();
                      recipient->set_velocity_reference(
                          reference == craft::VelocityReference::orbital
                              ? craft::VelocityReference::surface
                              : craft::VelocityReference::orbital
                      );
                      return Status::applied;
                    } else if constexpr (std::is_same_v<T, ToggleAltitudeReference>) {
                      const auto reference = recipient->altitude_reference();
                      recipient->set_altitude_reference(
                          reference == craft::AltitudeReference::datum
                              ? craft::AltitudeReference::terrain
                              : craft::AltitudeReference::datum
                      );
                      return Status::applied;
                    } else if constexpr (std::is_same_v<T, ToggleAutoSteer>) {
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod) return Status::unsupported;
                      pod->set_auto_steer_enabled(
                          !pod->auto_steer_enabled(), recipient->newtonian().angle_rad()
                      );
                      return Status::applied;
                    } else if constexpr (
                        std::is_same_v<T, BeginAutoSteerAim> ||
                        std::is_same_v<T, CommitAutoSteerAim>
                    ) {
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod || !std::isfinite(value.angle_rad)) return Status::unsupported;
                      if constexpr (std::is_same_v<T, BeginAutoSteerAim>) {
                        auto_steer_aims_.try_emplace(
                            entry.session,
                            AutoSteerSnapshot{
                                pod->auto_steer_enabled(),
                                pod->auto_steer_mode(),
                                pod->auto_steer_target_rad()
                            }
                        );
                      } else auto_steer_aims_.erase(entry.session);
                      pod->set_auto_steer_enabled(true, recipient->newtonian().angle_rad());
                      if (!pod->auto_steer_enabled()) return Status::unsupported;
                      pod->set_auto_steer_mode(craft::AutoSteerMode::manual);
                      pod->set_auto_steer_target(value.angle_rad);
                      return Status::applied;
                    } else if constexpr (std::is_same_v<T, CancelAutoSteerAim>) {
                      const auto saved = auto_steer_aims_.find(entry.session);
                      auto *pod = recipient->find_auto_steer_command();
                      if (saved == auto_steer_aims_.end() || !pod) return Status::unsupported;
                      const auto previous = saved->second;
                      auto_steer_aims_.erase(saved);
                      pod->set_auto_steer_enabled(
                          previous.enabled, recipient->newtonian().angle_rad()
                      );
                      pod->set_auto_steer_mode(previous.mode);
                      pod->set_auto_steer_target(previous.angle_rad);
                      return Status::applied;
                    } else if constexpr (
                        std::is_same_v<T, AimAutoSteer> || std::is_same_v<T, SelectAutoSteerHold>
                    ) {
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod || !pod->auto_steer_enabled() || !std::isfinite(value.angle_rad))
                        return Status::unsupported;
                      if constexpr (std::is_same_v<T, AimAutoSteer>) {
                        pod->set_auto_steer_mode(craft::AutoSteerMode::manual);
                        pod->set_auto_steer_target(value.angle_rad);
                      } else {
                        pod->select_auto_steer_hold(value.mode, value.angle_rad);
                      }
                      return Status::applied;
                    } else if constexpr (std::is_same_v<T, SetManeuverGuidance>) {
                      // Guidance only aims autosteer; it never changes mode or enablement.
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod) return Status::unsupported;
                      pod->track_maneuver_direction(value.direction);
                      return Status::applied;
                    } else if constexpr (std::is_same_v<T, EndManeuverGuidance>) {
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod) return Status::unsupported;
                      pod->clear_maneuver_guidance();
                      return Status::applied;
                    } else if (pilot_locked_) {
                      return CommandRouter::Status::unsupported;
                    } else if constexpr (std::is_same_v<T, SetThrottle>) {
                      // Pilot throttle is a command routed through a command plugin. A craft
                      // with none cannot accept it; its retained throttle is left untouched so a
                      // separated, uncommanded fragment keeps burning under its standing state.
                      if (!recipient->has_command_plugin()) return Status::unsupported;
                      if (!std::isfinite(value.throttle)) return Status::unsupported;
                      recipient->control().set_throttle(value.throttle);
                      return CommandRouter::Status::applied;
                    } else {
                      static_assert(std::is_same_v<T, SetPluginEnabled>, "unhandled command");
                      craft::Part *part = recipient->find_part(value.target.part);
                      if (part == nullptr) return CommandRouter::Status::missing_target;
                      craft::plugin::PartPlugin *plugin = part->find_plugin(value.target.plugin);
                      if (plugin == nullptr) return CommandRouter::Status::missing_target;
                      plugin->set_enabled(value.enabled);
                      return CommandRouter::Status::applied;
                    }
                  },
                  std::get<CraftCommand>(entry.command)
              );
    results.push_back({entry.session, std::move(entry.command), status, {}});
  }
  return results;
}

CommandRouter::Status CommandRouter::apply_held_input(
    ControlSessionId session, const HeldInput &input
) {
  const CraftId craft_id = access_->session_craft(session);
  auto *target = craft_id == CraftId::invalid ? nullptr : access_->mutable_craft(craft_id);
  if (!target) return Status::missing_target;
  // Held throttle and steering are pilot commands routed through a command plugin. A craft with
  // none refuses them, leaving its retained throttle and steering undisturbed so a separated,
  // uncommanded fragment keeps its standing state.
  if (!target->has_command_plugin()) return Status::unsupported;
  if (pilot_locked_ || !std::isfinite(input.throttle_delta) || !std::isfinite(input.steering) ||
      (input.throttle_set && !std::isfinite(*input.throttle_set)))
    return Status::unsupported;
  // Absolute set takes precedence for this step; otherwise the rate advances the persistent
  // throttle against its current value, the single source of truth.
  if (input.throttle_set) target->control().set_throttle(*input.throttle_set);
  else target->control().integrate_throttle(input.throttle_delta);
  target->control().set_steering(input.steering);
  return Status::applied;
}

void CommandRouter::set_pilot_locked(bool locked) noexcept {
  if (locked && !pilot_locked_)
    for (const auto id : access_->craft_order())
      release_steering(id);
  pilot_locked_ = locked;
}

void CommandRouter::release_steering(CraftId craft) {
  if (auto *target = access_->mutable_craft(craft)) target->control().set_steering(0);
}
} // namespace flop::world
