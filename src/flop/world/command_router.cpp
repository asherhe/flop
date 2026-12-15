#include "flop/world/command_router.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"

namespace flop::world {

std::vector<CommandRouter::Result> CommandRouter::apply_commands() {
  std::vector<CommandRouter::Result> results;
  results.reserve(pending_.size());
  // take the queue so commands submitted during execution (none today) wait for
  // the next drain, and so the manager is left empty afterward
  std::vector<PendingCommand> commands;
  commands.swap(pending_);

  for (auto &entry : commands) {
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
                    if constexpr (std::is_same_v<T, ToggleAutoSteer>) {
                      auto *pod = recipient->find_auto_steer_command();
                      if (!pod) return Status::unsupported;
                      pod->set_auto_steer_enabled(
                          !pod->auto_steer_enabled(), recipient->newtonian().angle_rad()
                      );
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
                    } else if (pilot_locked_) {
                      return CommandRouter::Status::unsupported;
                    } else if constexpr (std::is_same_v<T, SetThrottle>) {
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
                  entry.command
              );
    results.push_back({entry.session, std::move(entry.command), status});
  }
  return results;
}

CommandRouter::Status CommandRouter::apply_held_input(
    ControlSessionId session, const HeldInput &input
) {
  const CraftId craft_id = access_->session_craft(session);
  auto *target = craft_id == CraftId::invalid ? nullptr : access_->mutable_craft(craft_id);
  if (!target) return Status::missing_target;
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

void CommandRouter::advance_auto_steer(double real_dt_sec) {
  for (const auto id : access_->craft_order()) {
    auto *craft = access_->mutable_craft(id);
    if (auto *pod = craft->find_auto_steer_command()) pod->advance_auto_steer(real_dt_sec);
  }
}

void CommandRouter::track_maneuver(CraftId id, std::optional<Vec2d> direction) {
  auto *target = access_->mutable_craft(id);
  auto *pod = target ? target->find_auto_steer_command() : nullptr;
  if (pod && pod->auto_steer_enabled() && pod->auto_steer_mode() == craft::AutoSteerMode::maneuver)
    pod->track_maneuver_direction(direction);
}

void CommandRouter::end_maneuver_hold(CraftId id) {
  auto *target = access_->mutable_craft(id);
  auto *pod = target ? target->find_auto_steer_command() : nullptr;
  if (pod && pod->auto_steer_mode() == craft::AutoSteerMode::maneuver)
    pod->set_auto_steer_mode(craft::AutoSteerMode::manual);
}

void CommandRouter::release_steering(CraftId craft) {
  if (auto *target = access_->mutable_craft(craft)) target->control().set_steering(0);
}
} // namespace flop::world
