#include "flop/world/control_manager.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>

#include "flop/craft/craft.hpp"
#include "flop/craft/plugins/plugins.hpp"

namespace flop::world {

std::vector<ControlManager::Result> ControlManager::apply_commands() {
  std::vector<ControlManager::Result> results;
  results.reserve(pending_.size());
  // take the queue so commands submitted during execution (none today) wait for
  // the next drain, and so the manager is left empty afterward
  std::vector<ControlManager::Command> commands;
  commands.swap(pending_);

  for (auto &command : commands) {
    const ControlManager::Status status = std::visit(
        [&](auto &value) -> ControlManager::Status {
          using T = std::decay_t<decltype(value)>;
          if constexpr (std::is_same_v<T, ControlManager::SelectCraft>) {
            if (access_->find_craft(value.craft) == nullptr) {
              return ControlManager::Status::missing_target;
            }
            if (value.craft != active_craft_) {
              // leaving a craft neutralizes its held input so it coasts on its
              // persistent throttle
              clear_active_pilot_input();
              active_craft_ = value.craft;
            }
            return ControlManager::Status::applied;
          } else if constexpr (std::is_same_v<T, ToggleAutoSteer>) {
            auto *active = access_->mutable_craft(active_craft_);
            auto *pod = active ? active->find_auto_steer_command() : nullptr;
            if (!pod) return Status::unsupported;
            pod->set_auto_steer_enabled(
                !pod->auto_steer_enabled(), active->newtonian().angle_rad()
            );
            return Status::applied;
          } else if constexpr (
              std::is_same_v<T, AimAutoSteer> || std::is_same_v<T, SelectAutoSteerHold>
          ) {
            auto *active = access_->mutable_craft(value.craft);
            if (!active) return Status::missing_target;
            auto *pod = active->find_auto_steer_command();
            if (value.craft != active_craft_ || !pod || !pod->auto_steer_enabled() ||
                !std::isfinite(value.angle_rad))
              return Status::unsupported;

            if constexpr (std::is_same_v<T, AimAutoSteer>) {
              pod->set_auto_steer_mode(craft::AutoSteerMode::manual);
              pod->set_auto_steer_target(value.angle_rad);
            } else {
              pod->select_auto_steer_hold(value.mode, value.angle_rad);
            }
            return Status::applied;
          } else if (pilot_locked_) {
            return ControlManager::Status::unsupported;
          } else if constexpr (std::is_same_v<T, ControlManager::SetThrottle>) {
            craft::Craft *active = access_->mutable_craft(active_craft_);
            if (active == nullptr) {
              return ControlManager::Status::unsupported;
            }
            active->control().set_throttle(std::clamp(value.throttle, 0.0, 1.0));
            return ControlManager::Status::applied;
          } else {
            static_assert(std::is_same_v<T, ControlManager::SetPluginEnabled>, "unhandled command");
            craft::Craft *target = access_->mutable_craft(value.target.craft);
            if (target == nullptr) {
              return ControlManager::Status::missing_target;
            }
            craft::Part *part = target->find_part(value.target.part);
            if (part == nullptr) {
              return ControlManager::Status::missing_target;
            }
            craft::plugin::PartPlugin *plugin = part->find_plugin(value.target.plugin);
            if (plugin == nullptr) {
              return ControlManager::Status::missing_target;
            }
            plugin->set_enabled(value.enabled);
            return ControlManager::Status::applied;
          }
        },
        command
    );
    results.push_back({std::move(command), status});
  }
  return results;
}

void ControlManager::advance_auto_steer(double real_dt_sec) {
  if (auto *active = access_->mutable_craft(active_craft_)) {
    if (auto *pod = active->find_auto_steer_command()) pod->advance_auto_steer(real_dt_sec);
  }
}

void ControlManager::clear_active_pilot_input() {
  if (auto *active = access_->mutable_craft(active_craft_)) {
    active->control().set_steering(0.0);
  }
}

void ControlManager::set_pilot_locked(bool locked) {
  if (locked && !pilot_locked_) {
    pilot_sample_ = {};
    apply_pilot_sample();
  }
  pilot_locked_ = locked;
}

void ControlManager::apply_pilot_sample() {
  if (pilot_locked_) return;
  if (auto *active = access_->mutable_craft(active_craft_)) {
    active->control().set_throttle(pilot_sample_.throttle);
    active->control().set_steering(pilot_sample_.steering);
  }
}

} // namespace flop::world
