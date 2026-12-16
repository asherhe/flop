#include "flop/world/warp_manager.hpp"

#include <algorithm>
#include <array>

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

std::span<const double> Universe::warp_ladder() noexcept {
  return WARP_LADDER;
}

void WarpManager::select(std::size_t index, double ut_sec, StepResult &result) {
  if (status_.index == index) return;
  const auto selected = WARP_LADDER[index];
  result.facts.emplace_back(WarpChanged{ut_sec, status_.warp, selected});
  status_ = {index, selected, selected > CONTROLLABLE_WARP_LIMIT};
}

std::size_t WarpManager::resolve(
    std::span<CommandRouter::Result> commands, const std::function<bool()> &limited
) const {
  auto index = status_.index;
  std::optional<bool> physics_required;
  for (auto &entry : commands) {
    if (const auto *command = std::get_if<WorldCommand>(&entry.command)) {
      if (const auto *warp = std::get_if<StepWarp>(command)) {
        const auto requested = static_cast<std::size_t>(std::clamp(
            static_cast<std::int64_t>(index) + warp->steps,
            std::int64_t{0},
            static_cast<std::int64_t>(WARP_LADDER.size() - 1)
        ));
        if (requested > CONTROLLABLE_INDEX && index <= CONTROLLABLE_INDEX && !physics_required)
          physics_required = limited();
        index = requested > CONTROLLABLE_INDEX && index <= CONTROLLABLE_INDEX &&
                        physics_required.value_or(false)
                    ? CONTROLLABLE_INDEX
                    : requested;
        entry.warp =
            CommandRouter::Result::WarpSelection{WARP_LADDER[requested], WARP_LADDER[index]};
      } else {
        index = 0;
        entry.warp = CommandRouter::Result::WarpSelection{1.0, 1.0};
      }
    }
  }
  return index;
}

} // namespace flop::world
