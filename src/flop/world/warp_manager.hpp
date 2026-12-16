#pragma once

#include <functional>

#include "flop/world/universe.hpp"

namespace flop::world {

inline constexpr double CONTROLLABLE_WARP_LIMIT = 20.0;

class WarpManager {
public:
  [[nodiscard]] const WarpStatus &status() const noexcept { return status_; }
  [[nodiscard]] std::size_t resolve(
      std::span<CommandRouter::Result> commands, const std::function<bool()> &limited
  ) const;
  void select(std::size_t index, double ut_sec, StepResult &result);

private:
  WarpStatus status_;
};

} // namespace flop::world
