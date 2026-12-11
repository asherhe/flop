#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "flop/view/trajectory_path.hpp"

namespace flop::view {

// One forecast patch as the sweep sees it. Patches arrive in travel order.
struct SweepPatch {
  double begin_ut;
  double end_ut;
  // A closed patch is one complete lap that can repeat without a seam.
  bool closed{};
  // Visible centerline times across every drawn placement of the patch.
  std::vector<TrajectoryInterval> visible{};
};

// Maps route time to the pulse's position in one pass, from 0 to 1.
class SweepTimeline {
public:
  struct Span {
    std::size_t patch;
    double begin_ut;
    double end_ut;
    double begin_u;
    double end_u;
    // Lap duration of a closed patch, or zero for an open one.
    double period;
  };

  [[nodiscard]] static SweepTimeline make(std::span<const SweepPatch> patches);

  // Position in the pass, or nothing when the patch lies outside the swept time.
  [[nodiscard]] std::optional<double> position(std::size_t patch, double ut) const;
  [[nodiscard]] std::span<const Span> spans() const { return spans_; }
  [[nodiscard]] bool empty() const { return spans_.empty(); }
  // The pass covers exactly one complete lap, so its end meets its start.
  [[nodiscard]] bool periodic() const { return periodic_; }

private:
  std::vector<Span> spans_;
  bool periodic_{};
};

} // namespace flop::view
