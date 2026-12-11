#include "flop/view/map_sweep.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace flop::view {
namespace {

// Together, the visible patches that would otherwise flash past keep this
// fraction of the pass, split evenly across the swept patches.
constexpr double minimum_pass_fraction = 0.20;

} // namespace

SweepTimeline SweepTimeline::make(std::span<const SweepPatch> patches) {
  // Sweep from the earliest to the latest visible moment. Everything between,
  // including offscreen and hidden patches, keeps its share of the time.
  double first = std::numeric_limits<double>::infinity();
  double last = -std::numeric_limits<double>::infinity();
  for (const auto &patch : patches) {
    for (const auto &interval : patch.visible) {
      first = std::min(first, interval.begin_ut);
      last = std::max(last, interval.end_ut);
    }
  }
  SweepTimeline timeline;
  if (!(first < last)) return timeline;

  struct Entry {
    std::size_t patch;
    double begin;
    double end;
    bool visible;
    double share{};
    bool raised{};
  };
  std::vector<Entry> entries;
  for (std::size_t i = 0; i < patches.size(); ++i) {
    const auto &patch = patches[i];
    const double begin = std::max(patch.begin_ut, first);
    const double end = std::min(patch.end_ut, last);
    if (end > begin) entries.push_back({i, begin, end, !patch.visible.empty()});
  }
  if (entries.empty()) return timeline;

  // Weight by duration, then raise any visible patch below its minimum and
  // share what remains among the others in proportion to their duration.
  const double minimum = minimum_pass_fraction / static_cast<double>(entries.size());
  for (bool changed = true; changed;) {
    changed = false;
    double free_duration = 0;
    std::size_t raised = 0;
    for (const auto &entry : entries) {
      if (entry.raised) ++raised;
      else free_duration += entry.end - entry.begin;
    }
    const double budget = 1 - static_cast<double>(raised) * minimum;
    for (auto &entry : entries) {
      if (entry.raised) continue;
      entry.share = free_duration > 0 ? budget * (entry.end - entry.begin) / free_duration : 0;
      if (entry.visible && entry.share < minimum) {
        entry.raised = true;
        entry.share = minimum;
        changed = true;
      }
    }
  }
  double total = 0;
  for (const auto &entry : entries)
    total += entry.share;

  double u = 0;
  for (const auto &entry : entries) {
    const double next = u + entry.share / total;
    const auto &patch = patches[entry.patch];
    const double period = patch.closed ? patch.end_ut - patch.begin_ut : 0;
    timeline.spans_.push_back({entry.patch, entry.begin, entry.end, u, next, period});
    u = next;
  }
  timeline.spans_.back().end_u = 1;

  const auto &only = timeline.spans_.front();
  const auto &patch = patches[only.patch];
  const double tolerance = 1e-9 * (patch.end_ut - patch.begin_ut);
  timeline.periodic_ = timeline.spans_.size() == 1 && patch.closed &&
                       only.begin_ut <= patch.begin_ut + tolerance &&
                       only.end_ut >= patch.end_ut - tolerance;
  return timeline;
}

std::optional<double> SweepTimeline::position(std::size_t patch, double ut) const {
  const auto span = std::ranges::find(spans_, patch, &Span::patch);
  if (span == spans_.end()) return std::nullopt;
  const double duration = span->end_ut - span->begin_ut;
  // A repeating lap continues past its seam into the next pass.
  if (periodic_) return (ut - span->begin_ut) / duration;
  if (span->period > 0 && ut > span->end_ut) ut -= span->period;
  const double fraction = std::clamp((ut - span->begin_ut) / duration, 0.0, 1.0);
  return std::lerp(span->begin_u, span->end_u, fraction);
}

} // namespace flop::view
