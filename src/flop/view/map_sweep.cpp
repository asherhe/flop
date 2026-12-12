#include "flop/view/map_sweep.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace flop::view {
namespace {

// Together, the visible patches that would otherwise flash past keep this
// fraction of the pass, split evenly across the swept patches.
constexpr double minimum_pass_fraction = 0.20;

std::vector<TrajectoryInterval> offscreen_gaps(std::vector<TrajectoryInterval> visible) {
  if (visible.size() < 2) return {};
  std::ranges::sort(visible, {}, &TrajectoryInterval::begin_ut);
  std::vector<TrajectoryInterval> gaps;
  double covered_end = visible.front().end_ut;
  for (const auto &interval : visible) {
    if (covered_end < interval.begin_ut) gaps.push_back({covered_end, interval.begin_ut});
    covered_end = std::max(covered_end, interval.end_ut);
  }
  return gaps;
}

double sweep_duration(double begin, double end, std::span<const TrajectoryInterval> gaps) {
  double duration = 0;
  for (const auto &gap : gaps) {
    if (end <= gap.begin_ut) break;
    duration += gap.begin_ut - begin;
    begin = std::min(end, gap.end_ut);
  }
  return duration + (end - begin);
}

} // namespace

SweepTimeline SweepTimeline::make(std::span<const SweepPatch> patches) {
  // Sweep from the earliest to the latest visible moment.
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
    Span span;
    double duration;
    bool visible;
    double share{};
    bool raised{};
  };
  std::vector<Entry> entries;
  for (std::size_t i = 0; i < patches.size(); ++i) {
    const auto &patch = patches[i];
    const double begin = std::max(patch.begin_ut, first);
    const double end = std::min(patch.end_ut, last);
    if (end <= begin) continue;
    Span span{i, begin, end, 0, 0};
    // A final arrival lap can return to the same view months later. Skip its
    // invisible middle so each visible arc gets time for the head to cross it.
    // The union across placements keeps the same clock for both copies.
    if (i != 0 && i + 1 == patches.size() && patch.closed)
      span.offscreen_gaps = offscreen_gaps(patch.visible);
    const double duration = sweep_duration(begin, end, span.offscreen_gaps);
    entries.push_back({std::move(span), duration, !patch.visible.empty()});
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
      else free_duration += entry.duration;
    }
    const double budget = 1 - static_cast<double>(raised) * minimum;
    for (auto &entry : entries) {
      if (entry.raised) continue;
      entry.share = free_duration > 0 ? budget * entry.duration / free_duration : 0;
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
  for (auto &entry : entries) {
    const double next = u + entry.share / total;
    entry.span.begin_u = u;
    entry.span.end_u = next;
    timeline.spans_.push_back(std::move(entry.span));
    u = next;
  }
  timeline.spans_.back().end_u = 1;

  const auto &only = timeline.spans_.front();
  const auto &patch = patches[only.patch];
  const double tolerance = 1e-9 * (patch.end_ut - patch.begin_ut);
  timeline.periodic_ = timeline.spans_.size() == 1 && patch.closed && only.offscreen_gaps.empty() &&
                       only.begin_ut <= patch.begin_ut + tolerance &&
                       only.end_ut >= patch.end_ut - tolerance;
  if (timeline.periodic_ && patch.orbit_epoch) {
    const double period = only.end_ut - only.begin_ut;
    timeline.periodic_offset_ = std::fmod(only.begin_ut - *patch.orbit_epoch, period) / period;
    if (timeline.periodic_offset_ < 0) timeline.periodic_offset_ += 1;
  }
  return timeline;
}

std::optional<double> SweepTimeline::position(std::size_t patch, double ut) const {
  const auto span = std::ranges::find(spans_, patch, &Span::patch);
  if (span == spans_.end()) return std::nullopt;
  // A repeating lap continues past its seam into the next pass.
  if (periodic_)
    return periodic_offset_ + (ut - span->begin_ut) / (span->end_ut - span->begin_ut);
  const auto elapsed = [&](double t) {
    return sweep_duration(span->begin_ut, t, span->offscreen_gaps);
  };
  const double fraction =
      elapsed(std::clamp(ut, span->begin_ut, span->end_ut)) / elapsed(span->end_ut);
  return std::lerp(span->begin_u, span->end_u, fraction);
}

} // namespace flop::view
