#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>

#include "flop/math/vec2.hpp"
#include "flop/utils/noise.hpp"
#include "flop/view/orthographic_projection.hpp"

namespace flop::view {

// Position is relative to the unshaken camera in its anchor axes.
struct ScreenShakeSource {
  Vec2d position_meters;
  double output_fraction;
  double factor;
  double frequency_hz;
  std::uint64_t seed;
};

inline constexpr double SCREEN_SHAKE_CAP_PIXELS = 16.0;
// Factor is the amplitude in pixels at full output and this reference distance.
inline constexpr double SCREEN_SHAKE_REFERENCE_METERS = 4.0;
// TODO: replace this temporary minimum with the engine part's physical dimensions.
inline constexpr double SCREEN_SHAKE_MIN_DISTANCE_METERS = 0.5;

inline Vec2d screen_shake_offset(
    std::span<const ScreenShakeSource> sources,
    Viewport viewport,
    double pixels_per_meter,
    double time_sec,
    double cap_pixels = SCREEN_SHAKE_CAP_PIXELS
) {
  if (viewport.width <= 0 || viewport.height <= 0 || !(pixels_per_meter > 0.0) ||
      !std::isfinite(pixels_per_meter) || !std::isfinite(time_sec) || !(cap_pixels > 0.0) ||
      !std::isfinite(cap_pixels) || sources.empty())
    return {};
  const double half_width = 0.5 * viewport.width / pixels_per_meter;
  const double half_height = 0.5 * viewport.height / pixels_per_meter;
  const double z_squared = half_width * half_width + half_height * half_height;
  const double limit = std::numeric_limits<double>::max() / sources.size();
  const auto amplitude = [&](const ScreenShakeSource &source) {
    if (!(source.output_fraction > 0.0) || !(source.factor > 0.0) ||
        !std::isfinite(source.output_fraction) || !std::isfinite(source.factor) ||
        !std::isfinite(source.position_meters.x) || !std::isfinite(source.position_meters.y) ||
        !std::isfinite(source.frequency_hz) || source.frequency_hz < 0.0)
      return 0.0;
    const double distance_squared = std::max(
        source.position_meters.dot(source.position_meters) + z_squared,
        SCREEN_SHAKE_MIN_DISTANCE_METERS * SCREEN_SHAKE_MIN_DISTANCE_METERS
    );
    const double value =
        source.output_fraction * source.factor *
        (SCREEN_SHAKE_REFERENCE_METERS * SCREEN_SHAKE_REFERENCE_METERS / distance_squared);
    return std::isfinite(value) ? std::min(value, limit) : limit;
  };
  double total = 0;
  for (const auto &source : sources)
    total += amplitude(source);
  if (!(total > 0.0)) return {};
  const double scale = std::min(1.0, cap_pixels / total);
  Vec2d result{};
  for (const auto &source : sources) {
    const double weight = amplitude(source) * scale;
    if (!(weight > 0)) continue;
    const double phase = time_sec * source.frequency_hz;
    Vec2d noise{
        2.0 * perlin_noise(phase, source.seed) - 1.0,
        2.0 * perlin_noise(phase, source.seed ^ 0x9e3779b97f4a7c15ULL) - 1.0
    };
    const double length = noise.length();
    if (length > 1.0) noise = noise / length;
    result += noise * weight;
  }
  return result;
}

} // namespace flop::view
