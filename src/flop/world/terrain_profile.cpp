#include "flop/world/terrain_profile.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "flop/utils/noise.hpp"

namespace flop::world {
namespace {
constexpr double tau = 2.0 * std::numbers::pi;
namespace definition = terrain_profile_definition;

std::int64_t wrap(std::int64_t index, std::int64_t count) {
  const auto remainder = index % count;
  return remainder < 0 ? remainder + count : remainder;
}

double longitude(double angle) {
  if (!std::isfinite(angle)) throw std::invalid_argument("non-finite terrain longitude");
  auto result = std::fmod(angle, tau);
  if (result < 0) result += tau;
  return result == tau ? 0 : result;
}

double segment_elevation_meters(
    double radius_meters,
    std::int64_t sample_count,
    double position,
    double first_elevation_meters,
    double second_elevation_meters
) {
  const auto index = std::min(static_cast<std::int64_t>(position), sample_count - 1);
  const double r0 = radius_meters + first_elevation_meters;
  const double r1 = radius_meters + second_elevation_meters;
  const double delta = tau / sample_count;
  const double t = (position - index) * delta;
  const double segment_radius_meters =
      r0 * r1 * std::sin(delta) / (r1 * std::sin(delta - t) + r0 * std::sin(t));
  return segment_radius_meters - radius_meters;
}
} // namespace

TerrainProfile::TerrainProfile(std::string_view body_name, double radius_m) :
    radius_m_(radius_m), sample_count_(0), seed_(noise_seed(definition::seed_basis, body_name)) {
  const double count = std::max(4.0, std::round(tau * radius_m / definition::target_spacing_m));
  // Both the datum and every generated ground radius must be positive.
  if (body_name.empty() || !std::isfinite(radius_m) || radius_m <= 0 || !std::isfinite(count) ||
      count < 4 || count > 4503599627370496.0) {
    throw std::invalid_argument("invalid terrain body identity or radius");
  }
  sample_count_ = static_cast<std::int64_t>(count);
}

double TerrainProfile::spacing_m() const noexcept {
  return tau * radius_m_ / sample_count_;
}
std::int64_t TerrainProfile::chunk_count() const noexcept {
  return (sample_count_ + segments_per_chunk - 1) / segments_per_chunk;
}

double TerrainProfile::sample(std::int64_t index) const {
  const auto canonical = wrap(index, sample_count_);
  const double angle = tau * (static_cast<double>(canonical) / sample_count_);
  const double x = (radius_m_ * definition::embedding_scale_per_m) * std::cos(angle);
  const double y = (radius_m_ * definition::embedding_scale_per_m) * std::sin(angle);
  double result = 0;
  double scale = 1.0;
  double amplitude = definition::base_amplitude_m * (maximum_relief_m() / maximum_elevation_m);
  for (int octave = 0; octave < definition::octaves; ++octave) {
    result += amplitude * (2.0 * perlin_noise(x * scale, y * scale, seed_) - 1.0);
    scale *= definition::lacunarity;
    amplitude *= definition::gain;
  }
  return result;
}

std::shared_ptr<const TerrainChunk> TerrainProfile::chunk(std::int64_t index) {
  index = wrap(index, chunk_count());
  if (const auto found = chunks_.find(index); found != chunks_.end()) return found->second;
  const auto first = index * segments_per_chunk;
  const auto segments = std::min(segments_per_chunk, sample_count_ - first);
  TerrainChunk result{first, {}};
  result.elevations.reserve(static_cast<std::size_t>(segments + 3));
  for (auto i = first - 1; i <= first + segments + 1; ++i)
    result.elevations.push_back(sample(i));
  auto data = std::make_shared<const TerrainChunk>(std::move(result));
  chunks_.emplace(index, data);
  return data;
}

void TerrainProfile::evict(std::int64_t index) {
  chunks_.erase(wrap(index, chunk_count()));
}
void TerrainProfile::evict() {
  chunks_.clear();
}

double TerrainProfile::elevation(double longitude_rad) {
  const double position = longitude(longitude_rad) / tau * sample_count_;
  const auto index = std::min(static_cast<std::int64_t>(position), sample_count_ - 1);
  const auto data = chunk(index / segments_per_chunk);
  const auto offset = static_cast<std::size_t>(index - data->first_segment + 1);
  return segment_elevation_meters(
      radius_m_, sample_count_, position, data->elevations[offset], data->elevations[offset + 1]
  );
}

double TerrainProfile::elevation(double longitude_rad) const {
  const double position = longitude(longitude_rad) / tau * sample_count_;
  const auto index = std::min(static_cast<std::int64_t>(position), sample_count_ - 1);
  return segment_elevation_meters(
      radius_m_, sample_count_, position, sample(index), sample(index + 1)
  );
}

TerrainBounds TerrainProfile::bounds(TerrainInterval interval) {
  if (!std::isfinite(interval.begin_rad) || !std::isfinite(interval.end_rad) ||
      interval.end_rad < interval.begin_rad) {
    throw std::invalid_argument("invalid terrain interval");
  }
  // Every segment is inside the convex hull of its endpoints. Its radius cannot
  // exceed the larger endpoint radius, nor fall below the smaller radius times
  // cos(half a sample angle). Widen for floating point arithmetic.
  const double padding = 64 * std::numeric_limits<double>::epsilon() * radius_m_;
  const double sag = (radius_m_ + maximum_relief_m()) *
                     (2 * std::pow(std::sin(std::numbers::pi / (2 * sample_count_)), 2));
  double low = -maximum_relief_m();
  double high = maximum_relief_m();
  const double span = interval.end_rad - interval.begin_rad;
  const double count = span / tau * sample_count_;
  if (std::isfinite(count) && count < 4096) {
    const auto begin = longitude(interval.begin_rad) / tau * sample_count_;
    const auto first = static_cast<std::int64_t>(std::floor(begin));
    const auto last = first + static_cast<std::int64_t>(std::ceil(count)) + 1;
    low = maximum_relief_m();
    high = -maximum_relief_m();
    for (auto i = first; i <= last; ++i) {
      const double value = sample(i);
      low = std::min(low, value);
      high = std::max(high, value);
    }
  }
  return {low - sag - padding, high + padding};
}

TerrainInterval TerrainProfile::swept_coverage(Vec2d from, Vec2d to, double radius_m) {
  if (!is_finite(from) || !is_finite(to) || !std::isfinite(radius_m) || radius_m < 0) {
    throw std::invalid_argument("invalid swept footprint");
  }
  const auto delta = to - from;
  const double length_squared = delta.dot(delta);
  const double t = length_squared > 0 ? std::clamp(-from.dot(delta) / length_squared, 0.0, 1.0) : 0;
  const double distance = (from + delta * t).length();
  if (!std::isfinite(distance) || distance <= radius_m) return {0, tau};
  const double a = std::atan2(from.y, from.x);
  const double b = std::atan2(to.y, to.x);
  const double difference = std::remainder(b - a, tau);
  const double margin =
      std::asin(std::min(1.0, radius_m / distance)) + 64 * std::numeric_limits<double>::epsilon();
  const double begin = std::min(a, a + difference) - margin;
  const double end = std::max(a, a + difference) + margin;
  if (end - begin >= tau) return {0, tau};
  return {begin, end};
}

} // namespace flop::world
