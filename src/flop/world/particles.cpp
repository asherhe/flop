#include "flop/world/particles.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "flop/world/coord_frame.hpp"

namespace flop::world {

ParticleSystem::ParticleSystem(unsigned seed, std::unique_ptr<const ParticleBehaviour> behaviour) :
    behaviour_(std::move(behaviour)), random_(seed) {
  if (!behaviour_) throw std::invalid_argument("Particle behavior is required");
  particles_.reserve(128);
}

void ParticleSystem::clear() {
  particles_.clear();
}

void ParticleSystem::remove_emitter_particles(std::size_t emitter_index) {
  std::erase_if(particles_, [emitter_index](const auto &particle) {
    return particle.emitter_index == emitter_index;
  });
}

double ParticleSystem::sample_random(const std::array<double, 2> &range) {
  return std::uniform_real_distribution<double>(range[0], range[1])(random_);
}

namespace {
void advance_linear(std::span<Particle> particles, double dt_sec) {
  for (auto &particle : particles)
    particle.position_meters += particle.velocity_m_per_s * dt_sec;
}
} // namespace

void ExhaustCoreBehaviour::advance(
    std::span<Particle> particles, double dt_sec, const CoordFrameStep *
) const {
  advance_linear(particles, dt_sec);
}

void ExhaustTrailBehaviour::advance(
    std::span<Particle> particles, double dt_sec, const CoordFrameStep *frame_step
) const {
  if (!frame_step) throw std::invalid_argument("Exhaust trail requires a frame step");

  const auto begin = frame_step->begin();
  const auto end = frame_step->end();
  const double elapsed = end.origin.epoch - begin.origin.epoch;
  const double tolerance =
      4 * std::numeric_limits<double>::epsilon() *
      std::max({1.0, std::abs(begin.origin.epoch), std::abs(end.origin.epoch)});
  if (std::abs(elapsed - dt_sec) > tolerance)
    throw std::invalid_argument("Particle interval must match its frame step");

  const auto rebase = frame_step->rebase();
  advance_linear(particles, dt_sec);
  for (auto &particle : particles) {
    if (rebase) {
      const auto motion =
          rebase->transform_motion({particle.position_meters, particle.velocity_m_per_s});
      particle.position_meters = motion.position;
      particle.velocity_m_per_s = motion.velocity;
      particle.angle_rad = rebase->transform_pose({{}, particle.angle_rad}).angle_rad;
    }
  }
}

void ParticleSystem::advance_with(double dt_sec, const CoordFrameStep *frame_step) {
  if (!(dt_sec > 0.0) || !std::isfinite(dt_sec)) return;
  behaviour_->advance(particles_, dt_sec, frame_step);
  for (auto &particle : particles_)
    particle.age_sec += dt_sec;
  std::erase_if(particles_, [](const auto &particle) {
    return particle.age_sec >= particle.lifetime_sec;
  });
}

void ParticleSystem::advance(double dt_sec, const orbit::StateVectors &correction) {
  if (!(dt_sec > 0.0) || !std::isfinite(dt_sec)) return;
  for (auto &particle : particles_) {
    particle.position_meters += particle.velocity_m_per_s * dt_sec + correction.position;
    particle.velocity_m_per_s += correction.velocity;
    particle.age_sec += dt_sec;
  }
  std::erase_if(particles_, [](const auto &particle) {
    return particle.age_sec >= particle.lifetime_sec;
  });
}

void ParticleSystem::emit(
    ParticleEmitter &emitter,
    double dt_sec,
    std::size_t emitter_index,
    std::size_t max_live_particles,
    double sprite_angle_offset_rad
) {
  if (!emitter.config || !(dt_sec > 0.0) || !std::isfinite(dt_sec) || !(emitter.strength > 0.0))
    return;
  const auto &config = *emitter.config;
  const double expected =
      sample_random(config.rate_per_sec) * std::min(emitter.strength, 1.0) * dt_sec +
      emitter.remainder;
  if (!std::isfinite(expected)) {
    emitter.remainder = 0.0;
    return;
  }
  const double whole = std::floor(expected);
  emitter.remainder = expected - whole;
  const auto count = static_cast<std::size_t>(std::min(whole, static_cast<double>(capacity)));
  const auto limit = std::min(capacity, max_live_particles);
  for (std::size_t i = 0; i < count && particles_.size() < limit; ++i) {
    const double life = sample_random(config.lifetime_sec);
    if (!(life > 0.0)) continue;
    // sample a birth time within this step; particles already expired are not kept
    const double age = sample_random({0.0, dt_sec});
    if (age >= life) continue;
    const double offset =
        sample_random({-0.5 * config.line_width_meters, 0.5 * config.line_width_meters});
    const double angle =
        emitter.angle_rad + sample_random({-config.spread_angle_rad, config.spread_angle_rad});
    const Vec2d exhaust_velocity =
        Vec2d{0, sample_random(config.start_speed_m_per_s)}.rotate(angle);
    // approximate the emitter's velocity and orientation as constant across the step.
    // its inherited motion cancels against its displacement when expressing the
    // particle position relative to the emitter's end-of-step position.
    particles_.push_back(
        {emitter.position_meters + Vec2d{offset, 0}.rotate(emitter.angle_rad) +
             exhaust_velocity * age,
         emitter.velocity_m_per_s + exhaust_velocity,
         age,
         life,
         sample_random(config.start_size_meters),
         sample_random({0.0, 2.0 * std::numbers::pi}) + sprite_angle_offset_rad,
         emitter.config,
         emitter_index}
    );
  }
}

} // namespace flop::world
