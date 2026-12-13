#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <random>
#include <span>
#include <vector>

#include "flop/craft/plugins/config.hpp"
#include "flop/orbit/state.hpp"

namespace flop::world {

class CoordFrameStep;

struct ParticleEmitter {
  Vec2d position_meters;
  Vec2d velocity_m_per_s;
  double angle_rad{};
  double strength{};
  std::shared_ptr<const craft::plugin::ParticleConfig> config;
  double remainder{};
};

struct Particle {
  Vec2d position_meters;
  Vec2d velocity_m_per_s;
  double age_sec{};
  double lifetime_sec{};
  double start_size_meters{};
  double angle_rad{};
  std::shared_ptr<const craft::plugin::ParticleConfig> config;
  std::size_t emitter_index{};
  double angular_velocity_rad_per_s{};
};

// one behavior advances a batch; the system owns lifetime and removal
class ParticleBehaviour {
public:
  virtual ~ParticleBehaviour() = default;
  virtual void advance(std::span<Particle> particles, double dt_sec) const = 0;
};

// frame-independent constant-velocity quad motion
class LinearQuadBehaviour final : public ParticleBehaviour {
public:
  void advance(std::span<Particle> particles, double dt_sec) const override;
};

// transient visual particle state
class ParticleSystem {
public:
  static constexpr std::size_t capacity = 8192;
  explicit ParticleSystem(
      unsigned seed = 0,
      std::unique_ptr<const ParticleBehaviour> behaviour = std::make_unique<LinearQuadBehaviour>()
  );
  void clear();
  void remove_emitter_particles(std::size_t emitter_index);
  void advance(double dt_sec, const orbit::StateVectors &correction = {});
  void advance_with(double dt_sec, const CoordFrameStep *frame_step = nullptr);
  // max_live_particles lets a manager share a capacity budget across systems
  void emit(
      ParticleEmitter &emitter,
      double dt_sec,
      std::size_t emitter_index = 0,
      std::size_t max_live_particles = capacity,
      double sprite_angle_offset_rad = 0
  );
  [[nodiscard]] const std::vector<Particle> &particles() const noexcept { return particles_; }

private:
  std::vector<Particle> particles_;
  std::unique_ptr<const ParticleBehaviour> behaviour_;
  std::mt19937 random_;
  [[nodiscard]] double sample_random(const std::array<double, 2> &range);
};

} // namespace flop::world
