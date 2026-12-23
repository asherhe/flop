#pragma once

#include "flop/orbit/origin.hpp"
#include "flop/world/atmosphere.hpp"
#include "flop/world/body_config.hpp"
#include "flop/world/body_id.hpp"
#include "flop/world/universe_context.hpp"

namespace flop::world {

struct BodyRotation {
  double period_sec;
  [[nodiscard]] double angle_rad(double ut_sec) const;
  [[nodiscard]] double rate_rad_per_s() const noexcept;
};

class CelestialBody {
public:
  CelestialBody(
      BodyConfig config,
      double gravitational_constant,
      const UniverseContext &context,
      BodyId id = BodyId::invalid
  );

  [[nodiscard]] const BodyConfig &config() const noexcept { return config_; }
  [[nodiscard]] BodyId id() const noexcept { return id_; }
  [[nodiscard]] const std::string &name() const noexcept { return config_.name; }
  [[nodiscard]] double gravitational_parameter() const noexcept { return gravitational_parameter_; }
  [[nodiscard]] double mass_kg() const noexcept { return mass_kg_; }

  [[nodiscard]] BodyRotation rotation() const noexcept { return {config_.day_length_sec}; }

  [[nodiscard]] const std::optional<Atmosphere> &atmosphere() const noexcept { return atmosphere_; }
  [[nodiscard]] Vec2d air_velocity_m_per_s(Vec2d position_meters) const noexcept {
    return position_meters.perpendicular() * rotation().rate_rad_per_s();
  }

  // a child requires its parent's gravitational parameter; the root has none
  [[nodiscard]] orbit::OriginDefinition origin_definition(
      std::optional<double> parent_mu = std::nullopt
  ) const;

private:
  // the world this body belongs to. currently unused: a body resolves all of
  // its physical values from its own config at construction. stored so future
  // body behavior can reach shared managers without a new constructor argument.
  // not dereferenced during Universe construction, while the Universe is still
  // being built.
  const UniverseContext *context_;
  BodyConfig config_;
  BodyId id_;
  double gravitational_parameter_;
  double mass_kg_;
  std::optional<Atmosphere> atmosphere_;
};

} // namespace flop::world
