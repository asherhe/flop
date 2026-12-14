#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "flop/orbit/origin_id.hpp"
#include "flop/orbit/propagators/universal.hpp"

namespace flop::orbit {

// input for building a origin hierarchy. names are unique, and parent_name names
// another definition in the same hierarchy regardless of input order.
struct OriginDefinition {
  std::string name;
  double gravitational_parameter;
  std::optional<std::string> parent_name;
  // the hierarchy assigns the seed's origin id from parent_name
  std::optional<OrbitState> orbit_about_parent;
  double sphere_of_influence_radius;
};

// one origin in the hierarchy, located at a body's center and axes parallel
// to its parent's axes. the root has no parent or parent-relative orbit.
struct Origin {
  OriginId id;
  std::string name;
  // this body's gravitational parameter, used to propagate its children's orbits
  double gravitational_parameter;
  std::optional<OriginId> parent;
  // the seed for this body's motion relative to its parent, using the parent's gravity
  std::optional<OrbitState> orbit_about_parent;
  // boundary around this body for sphere-of-influence prediction
  double sphere_of_influence_radius;
};

// assigns origin ids, owns and validates the tree, and prepares each child orbit once.
// origin() retrieves one body's data, and offset() evaluates the motion between two
// origins at a shared time.
class OriginHierarchy {
public:
  explicit OriginHierarchy(std::vector<OriginDefinition> definitions);
  OriginHierarchy(const OriginHierarchy &) = default;
  OriginHierarchy(OriginHierarchy &&) noexcept = default;
  OriginHierarchy &operator=(OriginHierarchy other) noexcept;
  OriginHierarchy &operator=(OriginHierarchy &&) = default;
  ~OriginHierarchy() = default;

  [[nodiscard]] OriginId origin_id(std::string_view name) const;
  [[nodiscard]] bool has_origin(OriginId id) const noexcept;
  [[nodiscard]] const Origin &origin(OriginId id) const;
  [[nodiscard]] std::span<const Origin> origins() const { return origins_; }

  // for determining motion of this origin relative to its parent. the root has no propagator.
  [[nodiscard]] const UniversalPropagator &propagator_about_parent(OriginId id) const;

  // get the position and velocity of the 'from' origin relative to the 'to' origin.
  // add these to a state expressed in 'from' to express it in 'to'.
  [[nodiscard]] StateVectors offset(OriginId from, OriginId to, double ut) const;

private:
  [[nodiscard]] std::size_t origin_index(OriginId id) const;

  std::vector<Origin> origins_;
  // indexed alongside origins_; the root has no parent-relative propagator
  std::vector<std::optional<UniversalPropagator>> propagators_;
};

} // namespace flop::orbit
