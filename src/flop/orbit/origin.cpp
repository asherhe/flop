#include "flop/orbit/origin.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace flop::orbit {
namespace {

void accumulate(StateVectors &total, const StateVectors &step, double sign) {
  total.position += sign * step.position;
  total.velocity += sign * step.velocity;
}

} // namespace

OriginHierarchy::OriginHierarchy(std::vector<OriginDefinition> definitions) {
  if (definitions.size() > std::numeric_limits<std::uint32_t>::max()) {
    throw std::length_error("Too many orbital reference origins");
  }

  origins_.reserve(definitions.size());
  for (auto &definition : definitions) {
    if (definition.name.empty() ||
        std::ranges::find(origins_, definition.name, &Origin::name) != origins_.end()) {
      throw std::invalid_argument("Orbital origin names must be nonempty and unique");
    }
    const auto id = static_cast<OriginId>(origins_.size() + 1);
    origins_.push_back({
        id,
        std::move(definition.name),
        definition.gravitational_parameter,
        std::nullopt,
        std::move(definition.orbit_about_parent),
        definition.sphere_of_influence_radius,
    });
  }

  for (std::size_t index = 0; index < origins_.size(); ++index) {
    const auto &parent_name = definitions.at(index).parent_name;
    auto &node = origins_.at(index);
    if (parent_name.has_value() != node.orbit_about_parent.has_value()) {
      throw std::invalid_argument("Invalid orbital reference origin");
    }
    if (parent_name) {
      const auto parent_id = origin_id(*parent_name);
      node.parent = parent_id;
      node.orbit_about_parent.value().origin_id = parent_id;
    }
  }

  if (std::ranges::count_if(origins_, [](const auto &node) { return !node.parent; }) != 1) {
    throw std::invalid_argument("A origin hierarchy requires one root origin");
  }

  for (const auto &node : origins_) {
    if (!std::isfinite(node.gravitational_parameter) || node.gravitational_parameter <= 0) {
      throw std::invalid_argument("Invalid orbital reference origin");
    }
    if (node.parent &&
        (!std::isfinite(node.sphere_of_influence_radius) || node.sphere_of_influence_radius <= 0)) {
      throw std::invalid_argument("Invalid child sphere of influence");
    }
    const Origin *ancestor = &node;
    for (std::size_t depth = 0; ancestor->parent; ++depth) {
      if (depth >= origins_.size() - 1) {
        throw std::invalid_argument("Cyclic origin hierarchy");
      }
      ancestor = &origin(*ancestor->parent);
    }
  }

  propagators_.resize(origins_.size());
  for (std::size_t index = 0; index < origins_.size(); ++index) {
    const auto &node = origins_[index];
    if (node.parent) {
      const auto &parent = origin(*node.parent);
      propagators_[index].emplace(parent.gravitational_parameter, *node.orbit_about_parent);
    }
  }
}

OriginHierarchy &OriginHierarchy::operator=(OriginHierarchy other) noexcept {
  origins_.swap(other.origins_);
  propagators_.swap(other.propagators_);
  return *this;
}

bool OriginHierarchy::has_origin(OriginId id) const noexcept {
  const auto number = static_cast<std::uint32_t>(id);
  return number != 0 && number <= origins_.size();
}

std::size_t OriginHierarchy::origin_index(OriginId id) const {
  if (!has_origin(id)) {
    throw std::invalid_argument("Unknown orbital origin");
  }
  return static_cast<std::uint32_t>(id) - 1;
}

OriginId OriginHierarchy::origin_id(std::string_view name) const {
  const auto result =
      std::ranges::find_if(origins_, [name](const Origin &origin) { return origin.name == name; });
  if (result == origins_.end()) {
    throw std::invalid_argument("Unknown orbital origin name: " + std::string(name));
  }
  return result->id;
}

const Origin &OriginHierarchy::origin(OriginId id) const {
  return origins_[origin_index(id)];
}

const UniversalPropagator &OriginHierarchy::propagator_about_parent(OriginId id) const {
  const auto &propagator = propagators_[origin_index(id)];
  if (!propagator) {
    throw std::invalid_argument("The root origin has no parent propagator");
  }
  return *propagator;
}

StateVectors OriginHierarchy::offset(OriginId from, OriginId to, double ut) const {
  if (!std::isfinite(ut)) {
    throw std::invalid_argument("Invalid origin evaluation time");
  }
  const auto path = [this](OriginId id) {
    std::vector<std::size_t> ancestors;
    for (std::optional<OriginId> current = id; current;) {
      const auto index = origin_index(*current);
      ancestors.push_back(index);
      current = origins_[index].parent;
    }
    return ancestors;
  };

  auto from_path = path(from);
  auto to_path = path(to);
  // get the lowest common ancestor and cancel the shared path before summing
  while (!from_path.empty() && !to_path.empty() && from_path.back() == to_path.back()) {
    from_path.pop_back();
    to_path.pop_back();
  }
  // position and velocity of the two origins in common space
  StateVectors result{};
  for (const auto index : from_path) {
    accumulate(result, propagators_[index]->state_at(ut), 1);
  }
  for (const auto index : to_path) {
    accumulate(result, propagators_[index]->state_at(ut), -1);
  }
  if (!is_finite(result.position) || !is_finite(result.velocity)) {
    throw std::domain_error("Orbital origin offset exceeds the representable domain");
  }
  return result;
}

} // namespace flop::orbit
