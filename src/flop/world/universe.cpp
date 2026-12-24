#include "flop/world/universe.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "flop/craft/instance_ids.hpp"
#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/world/atmospheric_motion.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/physics_manager.hpp"
#include "flop/world/warp_manager.hpp"

namespace flop::world {
namespace {

struct PreparedCraftStep {
  CraftId id;
  craft::plugin::StepState endpoint;
  std::optional<orbit::OrbitState> fallback_seed;
  orbit::OrbitState start;
  std::optional<AtmosphericState> atmospheric_start{};
  std::optional<AtmosphericState> atmospheric_end{};
};

struct PreparedCrossing {
  CraftId id;
  orbit::OriginId from;
  orbit::OrbitState destination;
};

double event_limit(std::span<const TimedEventCandidate> candidates, double end_ut) {
  const auto first = std::ranges::min_element(candidates, {}, &TimedEventCandidate::ut_sec);
  return first == candidates.end() ? end_ut : std::min(end_ut, first->ut_sec);
}

double valid_ut(double value) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument("Universe UT must be finite");
  }
  return value;
}

double valid_gravitational_constant(double value) {
  if (!positive_finite(value)) {
    throw std::invalid_argument("Universe gravitational constant must be finite and positive");
  }
  return value;
}

std::vector<CelestialBody> make_bodies(
    std::vector<BodyConfig> configs, double gravitational_constant, const UniverseContext &context
) {
  std::vector<int> state(configs.size());
  std::function<void(std::size_t)> resolve = [&](std::size_t i) {
    if (state[i] == 2) return;
    if (state[i] == 1) throw std::invalid_argument("Cyclic orbital resonance: " + configs[i].name);
    state[i] = 1;
    auto &orbit = configs[i].orbit;
    if (orbit && orbit->resonance) {
      const auto &res = *orbit->resonance;
      const auto sibling = std::ranges::find(configs, res.body, &BodyConfig::name);
      if (sibling == configs.end())
        throw std::invalid_argument("Unknown resonance body: " + res.body);
      if (!sibling->orbit || sibling->orbit->parent_name != orbit->parent_name)
        throw std::invalid_argument("Resonance body must orbit the same parent: " + res.body);
      if (!positive_finite(res.period_ratio))
        throw std::invalid_argument("Invalid orbital resonance ratio");
      resolve(static_cast<std::size_t>(sibling - configs.begin()));
      orbit->semimajor_axis_meters =
          sibling->orbit->semimajor_axis_meters * std::pow(res.period_ratio, 2.0 / 3.0);
      if (!positive_finite(orbit->semimajor_axis_meters))
        throw std::invalid_argument("Invalid resonance semimajor axis");
    }
    state[i] = 2;
  };
  for (std::size_t i = 0; i < configs.size(); ++i)
    resolve(i);
  for (auto &config : configs) {
    if (!config.tidal_locked) continue;
    if (!config.orbit) {
      throw std::invalid_argument(
          "Tidally locked celestial body must have an orbit: " + config.name
      );
    }
    const auto parent = std::ranges::find(configs, config.orbit->parent_name, &BodyConfig::name);
    if (parent == configs.end()) {
      throw std::invalid_argument(
          "Unknown parent celestial body '" + config.orbit->parent_name + "' for '" + config.name +
          "'"
      );
    }
    const double mu =
        parent->surface_gravity_m_per_s2 * parent->radius_meters * parent->radius_meters;
    const double a = config.orbit->semimajor_axis_meters;
    if (!positive_finite(mu) || !positive_finite(a)) {
      throw std::invalid_argument(
          "Invalid orbit for tidally locked celestial body: " + config.name
      );
    }
    config.day_length_sec = 2 * std::numbers::pi * a * std::sqrt(a / mu);
    if (!positive_finite(config.day_length_sec)) {
      throw std::invalid_argument(
          "Tidally locked period exceeds the representable domain: " + config.name
      );
    }
  }
  std::vector<CelestialBody> bodies;
  bodies.reserve(configs.size());
  for (auto &config : configs) {
    if (config.name.empty()) {
      throw std::invalid_argument("Celestial body name cannot be empty");
    }
    if (std::ranges::find_if(bodies, [&](const CelestialBody &body) {
          return body.name() == config.name;
        }) != bodies.end()) {
      throw std::invalid_argument("Duplicate celestial body name: " + config.name);
    }
    const auto id = static_cast<BodyId>(bodies.size() + 1);
    bodies.emplace_back(config, gravitational_constant, context, id);
  }
  return bodies;
}

orbit::OriginHierarchy make_origins(const std::vector<CelestialBody> &bodies) {
  if (std::ranges::count_if(bodies, [](const CelestialBody &body) {
        return !body.config().orbit;
      }) != 1) {
    throw std::invalid_argument("Universe requires exactly one root celestial body");
  }

  std::vector<orbit::OriginDefinition> definitions;
  definitions.reserve(bodies.size());
  for (const auto &body : bodies) {
    if (!body.config().orbit) {
      definitions.push_back(body.origin_definition());
      continue;
    }
    const auto &parent_name = body.config().orbit->parent_name;
    const auto parent = std::ranges::find_if(bodies, [&](const CelestialBody &candidate) {
      return candidate.name() == parent_name;
    });
    if (parent == bodies.end()) {
      throw std::invalid_argument(
          "Unknown parent celestial body '" + parent_name + "' for '" + body.name() + "'"
      );
    }
    definitions.push_back(body.origin_definition(parent->gravitational_parameter()));
  }
  return orbit::OriginHierarchy(std::move(definitions));
}

std::vector<orbit::OriginId> make_body_origin_ids(
    const std::vector<CelestialBody> &bodies, const orbit::OriginHierarchy &origins
) {
  std::vector<orbit::OriginId> ids;
  ids.reserve(bodies.size());
  for (const auto &body : bodies) {
    ids.push_back(origins.origin_id(body.name()));
  }
  return ids;
}

orbit::OriginId root_origin_id(const orbit::OriginHierarchy &origins) {
  const auto all = origins.origins();
  const auto root =
      std::ranges::find_if(all, [](const orbit::Origin &frame) { return !frame.parent; });
  return root->id;
}

} // namespace

Universe::~Universe() = default;

double Universe::body_rotation_rate_rad_per_s(orbit::OriginId origin_id) const noexcept {
  const auto found = std::ranges::find(body_origin_ids_, origin_id);
  if (found == body_origin_ids_.end()) return 0.0;
  return bodies_[static_cast<std::size_t>(found - body_origin_ids_.begin())]
      .rotation()
      .rate_rad_per_s();
}

Universe::Universe(UniverseConfig config) :
    ut_sec_(valid_ut(config.initial_ut_sec)),
    gravitational_constant_(valid_gravitational_constant(config.gravitational_constant)),
    bodies_(make_bodies(std::move(config.bodies), gravitational_constant_, *this)),
    origins_(make_origins(bodies_)), body_origin_ids_(make_body_origin_ids(bodies_, origins_)),
    root_origin_id_(root_origin_id(origins_)), resources_(std::move(config.resources)),
    physics_manager_(std::make_unique<PhysicsManager>(config.physics)),
    warp_manager_(std::make_unique<WarpManager>()) {}

std::optional<BodyId> Universe::find_body_id(std::string_view name) const noexcept {
  const auto found = std::ranges::find_if(bodies_, [name](const CelestialBody &candidate) {
    return candidate.name() == name;
  });
  return found == bodies_.end() ? std::nullopt : std::optional{found->id()};
}

const CelestialBody &Universe::body(std::string_view name) const {
  const auto id = find_body_id(name);
  if (!id) {
    throw std::invalid_argument("Unknown celestial body: " + std::string(name));
  }
  return bodies_[static_cast<std::uint32_t>(*id) - 1];
}

const CelestialBody &Universe::body(orbit::OriginId id) const {
  return body(origins_.origin(id).name);
}

Vec2d Universe::acceleration_m_per_s2(const GravityPoint &point) const {
  if (!std::isfinite(point.anchor.epoch) || !is_finite(point.anchor.state.position) ||
      !is_finite(point.offset_meters) || !origins_.has_origin(point.anchor.origin_id) ||
      !origins_.has_origin(point.primary_origin_id))
    throw std::invalid_argument("Invalid gravity query");
  const CoordFrameSnapshot source{point.anchor};
  const CoordFrameSnapshot primary{{point.anchor.epoch, {}, point.primary_origin_id}};
  const auto relative =
      CoordTransform::between(origins_, source, primary).transform_point(point.offset_meters);
  const double radius_meters = relative.length();
  if (!(radius_meters > 0.0) || !std::isfinite(radius_meters))
    throw std::domain_error("Gravity requires a finite position away from the primary");
  const double mu = origins_.origin(point.primary_origin_id).gravitational_parameter;
  return (relative / radius_meters) * (-mu / radius_meters / radius_meters);
}

Vec2d Universe::differential_acceleration_m_per_s2(
    const GravityPoint &point, Vec2d displacement_meters
) const {
  if (!is_finite(displacement_meters)) throw std::invalid_argument("Invalid gravity displacement");
  const auto origin_gravity = acceleration_m_per_s2(point);
  const CoordFrameSnapshot source{point.anchor};
  const CoordFrameSnapshot primary{{point.anchor.epoch, {}, point.primary_origin_id}};
  const auto position =
      CoordTransform::between(origins_, source, primary).transform_point(point.offset_meters);
  const double radius = position.length();
  if (displacement_meters.length() > radius * 0.5) {
    auto displaced = point;
    displaced.offset_meters += displacement_meters;
    return acceleration_m_per_s2(displaced) - origin_gravity;
  }
  const auto radial = position / radius;
  const auto offset = displacement_meters / radius;
  const double delta = offset.dot(2 * radial + offset);
  const double change = std::expm1(-1.5 * std::log1p(delta));
  const auto mu = origins_.origin(point.primary_origin_id).gravitational_parameter;
  return (offset + (radial + offset) * change) * (-mu / radius / radius);
}

orbit::OriginId Universe::origin_id(std::string_view name) const {
  return body_origin_ids_[static_cast<std::uint32_t>(body(name).id()) - 1];
}

orbit::StateVectors Universe::body_state(std::string_view name, double ut_sec) const {
  return origins_.offset(origin_id(name), root_origin_id_, ut_sec);
}

std::optional<LiveOrbitSample> Universe::sample_live_body(
    BodyId id, orbit::OriginId output_origin_id
) const {
  const auto number = static_cast<std::uint32_t>(id);
  if (number == 0 || number > body_origin_ids_.size() || !origins_.has_origin(output_origin_id)) {
    return std::nullopt;
  }
  const auto body_origin_id = body_origin_ids_[number - 1];
  const auto state = body_origin_id == output_origin_id
                         ? orbit::StateVectors{}
                         : origins_.offset(body_origin_id, output_origin_id, ut_sec_);
  return LiveOrbitSample{ut_sec_, output_origin_id, state, std::nullopt};
}

std::optional<LiveOrbitSample> Universe::sample_live_craft(
    CraftId id, orbit::OriginId output_origin_id
) const {
  const auto found = craft_.find(id);
  if (found == craft_.end() || !origins_.has_origin(output_origin_id)) {
    return std::nullopt;
  }
  if (found->second.frozen && !found->second.frozen->last_valid) return {};
  return sample_craft_orbit(found->second, output_origin_id);
}

std::optional<LiveOrbitSample> Universe::sample_live_craft(CraftId id) const {
  const auto found = craft_.find(id);
  if (found == craft_.end()) {
    return std::nullopt;
  }
  if (const auto &frozen = found->second.frozen) {
    if (!frozen->last_valid) return {};
    return sample_craft_orbit(found->second, frozen->last_valid->origin_id);
  }
  return sample_craft_orbit(found->second, found->second.published_seed.origin_id);
}

const LandedState *Universe::landed_state(CraftId id) const noexcept {
  const auto entry = craft_.find(id);
  return entry != craft_.end() && entry->second.landed ? &*entry->second.landed : nullptr;
}

CoordFrameSnapshot Universe::landed_frame(const LandedState &landed, double ut_sec) const {
  const auto index = static_cast<std::uint32_t>(landed.body) - 1;
  const auto rotation = bodies_.at(index).rotation();
  const auto angle_rad = rotation.angle_rad(ut_sec);
  const auto spin_rad_per_s = rotation.rate_rad_per_s();
  const auto position_meters = landed.position_meters.rotate(angle_rad);
  return {
      {ut_sec,
       {position_meters, spin_rad_per_s * position_meters.perpendicular()},
       body_origin_ids_.at(index)},
      angle_rad + landed.attitude_rad,
      spin_rad_per_s
  };
}

LiveOrbitSample Universe::sample_craft_orbit(
    const CraftEntry &entry, orbit::OriginId output_origin_id
) const {
  if (entry.frozen && !entry.frozen->last_valid)
    throw std::domain_error("Frozen craft has no valid committed state");
  const auto seed = entry.landed   ? landed_frame(*entry.landed, ut_sec_).origin
                    : entry.frozen ? *entry.frozen->last_valid
                                   : entry.published_seed;
  const auto primary_origin_id = seed.origin_id;
  orbit::StateVectors state;
  if (entry.frozen || entry.landed) {
    state = seed.state;
  } else if (entry.craft->seed_revision() == entry.published_seed_revision) {
    state = entry.craft->state_at(ut_sec_);
  } else {
    // a failed step can leave a working seed newer than the published one
    const auto mu = origins_.origin(primary_origin_id).gravitational_parameter;
    state = orbit::UniversalPropagator(mu, seed).state_at(ut_sec_);
  }
  if (primary_origin_id != output_origin_id) {
    const auto offset = origins_.offset(primary_origin_id, output_origin_id, ut_sec_);
    state.position += offset.position;
    state.velocity += offset.velocity;
    if (!is_finite(state.position) || !is_finite(state.velocity)) {
      throw std::domain_error("Live orbit sample exceeds the representable domain");
    }
  }
  return {
      ut_sec_,
      output_origin_id,
      state,
      CraftOrbitStamp{
          primary_origin_id, entry.published_seed_revision, orbit::orbital_orientation(seed.state)
      }
  };
}

CraftId Universe::add_craft(
    craft::CraftConfig config, std::vector<craft::PartTypeConfig> part_types
) {
  const bool template_instance = config.instantiate_ids;
  if (template_instance) craft::instantiate_craft_ids(config);
  if (config.persistent_instance) {
    for (const auto &incoming : config.parts) {
      for (const auto &[existing_id, entry] : craft_) {
        for (const auto &existing : entry.craft->parts()) {
          if (incoming.id == existing.id)
            throw std::invalid_argument("Duplicate part ID in universe: " + incoming.id);
          for (const auto &candidate : incoming.plugins)
            for (const auto &installed : existing.installed_plugins())
              if (craft::PluginId(candidate.id) == installed->id())
                throw std::invalid_argument("Duplicate plugin ID in universe: " + candidate.id);
        }
      }
    }
  }
  const auto id = static_cast<CraftId>(next_craft_id_);
  // build before recording so a construction failure leaves the world and the
  // id counter unchanged
  auto craft = std::make_unique<craft::Craft>(
      std::move(config), *this, std::move(part_types), static_cast<std::uint64_t>(id)
  );
  const auto seed = craft->orbit_state();
  const auto seed_revision = craft->seed_revision();
  craft_order_.push_back(id);
  try {
    craft_.emplace(
        id,
        CraftEntry{
            .craft = std::move(craft),
            .published_seed = seed,
            .published_seed_revision = seed_revision,
        }
    );
  } catch (...) {
    craft_order_.pop_back();
    throw;
  }
  ++next_craft_id_;
  if (template_instance) {
    try {
      separate_craft(id, {});
    } catch (...) {
      craft_.erase(id);
      craft_order_.pop_back();
      --next_craft_id_;
      throw;
    }
  }
  update_velocity_references();
  physics_manager_->invalidate_encounter_envelopes();
  return id;
}

struct Universe::AtmosphericCache {
  struct Part {
    Vec2d position_meters;
    double angle_rad;
    craft::AeroConfig aero;
    bool operator==(const Part &) const = default;
  };
  struct Inputs {
    double ut_sec;
    std::uint64_t revision;
    double angle_rad;
    double momentum_kg_m2_per_s;
    double mass_kg;
    Vec2d center_meters;
    double inertia_kg_m2;
    std::vector<Part> parts;
    bool operator==(const Inputs &) const = default;
  };
  struct Request {
    orbit::OrbitPatchSegments ballistic;
    double end_ut_sec;
    std::size_t search_steps;
    std::shared_ptr<const AtmosphericPrediction> result;
  };
  Inputs inputs{};
  // provisional capacity for overlapping map and interaction requests, pending
  // measurement of memory use and reuse across simultaneous passages
  static constexpr std::size_t request_limit = 4;
  std::vector<Request> requests;
  std::vector<AtmosphericState> steps;
};

std::shared_ptr<const AtmosphericPrediction> Universe::predict_atmosphere(
    CraftId id,
    const orbit::OrbitPatchSegments &ballistic,
    double end_ut_sec,
    std::size_t search_steps
) const {
  using Status = AtmosphericPredictionStatus;

  const auto *vehicle = find_craft(id);
  if (!vehicle || vehicle->parts().empty() || landed_state(id) || craft_is_frozen(id) ||
      std::ranges::none_of(bodies_, [](const auto &body) {
        return body.atmosphere().has_value();
      })) {
    return std::make_shared<AtmosphericPrediction>(
        AtmosphericPrediction{{{}, ut_sec_}, {}, {{}, ut_sec_}, Status::no_passage}
    );
  }

  // bodies, terrain and the origin hierarchy are immutable within this universe
  const auto mass = vehicle->mass_properties();
  AtmosphericCache::Inputs inputs{
      ut_sec_,
      vehicle->seed_revision(),
      vehicle->newtonian().angle_rad(),
      vehicle->newtonian().angular_momentum_kg_m2_per_s(),
      mass.total_mass_kg,
      mass.center_of_mass_meters,
      mass.moment_of_inertia_kg_m2,
      {}
  };
  for (const auto &part : vehicle->parts())
    inputs.parts.push_back({part.position_meters, part.angle_rad, part.aero});
  auto &cache = craft_.at(id).atmosphere;
  if (!cache || cache->inputs != inputs) {
    cache = std::make_shared<AtmosphericCache>();
    cache->inputs = std::move(inputs);
  }
  auto &requests = cache->requests;
  for (const auto &request : requests) {
    if (request.end_ut_sec == end_ut_sec && request.search_steps == search_steps &&
        request.ballistic == ballistic)
      return request.result;
  }
  auto result = std::make_shared<AtmosphericPrediction>(
      AtmosphericPrediction{{{}, ut_sec_}, {}, {{}, ut_sec_}}
  );
  auto &prediction = *result;
  if (requests.size() == AtmosphericCache::request_limit) requests.erase(requests.begin());
  requests.push_back({ballistic, end_ut_sec, search_steps, result});
  try {
    const auto inertia_kg_m2 = mass.moment_of_inertia_kg_m2;
    const auto spin_rad_per_s =
        inertia_kg_m2 > 0 ? vehicle->newtonian().angular_momentum_kg_m2_per_s() / inertia_kg_m2 : 0;
    for (const auto &patch : ballistic.patches) {
      const auto &primary = body(patch.orbit.origin_id);
      const auto begin_ut_sec = std::max(ut_sec_, patch.begin_ut);
      const auto limit_ut_sec = std::min({end_ut_sec, patch.end_ut, ballistic.searched_through});
      if (limit_ut_sec < begin_ut_sec) continue;
      if (begin_ut_sec > prediction.incoming.searched_through) break;
      auto search = orbit::SOISearchResult{{}, limit_ut_sec};
      std::optional<orbit::UniversalPropagator> propagator;
      orbit::StateVectors state{};
      if (primary.atmosphere()) {
        propagator.emplace(primary.gravitational_parameter(), patch.orbit);
        state = propagator->state_at(begin_ut_sec);
        search = in_atmosphere(primary, state)
                     ? orbit::SOISearchResult{begin_ut_sec, begin_ut_sec}
                     : search_atmospheric_entry(
                           primary, patch.orbit, begin_ut_sec, limit_ut_sec, search_steps
                       );
      }
      if (search.searched_through > begin_ut_sec)
        prediction.incoming.patches.push_back({patch.orbit, begin_ut_sec, search.searched_through});
      prediction.incoming.searched_through = search.searched_through;
      if (!search.crossing_ut) {
        if (search.searched_through < limit_ut_sec) return result;
        continue;
      }

      const auto entry_ut_sec = *search.crossing_ut;
      if (entry_ut_sec > begin_ut_sec) state = propagator->state_at(entry_ut_sec);
      const AtmosphericState initial{
          {entry_ut_sec, state, patch.orbit.origin_id},
          vehicle->newtonian().angle_rad() + spin_rad_per_s * (entry_ut_sec - ut_sec_),
          spin_rad_per_s,
      };
      const TerrainProfile terrain(primary.name(), primary.config().radius_meters);
      const auto clearance_meters = [&](const orbit::OrbitState &sample) {
        const auto &position_meters = sample.state.position;
        const auto altitude_meters = position_meters.length() - primary.config().radius_meters;
        if (altitude_meters > terrain.maximum_relief_m()) return altitude_meters;
        const auto longitude_rad = std::atan2(position_meters.y, position_meters.x) -
                                   primary.rotation().angle_rad(sample.epoch);
        return altitude_meters - terrain.elevation(longitude_rad);
      };
      prediction.passage.push_back(initial.orbit);
      prediction.end_angle_rad = initial.angle_rad;
      prediction.end_spin_rad_per_s = initial.angular_velocity_rad_per_s;
      if (clearance_meters(initial.orbit) <= 0) {
        prediction.status = Status::immediate_contact;
        return result;
      }
      const auto limit_sec = std::min(end_ut_sec, entry_ut_sec + atmospheric_forecast_duration_sec);
      auto &steps = cache->steps;
      if (steps.empty() || steps.front().orbit != initial.orbit) steps = {initial};
      // the last step may have been clipped to a different horizon. resume at
      // the preceding adaptive knot so the new endpoint matches a fresh solve.
      const auto stop = std::ranges::lower_bound(steps, limit_sec, {}, [](const auto &step) {
        return step.orbit.epoch;
      });
      const bool terminal =
          steps.back().orbit.epoch <= limit_sec &&
          (steps.back().orbit.epoch == limit_sec || clearance_meters(steps.back().orbit) <= 0 ||
           !in_atmosphere(primary, steps.back().orbit.state));
      const auto prefix =
          terminal ? steps.size() : std::min<std::size_t>(stop - steps.begin(), steps.size() - 1);
      for (std::size_t i = 1; i < prefix; ++i)
        prediction.passage.push_back(steps[i].orbit);
      const auto start = prefix ? steps[prefix - 1] : initial;
      std::vector<AtmosphericState> tail;
      const auto end =
          terminal
              ? start
              : advance_atmosphere(primary, *vehicle, start, limit_sec, &tail, clearance_meters);
      prediction.end_angle_rad = end.angle_rad;
      prediction.end_spin_rad_per_s = end.angular_velocity_rad_per_s;
      for (const auto &step : tail)
        prediction.passage.push_back(step.orbit);
      if (end.orbit.epoch > steps.back().orbit.epoch) {
        steps.resize(std::max<std::size_t>(prefix, 1));
        steps.insert(steps.end(), tail.begin(), tail.end());
      }
      if (clearance_meters(end.orbit) <= 0) {
        prediction.status = Status::passage;
      } else if (!in_atmosphere(primary, end.orbit.state)) {
        prediction.outgoing =
            orbit::build_patches(origins_, end.orbit, end.orbit.epoch, end_ut_sec, search_steps);
        if (prediction.outgoing.patch_at(end_ut_sec)) prediction.status = Status::passage;
      } else if (end.orbit.epoch == end_ut_sec && end_ut_sec > entry_ut_sec) {
        prediction.status = Status::passage;
      }
      return result;
    }
    if (prediction.incoming.searched_through == ballistic.searched_through)
      prediction.incoming.endpoint_resolved = ballistic.endpoint_resolved;
    if (prediction.incoming.searched_through >= end_ut_sec &&
        (ballistic.searched_through > end_ut_sec || ballistic.endpoint_resolved))
      prediction.status = Status::no_passage;
  } catch (const std::domain_error &) {
    prediction.status = Status::failed;
  } catch (const std::runtime_error &) {
    prediction.status = Status::failed;
  } catch (const std::invalid_argument &) {
    prediction.status = Status::failed;
  }
  return result;
}

StageResult Universe::activate_stage(CraftId id) {
  if (warp().rails_only) return StageResult::pilot_locked;
  auto *vehicle = mutable_craft(id);
  if (!vehicle || !vehicle->has_command_plugin() || vehicle->stages_.empty() || craft_is_frozen(id))
    return StageResult::unsupported;

  std::vector<StageRelease> releases;
  std::vector<craft::plugin::EnginePlugin *> engines;
  std::vector<craft::plugin::DecouplerPlugin *> consumed;
  bool failed = false;
  try {
    for (const auto &action : vehicle->stages_.front()) {
      craft::plugin::PartPlugin *plugin = nullptr;
      for (auto &part : vehicle->parts_)
        if ((plugin = part.find_plugin(action))) break;
      if (auto *engine = dynamic_cast<craft::plugin::EnginePlugin *>(plugin)) {
        engines.push_back(engine);
        continue;
      }
      auto *decoupler = dynamic_cast<craft::plugin::DecouplerPlugin *>(plugin);
      if (!decoupler || !decoupler->enabled() || decoupler->consumed() ||
          std::ranges::find(consumed, decoupler) != consumed.end()) {
        failed = true;
        break;
      }
      consumed.push_back(decoupler);
      const auto &part = decoupler->part();
      const auto &config = decoupler->config();
      const auto link = std::ranges::find(
          part.attachments, config.detach_node, &craft::PartAttachmentConfig::node_name
      );
      if (link == part.attachments.end()) continue;
      const auto other = std::ranges::find(vehicle->parts_, link->attach_part_id, &craft::Part::id);
      const auto node = std::ranges::find(
          part.attachment_nodes, config.detach_node, &craft::AttachmentNodeConfig::name
      );
      if (other == vehicle->parts_.end() || node == part.attachment_nodes.end())
        throw std::invalid_argument("Invalid stage attachment");
      releases.push_back(
          {decoupler->part_index(),
           static_cast<std::size_t>(other - vehicle->parts_.begin()),
           *link,
           part.position_meters + node->position_meters.rotate(part.angle_rad),
           (config.direction / config.direction.length()).rotate(part.angle_rad),
           config.impulse_kg_m_per_s}
      );
    }

    if (releases.empty()) {
      vehicle->stages_.erase(vehicle->stages_.begin());
      if (!engines.empty()) invalidate_prepared_plugins(id);
    } else {
      separate_craft(id, releases);
    }
  } catch (const std::exception &) {
    return StageResult::admission_failed;
  }
  for (auto *decoupler : consumed)
    decoupler->consume();
  for (auto *engine : engines)
    engine->set_enabled(true);
  return failed ? StageResult::unsupported : StageResult::applied;
}

void Universe::invalidate_prepared_plugins(CraftId id) noexcept {
  if (!prepared_plugins_) return;
  if (prepared_plugins_->neighborhoods.erase(id))
    craft_.at(id).craft->newtonian().discard_prepared_part_loads();
}

void Universe::separate_craft(CraftId id, std::span<const StageRelease> releases) {
  auto &entry = craft_.at(id);
  auto &vehicle = *entry.craft;
  // stage attachment edits separately so the original links can be restored by swapping
  std::vector<std::vector<craft::PartAttachmentConfig>> attachments;
  attachments.reserve(vehicle.parts_.size());
  for (const auto &part : vehicle.parts_)
    attachments.push_back(part.attachments);
  for (const auto &release : releases) {
    std::erase_if(attachments[release.part_index], [&](const auto &link) {
      return link.node_name == release.link.node_name;
    });
    std::erase_if(attachments[release.other_index], [&](const auto &link) {
      return link.node_name == release.link.attach_node_name;
    });
  }
  const auto count = vehicle.parts_.size();
  std::vector<std::size_t> component(count, count);
  std::vector<std::vector<std::size_t>> groups;
  for (std::size_t start = 0; start < count; ++start) {
    if (component[start] != count) continue;
    auto &group = groups.emplace_back();
    component[start] = groups.size() - 1;
    group.push_back(start);
    for (std::size_t cursor = 0; cursor < group.size(); ++cursor) {
      for (const auto &link : attachments[group[cursor]]) {
        const auto other = std::ranges::find(vehicle.parts_, link.attach_part_id, &craft::Part::id);
        if (other == vehicle.parts_.end())
          throw std::invalid_argument("Unknown part attachment target");
        const auto index = static_cast<std::size_t>(other - vehicle.parts_.begin());
        if (component[index] != count) continue;
        component[index] = component[start];
        group.push_back(index);
      }
    }
    std::ranges::sort(group);
  }
  if (groups.size() == 1 && releases.empty()) return;

  auto *local = physics_manager_->find(id);
  std::unique_ptr<PhysicsManager::Active> admitted;
  std::optional<TickFact> wake;
  const bool landed = entry.landed.has_value();
  const bool has_geometry =
      !entry.colliders.empty() || std::ranges::all_of(vehicle.parts_, [](const auto &part) {
        return !part.colliders.polygons.empty();
      });
  const auto origin = entry.published_seed.origin_id;
  const auto state = sample_craft_orbit(entry, origin).state;
  if (!releases.empty() && !local && (landed || has_geometry)) {
    if (physics::PhysicsNeighborhood::at_world_capacity()) {
      if (landed)
        landed_facts_.emplace_back(
            LandedWakeDiagnostic{
                id,
                entry.landed->body,
                ut_sec_,
                LandedWakeReason::staging,
                TickBlockReason::world_capacity
            }
        );
      throw std::runtime_error("Staging requires a physics world");
    }
    if (landed) {
      wake.emplace(LandedWake{id, *entry.landed, ut_sec_, LandedWakeReason::staging});
      landed_facts_.reserve(landed_facts_.size() + 1);
      admitted = physics_manager_->make_landed_neighbor(*this, id, false);
      if (const auto history = physics_manager_->landed_support_.find(id);
          history != physics_manager_->landed_support_.end())
        admitted->world.inherit_contact_timing(history->second);
    } else {
      const auto &settings = physics_manager_->settings_;
      const orbit::OrbitState seed{ut_sec_, state, origin};
      admitted = std::make_unique<PhysicsManager::Active>(
          id, settings.substeps, origins_, seed, settings.recenter
      );
      const auto geometry = entry.colliders.empty() ? vehicle.part_colliders() : entry.colliders;
      admitted->world.add_craft(vehicle, seed, geometry, settings.weld);
      admitted->members.emplace(
          id,
          PhysicsManager::Member{
              .weld = settings.weld, .policy = LocalPhysicsPolicy::event_driven, .managed = true
          }
      );
    }
    physics_manager_->active_.reserve(physics_manager_->active_.size() + 1);
    local = admitted.get();
  }

  if (local && local->world.snapshot().origin.epoch != ut_sec_)
    throw std::logic_error("Staging requires a solver at the committed epoch");
  auto assembly = local ? std::optional(local->world.export_assembly(id)) : std::nullopt;
  if (assembly && !landed && !entry.solver_owns_motion())
    assembly->parts = vehicle.sample_parts({ut_sec_, state, origin}, assembly->frame);
  auto timing = local ? local->world.contact_timing() : physics::ContactTiming{};

  auto identity_group = std::size_t{0};
  for (std::size_t index = 0; index < count; ++index) {
    if (vehicle.parts_[index].get_plugin<craft::plugin::CommandPlugin>()) {
      identity_group = component[index];
      break;
    }
  }
  const auto mass = vehicle.mass_properties();
  const auto &motion = vehicle.newtonian();
  const double angle_rad = motion.angle_rad();
  const double spin_rad_per_s =
      mass.moment_of_inertia_kg_m2 > 0
          ? motion.angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2
          : 0;
  const auto *auto_steer_command = vehicle.find_auto_steer_command();
  const auto auto_steer_mode =
      auto_steer_command ? auto_steer_command->auto_steer_mode() : craft::AutoSteerMode::manual;
  const auto auto_steer_enabled = auto_steer_command && auto_steer_command->auto_steer_enabled();
  const double auto_steer_target_rad =
      auto_steer_command ? auto_steer_command->auto_steer_target_rad() : 0;

  auto next_craft_id = next_craft_id_;
  std::vector<CraftId> fragment_ids;
  fragment_ids.reserve(groups.size());
  decltype(craft_) fragments;
  fragments.reserve(groups.size());
  craft_.reserve(craft_.size() + groups.size() - 1);
  craft_order_.reserve(craft_order_.size() + groups.size() - 1);

  std::optional<physics::PhysicsNeighborhood::AssemblyReplacement> replacement_assembly;
  std::map<CraftId, PhysicsManager::Member> members;
  if (local) replacement_assembly.emplace(local->world, id);

  const auto remaining = std::span(vehicle.stages_).subspan(releases.empty() ? 0 : 1);
  try {
    for (std::size_t group_index = 0; group_index < groups.size(); ++group_index) {
      const auto fragment_id =
          group_index == identity_group ? id : static_cast<CraftId>(next_craft_id++);
      auto fragment = std::unique_ptr<craft::Craft>(
          new craft::Craft(vehicle, static_cast<std::uint64_t>(fragment_id))
      );
      const auto &group = groups[group_index];
      fragment->parts_.reserve(group.size());
      fragment->part_inertia_per_mass_m2_.reserve(group.size());
      for (const auto &stage : remaining) {
        std::vector<craft::PluginId> actions;
        std::ranges::copy_if(stage, std::back_inserter(actions), [&](const auto &action) {
          return std::ranges::any_of(group, [&](const auto index) {
            return vehicle.parts_[index].find_plugin(action) != nullptr;
          });
        });
        if (!actions.empty()) fragment->stages_.push_back(std::move(actions));
      }
      if (fragment_id == id) fragment->effect_frame_ = vehicle.effect_frame_;
      auto &prepared = fragments
                           .emplace(
                               fragment_id,
                               CraftEntry{
                                   .craft = std::move(fragment),
                                   .published_seed = {},
                                   .published_seed_revision = 0,
                                   .last_valid = {}
                               }
                           )
                           .first->second;
      fragment_ids.push_back(fragment_id);
      auto &target = *prepared.craft;
      for (const auto index : group) {
        auto &part = target.parts_.emplace_back(std::move(vehicle.parts_[index]));
        part.attachments.swap(attachments[index]);
        target.part_inertia_per_mass_m2_.push_back(vehicle.part_inertia_per_mass_m2_[index]);
        if (!entry.colliders.empty()) prepared.colliders.push_back(entry.colliders[index]);
        else if (local) prepared.colliders.push_back(part.colliders);
      }
      target.resources_ = craft::CraftResources(target.parts_, *this);
      if (!target.has_command_plugin()) target.control_.set_steering(0);
    }
    if (!local) {
      struct FragmentMotion {
        craft::MassProperties mass;
        Vec2d velocity_per_impulse;
        double angular_momentum_per_impulse{};
      };
      std::vector<FragmentMotion> fragment_motion;
      fragment_motion.reserve(groups.size());
      double requested_kg_m_per_s = 0;
      for (const auto &release : releases)
        requested_kg_m_per_s = std::max(requested_kg_m_per_s, release.impulse_kg_m_per_s);
      double magnitude_kg_m_per_s = requested_kg_m_per_s;
      for (std::size_t index = 0; index < groups.size(); ++index) {
        auto &fragment = *fragments.at(fragment_ids[index]).craft;
        auto &prepared =
            fragment_motion.emplace_back(FragmentMotion{.mass = fragment.mass_properties()});
        if (requested_kg_m_per_s == 0) continue;
        for (const auto &release : releases) {
          const int sign =
              (component[release.part_index] == index) - (component[release.other_index] == index);
          if (sign == 0) continue;
          const auto direction =
              (sign * (release.impulse_kg_m_per_s / requested_kg_m_per_s)) * release.direction;
          prepared.velocity_per_impulse +=
              direction.rotate(angle_rad) / prepared.mass.total_mass_kg;
          prepared.angular_momentum_per_impulse +=
              (release.point_meters - prepared.mass.center_of_mass_meters).cross(direction);
        }
        // with no resident solver, cap the velocity added relative to the intact assembly
        const auto speed_per_impulse = prepared.velocity_per_impulse.length();
        if (speed_per_impulse > 0)
          magnitude_kg_m_per_s = std::min(
              magnitude_kg_m_per_s,
              physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S / speed_per_impulse
          );
        const auto angular_per_impulse = std::abs(prepared.angular_momentum_per_impulse);
        if (angular_per_impulse > 0) {
          const double inertia_kg_m2 = prepared.mass.moment_of_inertia_kg_m2;
          const double limit_kg_m2_per_s = std::min(
              std::numeric_limits<double>::max() / 2,
              std::numeric_limits<float>::max() * (inertia_kg_m2 > 0 ? inertia_kg_m2 : 1.0)
          );
          magnitude_kg_m_per_s =
              std::min(magnitude_kg_m_per_s, limit_kg_m2_per_s / angular_per_impulse);
        }
      }
      for (std::size_t index = 0; index < groups.size(); ++index) {
        auto &fragment = fragments.at(fragment_ids[index]);
        const auto &prepared = fragment_motion[index];
        const auto offset_meters =
            (prepared.mass.center_of_mass_meters - mass.center_of_mass_meters).rotate(angle_rad);
        const auto velocity_m_per_s = state.velocity +
                                      spin_rad_per_s * offset_meters.perpendicular() +
                                      magnitude_kg_m_per_s * prepared.velocity_per_impulse;
        const auto momentum_kg_m2_per_s =
            prepared.mass.moment_of_inertia_kg_m2 * spin_rad_per_s +
            magnitude_kg_m_per_s * prepared.angular_momentum_per_impulse;
        if (!std::isfinite(momentum_kg_m2_per_s))
          throw std::invalid_argument("Non-finite separation angular momentum");
        fragment.craft->newtonian_ = craft::CraftNewtonian({angle_rad, momentum_kg_m2_per_s});
        fragment.craft->newtonian_.coast(prepared.mass.moment_of_inertia_kg_m2, 0);
        if (!std::isfinite(fragment.craft->newtonian_.angle_rad()))
          throw std::invalid_argument("Non-finite separation attitude");
        const orbit::OrbitState seed{
            ut_sec_, {state.position + offset_meters, velocity_m_per_s}, origin
        };
        (void)orbit::UniversalPropagator(origins_.origin(origin).gravitational_parameter, seed);
        fragment.craft->install_orbit_seed(seed);
        fragment.published_seed = seed;
        fragment.published_seed_revision = fragment.craft->seed_revision();
        fragment.last_valid = seed;
      }
    }
    if (local) {
      auto member = local->members.at(id);
      member.quiet_since_ut.reset();
      member.shadow_quiet_real_sec = 0;
      member.shadow_quiet_interrupted = true;
      const auto old_contacts = timing.terrain_contacts;
      const auto old_episodes = timing.terrain_episodes;
      std::erase_if(timing.terrain_contacts, [id](const auto &contact) {
        return contact.craft == id;
      });
      std::erase_if(timing.terrain_episodes, [id](const auto &episode) {
        return episode.first.first == id;
      });
      std::erase_if(timing.pairs, [id](const auto &pair) {
        return pair.first == id || pair.second == id;
      });
      std::erase_if(timing.craft_contact_quiet_sec, [id](const auto &pair) {
        return pair.first.first == id || pair.first.second == id;
      });

      for (std::size_t index = 0; index < groups.size(); ++index) {
        const auto fragment_id = fragment_ids[index];
        const auto &fragment = fragments.at(fragment_id);
        physics::AssemblySnapshot snapshot{fragment_id, assembly->frame, {}, assembly->weld};
        for (const auto part_index : groups[index])
          snapshot.parts.push_back(assembly->parts[part_index]);
        replacement_assembly->add(*fragment.craft, snapshot, fragment.colliders);
        auto fragment_member = member;
        if (fragment_id != id) {
          fragment_member.policy = LocalPhysicsPolicy::event_driven;
          fragment_member.managed = true;
        }
        members.emplace(fragment_id, fragment_member);
      }

      std::vector<physics::PhysicsNeighborhood::AssemblyReplacement::Impulse> impulses;
      for (const auto &release : releases) {
        const auto &source = fragments.at(fragment_ids[component[release.part_index]]);
        const auto &group = groups[component[release.part_index]];
        const auto index = std::ranges::find(group, release.part_index) - group.begin();
        const auto &part = source.craft->parts_[index];
        const auto &pose = assembly->parts[release.part_index].pose;
        const double angle_rad = pose.angle_rad - part.angle_rad;
        const auto point_meters =
            pose.position_meters + (release.point_meters - part.position_meters).rotate(angle_rad);
        const auto direction = release.direction.rotate(angle_rad);
        const auto add_impulse = [&](std::size_t part_index, Vec2d direction) {
          const auto group_index = component[part_index];
          const auto &group = groups[group_index];
          const auto index = std::ranges::find(group, part_index) - group.begin();
          impulses.push_back(
              {fragment_ids[group_index],
               static_cast<std::size_t>(index),
               point_meters,
               direction,
               release.impulse_kg_m_per_s}
          );
        };
        add_impulse(release.part_index, direction);
        add_impulse(release.other_index, -direction);
      }
      replacement_assembly->apply_impulses(impulses);

      for (std::size_t index = 0; index < groups.size(); ++index) {
        const auto fragment_id = fragment_ids[index];
        auto &fragment = fragments.at(fragment_id);
        const auto solved = replacement_assembly->motion(fragment_id);
        const auto seed = assembly->frame.from_local(origins_, solved.center_of_mass, origin);
        (void)orbit::UniversalPropagator(origins_.origin(origin).gravitational_parameter, seed);
        const auto inertia_kg_m2 = fragment.craft->mass_properties().moment_of_inertia_kg_m2;
        const double spin_rad_per_s =
            inertia_kg_m2 > 0 ? solved.angular_momentum_kg_m2_per_s / inertia_kg_m2 : 0;
        if (!std::isfinite(spin_rad_per_s))
          throw std::invalid_argument("Non-finite separation spin");
        const double fragment_angle_rad = assembly->parts[groups[index].front()].pose.angle_rad +
                                          assembly->frame.orientation_rad -
                                          fragment.craft->parts_.front().angle_rad;
        fragment.craft->newtonian_.set_solved_attitude(
            fragment_angle_rad, spin_rad_per_s, solved.angular_momentum_kg_m2_per_s
        );
        fragment.craft->install_orbit_seed(seed);
        fragment.published_seed = seed;
        fragment.published_seed_revision = fragment.craft->seed_revision();
        fragment.last_valid = seed;
        PhysicsManager::assign_solver_authority(fragment, *local);
        bool inherited_support = false;
        for (auto contact : old_contacts) {
          if (contact.craft != id ||
              !std::ranges::any_of(fragment.craft->parts_, [&](const auto &part) {
                return part.part_id().numeric() == contact.part_id;
              }))
            continue;
          contact.craft = fragment_id;
          timing.terrain_contacts.insert(contact);
          inherited_support = true;
        }
        if (inherited_support) {
          for (const auto &[key, episode] : old_episodes)
            if (key.first == id)
              timing.terrain_episodes.emplace(
                  physics::TerrainContactPair{fragment_id, key.second},
                  physics::TerrainContactEpisode{
                      episode.last_contact_ut_sec, 0, episode.impact_observed
                  }
              );
          fragment.last_airtime_reset_ut_sec = entry.last_airtime_reset_ut_sec;
        }
      }
    }
  } catch (...) {
    // parts own the installed plugins, whose addresses and runtime state must survive a retry
    for (std::size_t index = 0; index < fragment_ids.size(); ++index) {
      auto &parts = fragments.at(fragment_ids[index]).craft->parts_;
      for (std::size_t part_index = 0; part_index < parts.size(); ++part_index) {
        const auto original = groups[index][part_index];
        parts[part_index].attachments.swap(attachments[original]);
        vehicle.parts_[original] = std::move(parts[part_index]);
      }
    }
    throw;
  }

  // all fragments, solver bodies, and publication storage are ready
  if (local) {
    replacement_assembly->commit(std::move(timing));
    local->members.erase(id);
    local->members.merge(members);
  }
  if (admitted) physics_manager_->active_.push_back(std::move(admitted));
  if (wake) {
    physics_manager_->landed_support_.erase(id);
    landed_facts_.push_back(std::move(*wake));
  }
  for (const auto fragment_id : fragment_ids) {
    auto &fragment = *fragments.at(fragment_id).craft;
    for (std::size_t index = 0; index < fragment.parts_.size(); ++index)
      for (const auto &plugin : fragment.parts_[index].installed_plugins())
        plugin->set_part_index(index);
    if (auto *pod = fragment.find_auto_steer_command(); pod && pod != auto_steer_command) {
      pod->set_auto_steer_enabled(auto_steer_enabled, angle_rad);
      pod->set_auto_steer_mode(auto_steer_mode);
      pod->set_auto_steer_target(auto_steer_target_rad);
    }
    if (fragment_id != id) craft_order_.push_back(fragment_id);
  }
  entry = std::move(fragments.at(id));
  fragments.erase(id);
  craft_.merge(fragments);
  next_craft_id_ = next_craft_id;
  invalidate_prepared_plugins(id);
  std::erase_if(encounters_, [id](const auto &pair) {
    return pair.first.first == id || pair.first.second == id;
  });
  physics_manager_->radius_cache_.erase(id);
  std::erase_if(physics_manager_->instant_plans_, [id](const auto &plan) {
    return plan.first.first == id || plan.first.second == id;
  });
  physics_manager_->invalidate_encounter_envelopes();
}

const orbit::OrbitForecast *Universe::predict_craft(
    CraftId id, double end_ut, std::size_t search_steps
) {
  if (!std::isfinite(end_ut) || end_ut < ut_sec_ || craft_is_frozen(id) || landed_state(id))
    return nullptr;
  auto *craft = mutable_craft(id);
  return craft ? &craft->predict_patches(ut_sec_, end_ut, search_steps) : nullptr;
}

bool Universe::craft_is_frozen(CraftId id) const noexcept {
  const auto entry = craft_.find(id);
  return entry != craft_.end() && entry->second.frozen.has_value();
}

bool Universe::craft_has_sustained_support(CraftId id) const {
  if (landed_state(id)) return true;
  const auto *world = physics_manager_->neighborhood(id);
  return world && world->has_sustained_support(id);
}

std::vector<CraftId> Universe::craft_ids() const {
  return craft_order_;
}

const craft::Craft &Universe::craft(CraftId id) const {
  const auto found = craft_.find(id);
  if (found == craft_.end()) {
    throw std::out_of_range("Unknown craft id: " + std::to_string(static_cast<std::uint64_t>(id)));
  }
  return *found->second.craft;
}

std::uint64_t Universe::automatic_surface_reference_revision(CraftId id) const noexcept {
  const auto found = craft_.find(id);
  return found == craft_.end() ? 0 : found->second.automatic_surface_reference_revision;
}

void Universe::reset_reference_mode(CraftId id) noexcept {
  const auto found = craft_.find(id);
  if (found == craft_.end()) return;
  auto &entry = found->second;
  if (entry.frozen) return;
  try {
    const auto sample = sample_live_craft(id);
    if (!sample || !sample->craft) return;
    update_velocity_reference(
        entry,
        {sample->ut_sec, sample->state, sample->output_origin_id},
        sample->craft->seed_revision,
        !entry.solver_owns_motion() && !entry.landed,
        true
    );
  } catch (const std::exception &) {
    entry.reference_altitude.reset();
  }
}

const craft::Craft *Universe::find_craft(CraftId id) const noexcept {
  const auto found = craft_.find(id);
  return found == craft_.end() ? nullptr : found->second.craft.get();
}

craft::Craft *Universe::mutable_craft(CraftId id) noexcept {
  const auto found = craft_.find(id);
  return found == craft_.end() ? nullptr : found->second.craft.get();
}

CraftId Universe::session_craft(ControlSessionId id) const noexcept {
  const auto found = sessions_.find(id);
  return found == sessions_.end() ? CraftId::invalid : found->second->craft();
}

std::optional<ControlSessionId> Universe::open_control(CraftId craft) {
  // a control session is a request to pay attention to a craft at full detail; it is not a
  // statement that the craft can accept pilot commands. any existing craft may be controlled,
  // whether or not it installs a command plugin. the craft refuses pilot commands it cannot
  // route at delivery, so command capability is enforced at the craft's end, not here.
  if (!find_craft(craft) || craft_sessions_.contains(craft)) return std::nullopt;
  const auto id = static_cast<ControlSessionId>(next_session_id_++);
  sessions_.emplace(id, std::unique_ptr<ControlSession>(new ControlSession(id, craft, *this)));
  craft_sessions_.emplace(craft, id);
  (void)physics_manager_->wake_landed(*this, craft, LandedWakeReason::control_acquisition);
  return id;
}

void Universe::close_control(ControlSessionId id) {
  const auto found = sessions_.find(id);
  if (found == sessions_.end()) return;
  const auto craft = found->second->craft();
  // Commands already queued from the session are delivered first.
  auto prefix = controls_.drain(true);
  close_results_.insert(
      close_results_.end(),
      std::make_move_iterator(prefix.begin()),
      std::make_move_iterator(prefix.end())
  );
  // Shut down the craft's throttle, steering, and autosteer. Only a craft that could accept
  // pilot commands had any session-driven control to retract: an uncommanded fragment keeps its
  // retained throttle and standing state so a separated booster goes on burning after the
  // session that was watching it closes.
  if (auto *vehicle = mutable_craft(craft); vehicle && vehicle->has_command_plugin()) {
    vehicle->control().set_throttle(0);
    vehicle->control().set_steering(0);
    if (auto *pod = vehicle->find_auto_steer_command()) {
      pod->set_auto_steer_enabled(false, 0);
    }
  }
  craft_sessions_.erase(craft);
  sessions_.erase(found);
}

ControlSessionId Universe::session_for_craft(CraftId craft) const noexcept {
  const auto found = craft_sessions_.find(craft);
  return found == craft_sessions_.end() ? ControlSessionId::invalid : found->second;
}

ControlSession *Universe::control(ControlSessionId id) noexcept {
  const auto found = sessions_.find(id);
  return found == sessions_.end() ? nullptr : found->second.get();
}

const ControlSession *Universe::control(ControlSessionId id) const noexcept {
  const auto found = sessions_.find(id);
  return found == sessions_.end() ? nullptr : found->second.get();
}

void ControlSession::set_attached(bool attached) noexcept {
  if (attached && !attached_) ++attachment_revision_;
  attached_ = attached;
  if (!attached_) clear_held_input();
}

void ControlSession::clear_held_input() noexcept {
  held_ = {};
  universe_->controls_.release_steering(craft_);
}

void ControlSession::submit(CraftCommand command) {
  universe_->submit(id_, std::move(command));
}

void ControlSession::hold(HeldInput input) noexcept {
  // Latch throttle_delta and steering; keep a pending throttle_set until a step consumes it.
  const auto pending = held_.throttle_set;
  held_ = input;
  if (!held_.throttle_set) held_.throttle_set = pending;
}

CommandRouter::Status Universe::apply_held_input(ControlSessionId id) {
  auto *session = control(id);
  if (!session || !session->attached()) return CommandRouter::Status::missing_target;
  const auto status = controls_.apply_held_input(id, session->held_);
  // The absolute set applies for one step only; the rate then resumes from the result.
  if (status == CommandRouter::Status::applied) session->held_.throttle_set.reset();
  return status;
}

void Universe::reconcile_actuation(std::vector<TickFact> &facts) {
  for (const auto id : craft_order_) {
    if (craft_is_frozen(id)) continue;
    auto &vehicle = *mutable_craft(id);
    auto &control = vehicle.control();
    const auto capability = vehicle.actuation_capability();
    const bool throttle_requested = control.throttle() > 0.0;
    ActuationCeased ceased{id, ut_sec()};
    if (!capability.can_actuate_throttle && throttle_requested && vehicle.has_command_plugin() &&
        !landed_state(id)) {
      control.set_throttle(0);
      ceased.throttle = true;
    }
    if (!capability.can_actuate_steering &&
        (control.steering() != 0.0 || control.manual_steering() != 0.0)) {
      control.set_steering(0);
      ceased.steering = true;
    }
    auto *session = this->control(session_for_craft(id));
    if (session && session->attached()) {
      if (!capability.can_actuate_throttle) {
        session->held_.throttle_set.reset();
        session->held_.throttle_delta = 0;
      }
      if (!capability.can_actuate_steering) session->held_.steering = 0;
    }
    bool autosteer_enabled = false;
    for (const auto &part : vehicle.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        if (throttle_requested) {
          if (auto *engine = dynamic_cast<craft::plugin::EnginePlugin *>(plugin.get()))
            engine->shutdown_if_starved(vehicle);
        }
        auto *pod = dynamic_cast<craft::plugin::CommandPlugin *>(plugin.get());
        if (!pod) continue;
        if (pod->enabled() && capability.can_actuate_steering) {
          autosteer_enabled |= pod->auto_steer_enabled();
          continue;
        }
        ceased.autosteer |= pod->auto_steer_enabled();
        pod->set_auto_steer_enabled(false, 0);
      }
    }
    if (!autosteer_enabled) control.reset_steering();
    if (ceased.throttle || ceased.steering || ceased.autosteer) facts.emplace_back(ceased);
  }
}

void Universe::expire_detached_controls() {
  for (const auto id : craft_order_) {
    auto &entry = craft_.at(id);
    const auto session_id = session_for_craft(id);
    const auto *session = control(session_id);
    if (!session || session->attached() || entry.frozen ||
        entry.published_seed_revision != entry.craft->seed_revision())
      continue;

    const auto &held = session->held();
    const auto &vehicle = *entry.craft;
    const auto &intent = vehicle.control();
    if (intent.throttle() != 0.0 || intent.steering() != 0.0 || intent.manual_steering() != 0.0 ||
        held.throttle_set || held.throttle_delta != 0.0 || held.steering != 0.0 ||
        controls_.has_pending(session_id) || !vehicle.newtonian().pending_part_loads().empty())
      continue;

    const bool automatic = std::ranges::any_of(vehicle.parts(), [](const auto &part) {
      return std::ranges::any_of(part.installed_plugins(), [](const auto &plugin) {
        const auto *pod = dynamic_cast<const craft::plugin::CommandPlugin *>(plugin.get());
        return pod && pod->auto_steer_enabled();
      });
    });
    if (automatic) continue;

    try {
      const auto sample = sample_live_craft(id);
      if (!sample || !is_finite(sample->state.velocity)) continue;
      const double radius = sample->state.position.length();
      if (!(radius > 0.0) || !std::isfinite(radius)) continue;
    } catch (const std::domain_error &) {
      continue;
    } catch (const std::runtime_error &) {
      continue;
    } catch (const std::invalid_argument &) {
      continue;
    }

    // Drop the previous pilot's hold selection and target along with the session.
    for (const auto &part : vehicle.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        if (auto *pod = dynamic_cast<craft::plugin::CommandPlugin *>(plugin.get())) {
          pod->set_auto_steer_mode(craft::AutoSteerMode::manual);
          pod->set_auto_steer_target(0);
        }
      }
    }

    // Running boundaries drain their commands first. While paused, a queued command
    // keeps its session alive until the router delivers it.
    craft_sessions_.erase(id);
    sessions_.erase(session_id);
    physics_manager_->session_expired(*this, id);
  }
}

void Universe::publish_tick(double ut_sec) noexcept {
  physics_manager_->invalidate_encounter_envelopes();
  for (auto &[id, entry] : craft_) {
    if (entry.frozen) continue;
    if (entry.landed) {
      const auto frame = landed_frame(*entry.landed, ut_sec);
      const auto inertia_kg_m2 = entry.craft->mass_properties().moment_of_inertia_kg_m2;
      entry.craft->newtonian().set_solved_attitude(
          frame.orientation_rad,
          frame.angular_velocity_rad_per_s,
          inertia_kg_m2 * frame.angular_velocity_rad_per_s
      );
      entry.published_seed = frame.origin;
      continue;
    }
    entry.published_seed = entry.craft->orbit_state();
    const auto &seed = entry.published_seed;
    const double radius = seed.state.position.length();
    if (seed.epoch == ut_sec && radius > 0 && std::isfinite(radius) &&
        is_finite(seed.state.velocity))
      entry.last_valid = seed;
    entry.published_seed_revision = entry.craft->seed_revision();
  }
  ut_sec_ = ut_sec;
  update_velocity_references();
}

void Universe::update_velocity_reference(
    CraftEntry &entry,
    const orbit::OrbitState &sample,
    std::uint64_t seed_revision,
    bool coast,
    bool reset
) noexcept {
  constexpr double switch_altitude_meters = 10000.0;
  try {
    const auto body = std::ranges::find(body_origin_ids_, sample.origin_id);
    if (body == body_origin_ids_.end()) return;
    const auto index = static_cast<std::size_t>(body - body_origin_ids_.begin());
    const double boundary_meters = bodies_[index].config().radius_meters + switch_altitude_meters;
    const bool below = sample.state.position.length() <= boundary_meters;

    // the desired mode follows from the current altitude: surface below the
    // boundary, orbital above it. the previous state is the craft's current
    // reference setting, not a stored crossing history.
    const auto desired =
        below ? craft::VelocityReference::surface : craft::VelocityReference::orbital;
    const auto current = entry.craft->velocity_reference();

    // decide whether automatic evaluation may act on the craft this update.
    // a reset (selection, reload, startup) always re-aligns the mode to the
    // scenario. during ordinary flight the automatic switch fires only when the
    // boundary is crossed, so a manual override persists until the craft crosses
    // the boundary again and a newly added craft keeps its authored default.
    const auto &previous = entry.reference_altitude;
    bool act = reset;
    if (!act && previous) {
      bool crossed = previous->below != below;
      // a rails interval can enter and leave the boundary between committed
      // samples. detect the hidden crossing from the apsis geometry so the
      // endpoint mode is still corrected when the craft returns to one side.
      if (!crossed && coast && previous->orbit.origin_id == sample.origin_id &&
          previous->seed_revision == seed_revision && sample.epoch > previous->orbit.epoch) {
        try {
          const double mu = origins_.origin(sample.origin_id).gravitational_parameter;
          const auto conic = orbit::geometry(mu, previous->orbit);
          const bool reaches_other_side =
              below ? conic.apoapsis > boundary_meters : conic.periapsis < boundary_meters;
          if (reaches_other_side) {
            const auto apsis = orbit::next_apsis_times(mu, previous->orbit);
            const auto turn = below ? apsis.apoapsis_ut : apsis.periapsis_ut;
            crossed = turn && *turn <= sample.epoch;
          }
        } catch (const std::exception &) {
          // retain the valid sample even when an apsis cannot be evaluated
        }
      }
      act = crossed;
    }

    if (act) {
      // velocity and altitude reference switch together: surface with terrain
      // below the boundary, orbital with datum above it. setting both is
      // idempotent, so a crossing still corrects the altitude reference even
      // when the velocity reference already matches the desired mode.
      // only an automatic orbital to surface switch during flight drives the
      // camera reference conversion. a reset re-aligns the ui without pulling
      // the camera, which selection and reload reset separately.
      if (!reset && desired == craft::VelocityReference::surface &&
          current == craft::VelocityReference::orbital)
        ++entry.automatic_surface_reference_revision;
      entry.craft->set_velocity_reference(desired);
      entry.craft->set_altitude_reference(
          below ? craft::AltitudeReference::terrain : craft::AltitudeReference::datum
      );
    }
    entry.reference_altitude = ReferenceAltitudeSample{sample, seed_revision, below};
  } catch (const std::exception &) {
    // invalid trajectories are handled by the normal motion preflight
    entry.reference_altitude.reset();
  }
}

void Universe::update_velocity_references() noexcept {
  for (auto &[id, entry] : craft_) {
    if (entry.frozen) continue;
    try {
      const auto sample = sample_live_craft(id);
      if (!sample || !sample->craft) continue;
      update_velocity_reference(
          entry,
          {sample->ut_sec, sample->state, sample->output_origin_id},
          sample->craft->seed_revision,
          !entry.solver_owns_motion() && !entry.landed
      );
    } catch (const std::exception &) {
      entry.reference_altitude.reset();
    }
  }
}

CoordFrameHandle Universe::effect_frame(CraftId id) {
  return effect_frame(id, true);
}

CoordFrameHandle Universe::effect_frame(CraftId id, bool create) {
  auto *craft = mutable_craft(id);
  if (!craft) return {};
  if (create && !craft->effect_frame_) {
    const auto sample = sample_live_craft(id);
    if (!sample) return {};
    const orbit::OrbitState state{sample->ut_sec, sample->state, sample->output_origin_id};
    craft->effect_frame_ = std::make_shared<ComovingFrame>(state, RecenterThresholds{1e4, 100});
  }
  return CoordFrameHandle{craft->effect_frame_};
}

void Universe::update_nozzle_frames() {
  // TODO: design visibility culling around all frame consumers, including screen shake.
  for (auto &craft : crafts()) {
    const auto id = static_cast<CraftId>(craft.runtime_id());
    if (craft_is_frozen(id)) continue;
    std::optional<orbit::OrbitState> center;
    std::vector<CoordState> states;
    const auto parts = craft.parts();
    for (std::size_t i = 0; i < parts.size(); ++i) {
      for (const auto &plugin : parts[i].installed_plugins()) {
        auto *engine = dynamic_cast<craft::plugin::EnginePlugin *>(plugin.get());
        if (!engine || !engine->needs_nozzle_frame()) continue;
        if (!center) {
          const auto sample = sample_live_craft(id);
          if (!sample) break;
          center.emplace(sample->ut_sec, sample->state, sample->output_origin_id);
          states = sample_craft_parts(id, CoordFrameSnapshot{*center});
        }
        const auto &state = states[i];
        engine->update_nozzle_frame(
            {*center,
             state.pose.angle_rad,
             state.angular_velocity_rad_per_s,
             state.pose.position_meters,
             state.velocity_m_per_s}
        );
      }
    }
  }
}

const WarpStatus &Universe::warp() const noexcept {
  return warp_manager_->status();
}

std::optional<double> Universe::craft_interaction_radius_meters(CraftId id) const {
  return physics_manager_->interaction_radius(*this, id);
}

void Universe::discard_held_input() {
  for (const auto id : craft_ids()) {
    if (auto *session = control(session_for_craft(id)); session && session->attached())
      session->held_ = {};
  }
}

void Universe::select_warp(std::size_t index, StepResult &result) {
  const bool rails_only = warp_ladder()[index] > CONTROLLABLE_WARP_LIMIT;
  if (rails_only && !warp().rails_only) {
    for (const auto id : craft_order_) {
      auto &vehicle = *craft_.at(id).craft;
      for (const auto &part : vehicle.parts()) {
        for (const auto &plugin : part.installed_plugins()) {
          if (auto *pod = dynamic_cast<craft::plugin::CommandPlugin *>(plugin.get()))
            pod->suspend_steering();
        }
      }
      vehicle.control().reset_steering();
    }
  }
  physics_manager_->select_regime(*this, rails_only);
  warp_manager_->select(index, ut_sec_, result);
  controls_.set_pilot_locked(rails_only);
}

bool Universe::autosteer_actuation_permitted(CraftId id) const noexcept {
  return find_craft(id) && !warp().rails_only;
}

struct Universe::MotionBoundaries {
  double end_ut;
  double duration;
  std::vector<PhysicsManager::Boundary> due;

  [[nodiscard]] double limit(Universe &universe) const {
    const auto stop = std::ranges::find_if(due, [&](const PhysicsManager::Boundary &boundary) {
      return universe.physics_manager_->boundary_stops(universe, boundary);
    });
    return stop == due.end() ? end_ut : stop->ut_sec;
  }

  void refresh(Universe &universe, const std::set<CraftId> &changed, std::vector<TickFact> &facts) {
    const auto affected = [&](const PhysicsManager::Boundary &boundary) {
      return changed.contains(boundary.pair.first) || changed.contains(boundary.pair.second);
    };
    auto &physics = *universe.physics_manager_;
    // Publish elapsed, unenforced warnings before retiring the forecasts they came from.
    StepResult warnings;
    for (const auto &boundary : due) {
      if (boundary.ut_sec > universe.ut_sec()) break;
      if (affected(boundary) && boundary.kind == PhysicsManager::BoundaryKind::warning &&
          !physics.boundary_stops(universe, boundary))
        (void)physics.report_boundaries(universe, std::span(&boundary, 1), warnings);
    }
    facts.insert(
        facts.end(),
        std::make_move_iterator(warnings.facts.begin()),
        std::make_move_iterator(warnings.facts.end())
    );

    std::erase_if(due, affected);
    auto updated = physics.boundaries(universe, end_ut, &facts);
    std::ranges::copy_if(updated, std::back_inserter(due), affected);
    std::ranges::sort(due, {}, [](const PhysicsManager::Boundary &boundary) {
      return std::tuple{boundary.ut_sec, boundary.kind, boundary.pair};
    });
  }
};

StepResult Universe::step(StepRequest request) {
  return step(request, nullptr);
}

StepResult Universe::step(StepRequest request, AdvanceInterval advance_interval) {
  StepResult result;
  drain_landed_facts(result.facts);
  controls_.set_pilot_locked(warp().rails_only);
  if (request == StepRequest::paused) {
    result.commands = controls_.drain(false, true);
    reconcile_actuation(result.facts);
    expire_detached_controls();
    warp_manager_->publish_limits(physics_manager_->warp_limits(*this, !warp().rails_only));
    return result;
  }
  result.commands.swap(close_results_);
  auto pending = controls_.drain(true);
  result.commands.insert(
      result.commands.end(),
      std::make_move_iterator(pending.begin()),
      std::make_move_iterator(pending.end())
  );
  reconcile_actuation(result.facts);
  expire_detached_controls();
  const bool locked_at_entry = warp().rails_only;
  warp_manager_->publish_limits(physics_manager_->warp_limits(*this, !locked_at_entry));
  const auto index = warp_manager_->resolve(result.commands);
  select_warp(index, result);

  const auto publish_limits = [&] {
    auto limits = physics_manager_->warp_limits(*this, !warp().rails_only);
    for (const auto &fact : result.facts) {
      const auto *stop = std::get_if<PhysicsStop>(&fact);
      if (!stop || !stop->enforced || stop->ut_sec != ut_sec()) continue;
      limits.push_back({
          stop->first,
          stop->second,
          CONTROLLABLE_WARP_LIMIT,
          CONTROLLABLE_WARP_INDEX,
          stop->reason == PhysicsStopReason::incomplete_forecast
              ? WarpLimitReason::incomplete_forecast
              : WarpLimitReason::interaction,
      });
    }
    warp_manager_->publish_limits(std::move(limits));
  };
  bool discard_locked_held = locked_at_entry || warp().rails_only;

  if (request == StepRequest::service) {
    if (discard_locked_held) discard_held_input();
    const auto due = physics_manager_->boundaries(*this, ut_sec(), &result.facts);
    if (physics_manager_->report_boundaries(*this, due, result)) publish_limits();
    drain_landed_facts(result.facts);
    return result;
  }

  bool apply_held = !locked_at_entry && !warp().rails_only;
  const double start_ut_sec = ut_sec();
  const auto [intervals, dt_sec] = physics_manager_->subdivision(warp());
  for (int interval = 0; interval < intervals; ++interval) {
    const double now = ut_sec();
    MotionBoundaries boundaries{
        now + dt_sec, dt_sec, physics_manager_->boundaries(*this, now + dt_sec, &result.facts)
    };
    const double limit = boundaries.limit(*this);
    const double duration = limit == boundaries.end_ut ? dt_sec : limit - now;
    const auto first_fact = result.facts.size();
    if (duration > 0) {
      auto tick =
          advance_interval
              ? advance_interval(*this, duration, warp().rails_only, apply_held)
              : advance_motion(duration, warp().rails_only, false, apply_held, true, &boundaries);
      apply_held = false;
      for (auto &fact : tick.facts) {
        const auto *scan = std::get_if<InstantScanDiagnostic>(&fact);
        if (scan && std::ranges::any_of(result.facts, [&](const TickFact &previous) {
              const auto *diagnostic = std::get_if<InstantScanDiagnostic>(&previous);
              return diagnostic && diagnostic->ut_sec == scan->ut_sec &&
                     diagnostic->craft == scan->craft && diagnostic->peer == scan->peer;
            }))
          continue;
        result.facts.push_back(std::move(fact));
      }
      if (tick.blocked) result.blocked = std::move(tick.blocked);
      result.candidates.insert(
          result.candidates.end(),
          std::make_move_iterator(tick.candidates.begin()),
          std::make_move_iterator(tick.candidates.end())
      );
      if (!result.blocked && discard_locked_held) {
        discard_held_input();
        discard_locked_held = false;
      }
    }
    auto advance_block = std::exchange(result.blocked, {});
    const bool stopped = physics_manager_->report_boundaries(*this, boundaries.due, result);
    if (advance_block) result.blocked = std::move(advance_block);
    drain_landed_facts(result.facts);
    std::stable_sort(
        result.facts.begin() + first_fact,
        result.facts.end(),
        [](const TickFact &first, const TickFact &second) {
          return std::visit([](const auto &fact) { return fact.ut_sec; }, first) <
                 std::visit([](const auto &fact) { return fact.ut_sec; }, second);
        }
    );
    bool clamped_atmosphere = false;
    if (warp().rails_only) {
      const auto limits = physics_manager_->warp_limits(*this, false);
      if (std::ranges::any_of(limits, [](const WarpLimit &limit) {
            return limit.reason == WarpLimitReason::atmosphere;
          })) {
        select_warp(CONTROLLABLE_WARP_INDEX, result);
        clamped_atmosphere = true;
      }
    }
    if (result.blocked) {
      result.advanced = ut_sec() > start_ut_sec;
      if (result.advanced || stopped || clamped_atmosphere) publish_limits();
      return result;
    }
    if (clamped_atmosphere) break;
    if (stopped) break;
  }
  if (discard_locked_held) discard_held_input();
  result.advanced = ut_sec() > start_ut_sec;
  publish_limits();
  return result;
}


TickResult Universe::tick_exact(double dt_sec) {
  return advance_motion(dt_sec, controls_.pilot_locked(), true);
}

TickResult Universe::advance_motion(
    double dt_sec,
    bool pilot_locked,
    bool drain_craft_commands,
    bool apply_held,
    bool recover,
    MotionBoundaries *boundaries,
    std::size_t atmospheric_search_steps
) {
  if (!std::isfinite(dt_sec) || dt_sec < 0) {
    throw std::invalid_argument("Universe tick must be finite and nonnegative");
  }
  double next_ut_sec = ut_sec_ + dt_sec;
  if (dt_sec > 0 && (!std::isfinite(next_ut_sec) || next_ut_sec <= ut_sec_)) {
    throw std::invalid_argument("Universe tick must advance to a finite UT");
  }

  if (drain_craft_commands) (void)controls_.apply_commands();
  TickResult result;
  if (dt_sec == 0) {
    reconcile_actuation(result.facts);
    expire_detached_controls();
    drain_landed_facts(result.facts);
    return result;
  }

  MotionInterval interval{
      ut_sec_, dt_sec, pilot_locked, apply_held, recover, false, false, {}, {}, {}
  };
  if (prepared_plugins_ && prepared_plugins_->start_ut_sec == interval.start &&
      prepared_plugins_->dt_sec == dt_sec && prepared_plugins_->pilot_locked == pilot_locked)
    interval.subdivided = prepared_plugins_->subdivided;
  const auto record_advance_failure = [&](const std::exception &error) {
    const bool committed_impact = std::ranges::any_of(result.facts, [](const TickFact &fact) {
      const auto *collision = std::get_if<PartCollision>(&fact);
      const auto *ground = std::get_if<TerrainContact>(&fact);
      return (collision && collision->response == CollisionResponse::instant) ||
             (ground && ground->response == CollisionResponse::instant) ||
             std::holds_alternative<InstantCollisionDiagnostic>(fact);
    });
    if (ut_sec_ == interval.start && !committed_impact) throw;
    std::erase_if(result.facts, [&](const TickFact &fact) {
      return std::visit([&](const auto &item) { return item.ut_sec > ut_sec_; }, fact);
    });
    result.blocked =
        BlockedTick{{}, next_ut_sec, ut_sec_, TickBlockReason::invalid_trajectory, error.what()};
  };
  int coverage_prefixes = 0;
  try {
    for (;;) {
      if (!interval.changed.empty() && boundaries) {
        boundaries->refresh(*this, interval.changed, result.facts);
        next_ut_sec = std::max(ut_sec_, boundaries->limit(*this));
      }
      const auto contacts = physics_manager_->next_instant_events(*this, next_ut_sec, result.facts);
      std::vector<TimedEventCandidate> candidates;
      for (const auto &event : contacts)
        candidates.push_back(
            {event.ut_sec,
             TimedEventReason::localized_collision,
             event.pair.first,
             event.pair.second,
             {},
             {}}
        );
      if (boundaries) {
        for (const auto &boundary : boundaries->due) {
          if (boundary.ut_sec < ut_sec_ || boundary.ut_sec > next_ut_sec ||
              !physics_manager_->boundary_stops(*this, boundary))
            continue;
          candidates.push_back(
              {boundary.ut_sec,
               TimedEventReason::policy_stop,
               boundary.pair.first,
               boundary.pair.second,
               {},
               {}}
          );
        }
      }
      auto atmospheric_limit = next_ut_sec;
      bool controlled_entry = false;
      std::optional<BlockedTick> atmospheric_coverage;
      const bool has_atmospheres = std::ranges::any_of(bodies_, [](const auto &body) {
        return body.atmosphere().has_value();
      });
      for (const auto id : craft_order_) {
        const auto &entry = craft_.at(id);
        if (!has_atmospheres || entry.landed || entry.frozen) continue;
        try {
          const auto sample = sample_live_craft(id);
          if (!sample) continue;
          const auto &primary = body(sample->output_origin_id);
          const auto controlled = session_for_craft(id) != ControlSessionId::invalid;
          if (in_atmosphere(primary, sample->state)) {
            if (pilot_locked && controlled && boundaries) {
              controlled_entry = true;
              break;
            }
            if (entry.solver_owns_motion() || (controlled && !pilot_locked)) continue;
            const auto altitude_meters =
                sample->state.position.length() - primary.config().radius_meters;
            const auto step_sec = altitude_meters < primary.atmosphere()->scale_height_meters
                                      ? atmospheric_near_surface_interval_sec
                                      : atmospheric_coast_step_limit_sec;
            if (ut_sec_ + step_sec < atmospheric_limit) {
              atmospheric_limit = ut_sec_ + step_sec;
              atmospheric_coverage.reset();
            }
            continue;
          }
          if (entry.solver_owns_motion()) continue;
          const auto seed = orbit::OrbitState{ut_sec_, sample->state, sample->output_origin_id};
          const auto restrict_coverage = [&](double searched_ut_sec) {
            if (searched_ut_sec >= atmospheric_limit) return;
            atmospheric_limit = searched_ut_sec;
            atmospheric_coverage = BlockedTick{
                id,
                next_ut_sec,
                searched_ut_sec,
                TickBlockReason::incomplete_coverage,
                "Atmospheric entry search did not reach the requested UT"
            };
          };
          const auto restrict_entry = [&](const CelestialBody &primary,
                                          const orbit::OrbitState &arc,
                                          double begin_ut_sec,
                                          double end_ut_sec) {
            const auto search =
                arc.epoch == begin_ut_sec && begin_ut_sec > ut_sec_ &&
                        in_atmosphere(primary, arc.state)
                    ? orbit::SOISearchResult{begin_ut_sec, begin_ut_sec}
                    : search_atmospheric_entry(
                          primary, arc, begin_ut_sec, end_ut_sec, atmospheric_search_steps
                      );
            if (search.crossing_ut && *search.crossing_ut < atmospheric_limit) {
              atmospheric_limit = *search.crossing_ut;
              atmospheric_coverage.reset();
            } else if (!search.crossing_ut && search.searched_through < end_ut_sec) {
              restrict_coverage(search.searched_through);
            }
          };
          if (origins_.origins().size() == 1) {
            restrict_entry(primary, seed, ut_sec_, atmospheric_limit);
          } else {
            const auto patches =
                orbit::build_step_patches(origins_, seed, ut_sec_, atmospheric_limit);
            for (const auto &patch : patches.patches) {
              if (patch.begin_ut >= atmospheric_limit) break;
              restrict_entry(
                  body(patch.orbit.origin_id),
                  patch.orbit,
                  patch.begin_ut,
                  std::min(patch.end_ut, atmospheric_limit)
              );
            }
            restrict_coverage(patches.searched_through);
          }
        } catch (const std::exception &error) {
          atmospheric_limit = ut_sec_;
          atmospheric_coverage = BlockedTick{
              id, next_ut_sec, ut_sec_, TickBlockReason::incomplete_coverage, error.what()
          };
        }
      }
      if (controlled_entry) break;
      if (atmospheric_limit < next_ut_sec) interval.subdivided = true;
      const double limit = event_limit(candidates, atmospheric_limit);
      if (!interval.changed.empty()) {
        result.blocked = physics_manager_->reconsider_checkpoint(
            *this, std::exchange(interval.changed, {}), limit, result.facts
        );
        if (result.blocked) break;
      }
      if (!contacts.empty()) {
        if (!interval.subdivided && boundaries) interval.duration = boundaries->duration;
        interval.subdivided = true;
      }
      interval.terrain_candidates.clear();
      if (ut_sec_ < limit) {
        result.blocked = advance_motion_segment(limit, interval, result.facts);
      } else if (!contacts.empty() && contacts.front().ut_sec == ut_sec_) {
        const PhysicsManager::Step current;
        for (const auto &[id, forecast] :
             physics_manager_->forecast_ground(*this, current, ut_sec_)) {
          if (auto event = physics_manager_->instant_ground_event(*this, id, forecast)) {
            interval.terrain_candidates.push_back(std::move(*event));
            continue;
          }
          if (!result.blocked)
            result.blocked = BlockedTick{
                id,
                next_ut_sec,
                ut_sec_,
                TickBlockReason::terrain_unresolved,
                "Terrain requires attention at the current epoch"
            };
          interval.terrain_candidates.push_back(
              {ut_sec_,
               forecast.contact ? TimedEventReason::localized_collision
                                : TimedEventReason::coverage_limit,
               id,
               {},
               forecast.motion.body,
               forecast.contact}
          );
        }
      }
      for (const auto &candidate : candidates) {
        const bool simultaneous = std::ranges::any_of(
            interval.terrain_candidates, [&](const TimedEventCandidate &ground) {
              return std::abs(ground.ut_sec - candidate.ut_sec) <= 1e-7;
            }
        );
        if ((ut_sec_ == limit && candidate.ut_sec == limit) || (result.blocked && simultaneous))
          result.candidates.push_back(candidate);
      }
      result.candidates.insert(
          result.candidates.end(),
          interval.terrain_candidates.begin(),
          interval.terrain_candidates.end()
      );
      if (result.blocked) break;
      bool changed_surface = false;
      for (const auto &candidate : interval.terrain_candidates) {
        if (!candidate.surface_admission || candidate.ut_sec != ut_sec_) continue;
        interval.subdivided = true;
        prepare_subdivided_actuation(interval, result.facts);
        const auto admission =
            physics_manager_->apply_surface_admission(*this, *candidate.surface_admission);
        result.facts.emplace_back(admission);
        if (admission.decision != SurfaceAdmission::Decision::enter)
          interval.refused_surface_admission.insert(admission.craft_id);
        changed_surface = true;
      }
      if (changed_surface) continue;
      std::set<CraftId> ground_impacts;
      for (const auto &candidate : interval.terrain_candidates) {
        if (!candidate.instant_ground || candidate.ut_sec != ut_sec_ ||
            !ground_impacts.insert(candidate.craft_id).second)
          continue;
        interval.subdivided = true;
        prepare_subdivided_actuation(interval, result.facts);
        if (physics_manager_->resolve_ground_event(*this, candidate, result.facts)) {
          interval.changed.insert(candidate.craft_id);
          continue;
        }
        result.facts.emplace_back(
            TerrainCollisionDiagnostic{
                candidate.craft_id,
                *candidate.body,
                ut_sec_,
                TerrainForecast::Fallback::surface_unavailable
            }
        );
        result.blocked = BlockedTick{
            candidate.craft_id,
            next_ut_sec,
            ut_sec_,
            TickBlockReason::terrain_unresolved,
            "Terrain contact cannot enter a surface world at the common checkpoint"
        };
        break;
      }
      if (result.blocked) break;
      if (!interval.terrain_candidates.empty() && ++coverage_prefixes == 64) {
        const auto &candidate = interval.terrain_candidates.front();
        if (candidate.body)
          result.facts.emplace_back(
              TerrainCollisionDiagnostic{
                  candidate.craft_id,
                  *candidate.body,
                  ut_sec_,
                  TerrainForecast::Fallback::missing_motion
              }
          );
        result.blocked = BlockedTick{
            interval.terrain_candidates.front().craft_id,
            next_ut_sec,
            ut_sec_,
            TickBlockReason::terrain_unresolved,
            "Terrain clearance search exhausted its prefixes"
        };
        break;
      }
      if (ut_sec_ < limit || !interval.changed.empty()) continue;
      if (atmospheric_coverage && ut_sec_ == *atmospheric_coverage->searched_through &&
          (contacts.empty() || contacts.front().ut_sec != limit)) {
        result.blocked = std::move(atmospheric_coverage);
        break;
      }
      if (contacts.empty() || contacts.front().ut_sec != limit) {
        if (limit < next_ut_sec && limit == atmospheric_limit) continue;
        break;
      }
      prepare_subdivided_actuation(interval, result.facts);
      std::set<CraftId> impacted;
      for (const auto &event : contacts) {
        if (physics_manager_->resolve_instant_event(*this, event, result.facts)) {
          impacted.insert(event.pair.first);
          impacted.insert(event.pair.second);
        }
      }
      if (!impacted.empty() && boundaries) {
        boundaries->refresh(*this, impacted, result.facts);
        next_ut_sec = std::max(ut_sec_, boundaries->limit(*this));
      }
    }
  } catch (const std::exception &error) {
    record_advance_failure(error);
  }
  if (interval.subdivided && interval.actuation_prepared && ut_sec_ > interval.start) {
    try {
      const double committed = ut_sec_ == interval.start + interval.duration
                                   ? interval.duration
                                   : ut_sec_ - interval.start;
      std::set<CraftId> settled;
      for (const auto &[id, evaluation] : prepared_plugins_->neighborhoods) {
        auto &craft = *craft_.at(id).craft;
        craft.settle_prepared(committed);
        craft.newtonian().clear_part_loads();
        settled.insert(id);
      }
      PhysicsManager::Step committed_step;
      physics_manager_->synchronize_committed_masses(*this, committed_step, settled);
      prepared_plugins_.reset();
      publish_tick(ut_sec_);
      // the committed prefix is visible even if its remainder could not advance
      finish_motion_effects(committed, result.facts);
    } catch (const std::exception &error) {
      record_advance_failure(error);
    }
  }
  if (!result.blocked && ut_sec_ > interval.start) physics_manager_->settle_supported_craft(*this);
  drain_landed_facts(result.facts);
  std::ranges::stable_sort(result.candidates, {}, [](const TimedEventCandidate &candidate) {
    return std::tuple{
        candidate.ut_sec, candidate.reason, candidate.craft_id, candidate.peer, candidate.body
    };
  });
  std::ranges::stable_sort(result.facts, {}, [](const TickFact &fact) {
    return std::visit([](const auto &item) { return item.ut_sec; }, fact);
  });
  return result;
}

void Universe::prepare_plugin_interval(double duration, bool pilot_locked, bool subdivided) {
  if (prepared_plugins_ && prepared_plugins_->start_ut_sec == ut_sec_ &&
      prepared_plugins_->dt_sec == duration && prepared_plugins_->pilot_locked == pilot_locked &&
      prepared_plugins_->subdivided == subdivided)
    return;
  if (prepared_plugins_) {
    for (const auto &[id, evaluation] : prepared_plugins_->neighborhoods) {
      const auto found = craft_.find(id);
      if (found != craft_.end()) found->second.craft->newtonian().discard_prepared_part_loads();
    }
  }
  prepared_plugins_ = PreparedPluginInterval{ut_sec_, duration, pilot_locked, subdivided, {}, {}};
}

void Universe::apply_interval_input(MotionInterval &interval, std::vector<TickFact> &facts) {
  if (interval.apply_held) {
    for (const auto id : craft_order_) {
      const auto *session = control(session_for_craft(id));
      if (session && session->attached() && !craft_is_frozen(id))
        (void)apply_held_input(session->id());
    }
    interval.apply_held = false;
  }
  reconcile_actuation(facts);
}

void Universe::prepare_subdivided_actuation(
    MotionInterval &interval, std::vector<TickFact> &facts
) {
  if (interval.actuation_prepared) return;
  if (prepared_plugins_ && prepared_plugins_->start_ut_sec == interval.start &&
      prepared_plugins_->dt_sec == interval.duration &&
      prepared_plugins_->pilot_locked == interval.pilot_locked) {
    prepared_plugins_->subdivided = true;
  } else {
    prepare_plugin_interval(interval.duration, interval.pilot_locked, true);
  }
  apply_interval_input(interval, facts);
  for (const auto id : craft_order_) {
    if (craft_is_frozen(id) || prepared_plugins_->neighborhoods.contains(id)) continue;
    auto &craft = *craft_.at(id).craft;
    const auto seed =
        landed_state(id)
            ? landed_frame(*landed_state(id), interval.start).origin
            : orbit::OrbitState{interval.start, craft.state_at(interval.start), craft.origin_id()};
    const auto inertia = craft.mass_properties().moment_of_inertia_kg_m2;
    craft.tick_part_plugins({
        interval.start,
        interval.duration,
        seed.origin_id,
        seed.state,
        interval.pilot_locked,
        orbit::orbital_orientation(seed.state),
        autosteer_actuation_permitted(id),
    });
    prepared_plugins_->neighborhoods.try_emplace(id, inertia);
  }
  interval.actuation_prepared = true;
}

std::optional<BlockedTick> Universe::advance_motion_segment(
    double next_ut_sec, MotionInterval &interval, std::vector<TickFact> &facts
) {
  double dt_sec = interval.subdivided ? next_ut_sec - ut_sec_ : interval.duration;
  const bool pilot_locked = interval.pilot_locked;
  const bool recover = interval.recover;
  std::vector<PreparedCraftStep> steps;
  std::vector<PreparedCrossing> crossings;
  steps.reserve(craft_order_.size());
  struct PendingFreeze {
    BlockedTick failure;
    std::optional<orbit::OrbitState> last_valid;
  };
  std::vector<PendingFreeze> freezing;
  std::vector<CraftId> excluded;
  std::map<CraftId, orbit::OrbitState> waking;

  for (const auto id : craft_order_) {
    const auto &entry = craft_.at(id);
    if (entry.landed) continue;
    const auto &craft = *entry.craft;
    const bool live = entry.solver_owns_motion();
    if (live && !recover) continue;

    auto working_seed = craft.orbit_state();
    if (entry.frozen && entry.frozen->last_valid &&
        entry.frozen->seed_revision == craft.seed_revision()) {
      working_seed = *entry.frozen->last_valid;
      working_seed.epoch = ut_sec_;
    }
    const auto current_state = [&] {
      if (working_seed == craft.orbit_state()) return craft.state_at(ut_sec_);
      return working_seed.state;
    };
    const auto prepare = [&]() -> std::optional<BlockedTick> {
      const auto invalid = [&](const std::exception &error) -> BlockedTick {
        return {id, next_ut_sec, {}, TickBlockReason::invalid_trajectory, error.what()};
      };
      const auto numerical = [&] {
        if (!recover || live) return false;
        try {
          const bool has_checkpoint = !entry.frozen && entry.last_valid &&
                                      entry.last_valid->epoch == ut_sec_ &&
                                      entry.published_seed_revision == craft.seed_revision();
          const auto start =
              has_checkpoint ? *entry.last_valid
                             : orbit::OrbitState{ut_sec_, current_state(), working_seed.origin_id};
          if (in_atmosphere(body(start.origin_id), start.state)) return false;
          const auto seed = orbit::numerical_coast(origins_, start, next_ut_sec);
          if (!seed) return false;
          if (entry.frozen) waking.emplace(id, start);
          steps.push_back({
              id,
              {next_ut_sec,
               dt_sec,
               seed->origin_id,
               seed->state,
               pilot_locked,
               orbit::orbital_orientation(start.state),
               autosteer_actuation_permitted(id)},
              seed,
              start,
          });
          return true;
        } catch (const std::domain_error &) {
          return false;
        } catch (const std::runtime_error &) {
          return false;
        } catch (const std::invalid_argument &) {
          return false;
        }
      };
      try {
        if (live) {
          (void)current_state();
          return {};
        }
        const auto &primary = body(working_seed.origin_id);
        if (!entry.frozen && primary.atmosphere() && !craft.parts().empty()) {
          const auto state = current_state();
          if (in_atmosphere(primary, state)) {
            const auto inertia = craft.mass_properties().moment_of_inertia_kg_m2;
            const AtmosphericState start{
                {ut_sec_, state, working_seed.origin_id},
                craft.newtonian().angle_rad(),
                inertia > 0 ? craft.newtonian().angular_momentum_kg_m2_per_s() / inertia : 0,
            };
            AtmosphericState end;
            try {
              end = advance_atmospheric_interval(primary, craft, start, next_ut_sec);
            } catch (const std::exception &error) {
              return BlockedTick{
                  id,
                  next_ut_sec,
                  ut_sec_,
                  TickBlockReason::atmospheric_integration_failed,
                  error.what()
              };
            }
            steps.push_back({
                id,
                {next_ut_sec,
                 dt_sec,
                 end.orbit.origin_id,
                 end.orbit.state,
                 pilot_locked,
                 orbit::orbital_orientation(end.orbit.state),
                 autosteer_actuation_permitted(id)},
                {},
                start.orbit,
                start,
                end,
            });
            return {};
          }
        }
        const auto coverage =
            recover ? orbit::build_step_patches(origins_, working_seed, ut_sec_, next_ut_sec)
                    : orbit::build_patches(origins_, working_seed, ut_sec_, next_ut_sec);
        const auto *destination = coverage.patch_at(next_ut_sec);
        if (!destination) {
          if (numerical()) return {};
          const bool resolved = coverage.endpoint_resolved;
          return BlockedTick{
              id,
              next_ut_sec,
              coverage.searched_through,
              resolved ? TickBlockReason::incomplete_coverage
                       : TickBlockReason::unresolved_endpoint,
              resolved ? "SOI search did not reach the requested UT"
                       : "SOI search ended at an unresolved crossing"
          };
        }

        const auto &seed = destination->orbit;
        const auto mu = origins_.origin(seed.origin_id).gravitational_parameter;
        const auto state = seed == craft.orbit_state()
                               ? craft.state_at(next_ut_sec)
                               : orbit::UniversalPropagator(mu, seed).state_at(next_ut_sec);
        if (entry.frozen)
          waking.emplace(id, orbit::OrbitState{ut_sec_, current_state(), working_seed.origin_id});
        // Each destination patch already carries both vectors translated at its crossing UT.
        const auto *first = coverage.patches.data();
        for (const auto *patch = first + 1; patch <= destination; ++patch)
          crossings.push_back({id, (patch - 1)->orbit.origin_id, patch->orbit});
        steps.push_back(
            {id,
             {next_ut_sec,
              dt_sec,
              seed.origin_id,
              state,
              pilot_locked,
              orbit::orbital_orientation(seed.state),
              autosteer_actuation_permitted(id)},
             {},
             working_seed}
        );
        return {};
      } catch (const std::domain_error &error) {
        if (!numerical()) return invalid(error);
      } catch (const std::runtime_error &error) {
        if (!numerical()) return invalid(error);
      } catch (const std::invalid_argument &error) {
        if (!numerical()) return invalid(error);
      }
      return {};
    };
    auto failure = prepare();
    if (!failure) continue;
    if (!recover || failure->reason == TickBlockReason::atmospheric_integration_failed)
      return failure;

    auto last_valid = entry.frozen ? entry.frozen->last_valid : entry.last_valid;
    if (!entry.frozen && (!last_valid || last_valid->epoch < ut_sec_)) {
      try {
        if (const auto sample = sample_live_craft(id))
          last_valid = orbit::OrbitState{sample->ut_sec, sample->state, sample->output_origin_id};
      } catch (const std::domain_error &) {
        // Retain the last validated endpoint if the current conic cannot be sampled.
      } catch (const std::runtime_error &) {
      } catch (const std::invalid_argument &) {}
    }
    excluded.push_back(id);
    freezing.push_back({std::move(*failure), last_valid});
  }

  const double interval_start_ut_sec = ut_sec_;
  if (!interval.subdivided) prepare_plugin_interval(dt_sec, pilot_locked, false);

  // Validate all rails endpoints before changing shared solver membership.
  PhysicsManager::Step physics_step;
  if (auto blocked =
          physics_manager_->prepare(*this, physics_step, next_ut_sec, recover, excluded, waking))
    return blocked;

  facts.insert(
      facts.end(), physics_step.surface_grouping.begin(), physics_step.surface_grouping.end()
  );
  const auto first_recovery_fact = facts.size();
  for (auto &[failure, last_valid] : freezing) {
    auto &entry = craft_.at(failure.craft_id);
    if (!entry.frozen) entry.frozen = FrozenState{last_valid, entry.craft->seed_revision()};
    facts.emplace_back(
        FrozenCraft{
            std::move(failure),
            next_ut_sec,
            last_valid ? std::optional{last_valid->epoch} : std::nullopt
        }
    );
  }
  for (const auto &[id, seed] : waking) {
    auto &entry = craft_.at(id);
    entry.craft->install_orbit_seed(seed);
    entry.frozen.reset();
    facts.emplace_back(RecoveredCraft{id, next_ut_sec});
  }
  const auto last_recovery_fact = facts.size();
  if (interval.subdivided) prepare_subdivided_actuation(interval, facts);
  else apply_interval_input(interval, facts);

  std::set<CraftId> initially_local;
  std::optional<BlockedTick> blocked;
  for (;;) {
    for (auto &[local, prepared] : physics_step.neighborhoods) {
      for (const auto &[id, member] : local->members) {
        initially_local.insert(id);
        auto &registered = *craft_.at(id).craft;
        auto evaluation = prepared_plugins_->neighborhoods.find(id);
        if (evaluation == prepared_plugins_->neighborhoods.end() && !interval.subdivided) {
          const auto start_inertia = registered.mass_properties().moment_of_inertia_kg_m2;
          const auto start_state = registered.state_at(ut_sec_);
          registered.tick_part_plugins({
              ut_sec_,
              dt_sec,
              registered.origin_id(),
              start_state,
              pilot_locked,
              orbit::orbital_orientation(start_state),
              autosteer_actuation_permitted(id),
          });
          evaluation = prepared_plugins_->neighborhoods.try_emplace(id, start_inertia).first;
        }
        if (!craft_.at(id).solver_owns_motion()) {
          prepared.outcomes[id].rails_start_inertia =
              evaluation != prepared_plugins_->neighborhoods.end()
                  ? evaluation->second.start_inertia
                  : registered.mass_properties().moment_of_inertia_kg_m2;
        }
      }
    }
    const auto links = physics_manager_->prepared_clear_pass_links(*this);
    if (links.empty()) break;
    PhysicsManager::Step regrouped;
    blocked = physics_manager_->prepare(
        *this, regrouped, next_ut_sec, recover, excluded, waking, {}, false, links
    );
    if (blocked) break;
    facts.insert(facts.end(), regrouped.surface_grouping.begin(), regrouped.surface_grouping.end());
    physics_step = std::move(regrouped);
  }
  if (!blocked) {
    physics_manager_->collect_inputs(*this, physics_step);
    if (interval.subdivided) {
      for (auto &[local, segment] : physics_step.neighborhoods) {
        if (!segment.certified_coast.empty() &&
            std::ranges::any_of(segment.outcomes, [](const auto &entry) {
              return entry.second.physics_event;
            }))
          segment.certified_coast.clear();
      }
    }
    if (auto terrain_block = physics_manager_->prepare_ground(
            *this, physics_step, next_ut_sec, interval.terrain_candidates
        )) {
      for (auto i = first_recovery_fact; i < last_recovery_fact; ++i)
        std::visit([&](auto &fact) { fact.ut_sec = ut_sec_; }, facts[i]);
      return terrain_block;
    }
    const auto ground = physics_manager_->forecast_ground(
        *this, physics_step, event_limit(interval.terrain_candidates, next_ut_sec)
    );

    for (const auto &[id, forecast] : ground) {
      if (auto event = physics_manager_->instant_ground_event(*this, id, forecast)) {
        interval.terrain_candidates.push_back(std::move(*event));
        continue;
      }
      interval.terrain_candidates.push_back(
          {forecast.certified_through_ut_sec,
           TimedEventReason::coverage_limit,
           id,
           {},
           forecast.motion.body,
           {}}
      );
      if (forecast.contact)
        interval.terrain_candidates.push_back(
            {forecast.ut_sec,
             TimedEventReason::localized_collision,
             id,
             {},
             forecast.motion.body,
             forecast.contact}
        );
    }
    for (const auto &admission : physics_manager_->surface_admission(
             *this, physics_step, next_ut_sec, ground, interval.refused_surface_admission
         )) {
      if (admission.decision == SurfaceAdmission::Decision::retain ||
          admission.decision == SurfaceAdmission::Decision::refuse) {
        facts.emplace_back(admission);
        if (admission.decision == SurfaceAdmission::Decision::refuse)
          interval.refused_surface_admission.insert(admission.craft_id);
        continue;
      }
      interval.terrain_candidates.push_back(
          {admission.ut_sec,
           TimedEventReason::admission_opportunity,
           admission.craft_id,
           {},
           admission.body,
           {},
           admission}
      );
    }
    const auto terrain_limit = event_limit(interval.terrain_candidates, next_ut_sec);
    std::erase_if(interval.terrain_candidates, [&](const TimedEventCandidate &candidate) {
      return candidate.instant_ground || candidate.reason != TimedEventReason::localized_collision
                 ? candidate.ut_sec != terrain_limit
                 : candidate.ut_sec - terrain_limit > 1e-7;
    });
    if (terrain_limit == ut_sec_ && !interval.terrain_candidates.empty()) {
      for (auto i = first_recovery_fact; i < last_recovery_fact; ++i)
        std::visit([&](auto &fact) { fact.ut_sec = ut_sec_; }, facts[i]);
      if (std::ranges::any_of(
              interval.terrain_candidates, [](const TimedEventCandidate &candidate) {
                return candidate.surface_admission.has_value();
              }
          ))
        return {};
      if (std::ranges::any_of(interval.terrain_candidates, &TimedEventCandidate::instant_ground) &&
          std::ranges::none_of(interval.terrain_candidates, [](const auto &candidate) {
            return candidate.reason == TimedEventReason::coverage_limit;
          })) {
        interval.subdivided = true;
        prepare_subdivided_actuation(interval, facts);
        return {};
      }
      const auto id = interval.terrain_candidates.front().craft_id;
      return BlockedTick{
          id,
          next_ut_sec,
          ut_sec_,
          TickBlockReason::terrain_unresolved,
          "Terrain requires clearance or contact handling before motion can continue"
      };
    }
    for (auto &[local, neighborhood] : physics_step.neighborhoods)
      neighborhood.ground_certified = true;
    blocked = physics_manager_->solve(
        *this,
        physics_step,
        next_ut_sec,
        terrain_limit,
        [&](double reached) -> std::optional<BlockedTick> {
          std::erase_if(crossings, [&](const PreparedCrossing &crossing) {
            return crossing.destination.epoch > reached;
          });
          for (auto &step : steps) {
            try {
              auto seed = step.start;
              for (const auto &crossing : crossings)
                if (crossing.id == step.id) seed = crossing.destination;
              if (step.atmospheric_start) {
                step.atmospheric_end = advance_atmospheric_interval(
                    body(seed.origin_id), craft(step.id), *step.atmospheric_start, reached
                );
                seed = step.atmospheric_end->orbit;
              }
              if (step.fallback_seed) {
                step.fallback_seed = orbit::numerical_coast(origins_, step.start, reached);
                if (!step.fallback_seed)
                  return BlockedTick{
                      step.id,
                      next_ut_sec,
                      {},
                      TickBlockReason::invalid_trajectory,
                      "Numerical motion cannot reach the solver checkpoint"
                  };
                seed = *step.fallback_seed;
              }
              const auto mu = origins_.origin(seed.origin_id).gravitational_parameter;
              step.endpoint.ut_sec = reached;
              step.endpoint.dt_sec = reached - interval_start_ut_sec;
              step.endpoint.origin_id = seed.origin_id;
              step.endpoint.state = seed.epoch == reached
                                        ? seed.state
                                        : orbit::UniversalPropagator(mu, seed).state_at(reached);
              step.endpoint.orbital_orientation = orbit::orbital_orientation(seed.state);
            } catch (const std::exception &error) {
              return BlockedTick{
                  step.id,
                  next_ut_sec,
                  ut_sec_,
                  step.atmospheric_start ? TickBlockReason::atmospheric_integration_failed
                                         : TickBlockReason::invalid_trajectory,
                  error.what()
              };
            }
          }
          return {};
        }
    );
    if (!blocked && physics_step.reached_ut < terrain_limit) interval.terrain_candidates.clear();
    if (!blocked &&
        (physics_step.reached_ut < next_ut_sec ||
         std::ranges::any_of(interval.terrain_candidates, &TimedEventCandidate::instant_ground))) {
      next_ut_sec = physics_step.reached_ut;
      dt_sec = next_ut_sec - interval_start_ut_sec;
      interval.subdivided = true;
      prepare_subdivided_actuation(interval, facts);
      interval.changed = std::move(physics_step.changed);
      for (auto i = first_recovery_fact; i < last_recovery_fact; ++i)
        std::visit([&](auto &fact) { fact.ut_sec = next_ut_sec; }, facts[i]);
    }
  }

  // Only the common committed prefix can consume the prepared fuel. The
  // remainder gets fresh plugin outputs when it is requested again.
  const double committed_dt = blocked ? ut_sec_ - interval_start_ut_sec : dt_sec;
  if (!interval.subdivided && committed_dt > 0) {
    for (const auto id : initially_local) {
      auto &evaluation = prepared_plugins_->neighborhoods.at(id);
      if (evaluation.settled) continue;
      auto &registered = *craft_.at(id).craft;
      registered.settle_prepared(committed_dt);
      evaluation.settled = true;
      if (blocked) registered.newtonian().discard_prepared_part_loads();
    }
    physics_manager_->synchronize_committed_masses(*this, physics_step, initially_local);
  }
  if (blocked) {
    for (auto i = first_recovery_fact; i < last_recovery_fact; ++i)
      std::visit([&](auto &fact) { fact.ut_sec = ut_sec_; }, facts[i]);
    publish_tick(ut_sec_);
    return blocked;
  }

  for (const auto &step : steps) {
    if (initially_local.contains(step.id)) continue;
    auto &registered = *craft_.at(step.id).craft;
    const auto advance_attitude = [&] {
      if (step.atmospheric_end) {
        const auto &end = *step.atmospheric_end;
        const auto inertia = registered.mass_properties().moment_of_inertia_kg_m2;
        registered.newtonian().set_solved_attitude(
            end.angle_rad, end.angular_velocity_rad_per_s, end.angular_velocity_rad_per_s * inertia
        );
      } else {
        registered.coast_rails_motion(dt_sec);
      }
    };
    if (interval.subdivided) {
      advance_attitude();
    } else if (!prepared_plugins_->settled_rails.contains(step.id)) {
      advance_attitude();
      registered.tick_part_plugins(step.endpoint);
      registered.settle_prepared(dt_sec);
      prepared_plugins_->settled_rails.insert(step.id);
    }
  }

  if (!interval.subdivided) {
    for (const auto id : craft_order_) {
      auto &entry = craft_.at(id);
      if (!entry.landed || prepared_plugins_->settled_rails.contains(id)) continue;
      const auto frame = landed_frame(*entry.landed, next_ut_sec);
      entry.craft->tick_part_plugins(
          {next_ut_sec,
           dt_sec,
           frame.origin.origin_id,
           frame.origin.state,
           pilot_locked,
           orbit::orbital_orientation(frame.origin.state),
           autosteer_actuation_permitted(id)}
      );
      entry.craft->settle_prepared(dt_sec);
      entry.craft->newtonian().clear_part_loads();
      prepared_plugins_->settled_rails.insert(id);
    }
  }

  // Preserve each same-UT chain and insertion order across craft for ties.
  std::ranges::stable_sort(crossings, {}, [](const PreparedCrossing &crossing) {
    return crossing.destination.epoch;
  });

  for (const auto &crossing : crossings) {
    const auto *outcome = physics_step.outcome(crossing.id);
    if (outcome && outcome->motion) continue;
    auto &entry = craft_.at(crossing.id);
    auto &craft = *entry.craft;
    const auto &seed = crossing.destination;
    if (entry.reference_altitude && entry.reference_altitude->orbit.origin_id == crossing.from) {
      try {
        auto source = seed.state;
        const auto offset = origins_.offset(seed.origin_id, crossing.from, seed.epoch);
        source.position += offset.position;
        source.velocity += offset.velocity;
        update_velocity_reference(
            entry, {seed.epoch, source, crossing.from}, craft.seed_revision(), true
        );
      } catch (const std::exception &) {
        entry.reference_altitude.reset();
      }
    }
    craft.install_orbit_seed(seed);
    update_velocity_reference(entry, seed, craft.seed_revision(), true);
    facts.emplace_back(AppliedSOICrossing{crossing.id, seed.epoch, crossing.from, seed.origin_id});
  }
  for (auto &step : steps) {
    auto &craft = *craft_.at(step.id).craft;
    const auto *outcome = physics_step.outcome(step.id);
    if (step.fallback_seed && (!outcome || !outcome->motion)) {
      craft.install_orbit_seed(*step.fallback_seed);
      facts.emplace_back(NumericalFallback{step.id, next_ut_sec});
    }
    if (step.atmospheric_end && !initially_local.contains(step.id)) {
      craft.install_orbit_seed(step.atmospheric_end->orbit);
      if (interval.subdivided) interval.changed.insert(step.id);
    }
    if (outcome) {
      outcome->coast_if_needed(craft, dt_sec);
    } else {
      (void)craft.commit_rails_motion(step.endpoint, interval.subdivided);
    }
    craft_.at(step.id).last_valid =
        orbit::OrbitState{next_ut_sec, step.endpoint.state, step.endpoint.origin_id};
  }
  physics_manager_->finish(*this, physics_step, next_ut_sec, facts);
  if (!interval.subdivided) {
    for (const auto &[local, prepared] : physics_step.neighborhoods)
      for (const auto &[id, member] : local->members)
        craft_.at(id).craft->newtonian().clear_part_loads();
  }
  publish_tick(next_ut_sec);
  if (!interval.subdivided) finish_motion_effects(dt_sec, facts);
  return {};
}

void Universe::drain_landed_facts(std::vector<TickFact> &facts) {
  facts.insert(
      facts.end(),
      std::make_move_iterator(landed_facts_.begin()),
      std::make_move_iterator(landed_facts_.end())
  );
  landed_facts_.clear();
}

void Universe::finish_motion_effects(double dt_sec, std::vector<TickFact> &facts) {
  for (const auto id : craft_order_) {
    auto &frame = craft_.at(id).craft->effect_frame_;
    if (!frame) continue;
    if (craft_is_frozen(id)) {
      frame.reset();
      continue;
    }
    const auto sample = sample_live_craft(id);
    if (!sample) {
      frame.reset();
      continue;
    }
    const orbit::OrbitState anchor{sample->ut_sec, sample->state, sample->output_origin_id};
    if (!frame->advance(origins_, anchor)) frame.reset();
  }
  update_nozzle_frames();
  particles_.step(*this, dt_sec);
  // Publish effects from the last firing interval before a dry engine shuts down.
  reconcile_actuation(facts);
  expire_detached_controls();
  physics_manager_->update_shadow_residency(*this, dt_sec / warp().warp);
}

} // namespace flop::world
