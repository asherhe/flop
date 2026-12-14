#include "flop/world/universe.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include "flop/craft/instance_ids.hpp"
#include "flop/craft/plugins/engine.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/local_physics_world.hpp"
#include "flop/world/comoving_frame.hpp"

namespace flop::world {
namespace {

constexpr double RAILS_QUIET_SEC = 0.25;
constexpr double RAILS_POSITION_ERROR_METERS = 0.001;
constexpr double RAILS_ANGLE_ERROR_RAD = 0.001;
constexpr double RAILS_VELOCITY_ERROR_M_PER_S = 0.01;
constexpr double RAILS_SPIN_ERROR_RAD_PER_S = 0.01;

bool fits_rails_motion(
    const craft::Craft &craft,
    const physics::LocalPhysicsWorld &world,
    const orbit::OrbitState &center_of_mass
) {
  const auto rigid = craft.sample_parts(center_of_mass, world.snapshot());
  for (std::size_t index = 0; index < rigid.size(); ++index) {
    const auto actual = world.part_state(index);
    const auto &expected = rigid[index];
    const bool within_tolerance =
        (actual.pose.position_meters - expected.pose.position_meters).length() <=
            RAILS_POSITION_ERROR_METERS &&
        std::abs(shortest_angle_delta(actual.pose.angle_rad, expected.pose.angle_rad)) <=
            RAILS_ANGLE_ERROR_RAD &&
        (actual.velocity_m_per_s - expected.velocity_m_per_s).length() <=
            RAILS_VELOCITY_ERROR_M_PER_S &&
        std::abs(actual.angular_velocity_rad_per_s - expected.angular_velocity_rad_per_s) <=
            RAILS_SPIN_ERROR_RAD_PER_S;
    if (!within_tolerance) {
      return false;
    }
  }
  return true;
}

struct PreparedCraftStep {
  CraftId id;
  craft::plugin::StepState endpoint;
};

struct SolvedLocalMotion {
  orbit::OrbitState center_of_mass;
  double angular_momentum_kg_m2_per_s;
};

struct PreparedCrossing {
  CraftId id;
  orbit::OriginId from;
  orbit::OrbitState destination;
};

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

struct Universe::LocalPhysics {
  CraftId craft_id;
  CraftId anchor_id;
  int substeps;
  std::unique_ptr<ComovingFrame> frame;
  physics::LocalPhysicsWorld world;
  std::vector<physics::PartColliders> colliders;
  physics::WeldSettings weld;
  LocalPhysicsPolicy policy;
  bool authoritative;
  std::optional<double> quiet_since_ut{};
};

Universe::~Universe() = default;

Universe::Universe(
    std::vector<BodyConfig> configs, double initial_ut_sec, double gravitational_constant
) : Universe(std::move(configs), {}, initial_ut_sec, gravitational_constant) {}

Universe::Universe(
    std::vector<BodyConfig> configs,
    std::vector<craft::ResourceTypeConfig> resource_configs,
    double initial_ut_sec,
    double gravitational_constant
) :
    ut_sec_(valid_ut(initial_ut_sec)),
    gravitational_constant_(valid_gravitational_constant(gravitational_constant)),
    bodies_(make_bodies(std::move(configs), gravitational_constant_, *this)),
    origins_(make_origins(bodies_)), body_origin_ids_(make_body_origin_ids(bodies_, origins_)),
    root_origin_id_(root_origin_id(origins_)), resources_(std::move(resource_configs)) {}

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
  return sample_craft_orbit(found->second, output_origin_id);
}

std::optional<LiveOrbitSample> Universe::sample_live_craft(CraftId id) const {
  const auto found = craft_.find(id);
  if (found == craft_.end()) {
    return std::nullopt;
  }
  return sample_craft_orbit(found->second, found->second.published_seed.origin_id);
}

LiveOrbitSample Universe::sample_craft_orbit(
    const CraftEntry &entry, orbit::OriginId output_origin_id
) const {
  const auto &seed = entry.published_seed;
  const auto primary_origin_id = seed.origin_id;
  orbit::StateVectors state;
  if (entry.craft->seed_revision() == entry.published_seed_revision) {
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

std::vector<CoordState> Universe::sample_craft_parts(
    CraftId id, const CoordFrameSnapshot &frame
) const {
  if (frame.origin.epoch != ut_sec_) {
    throw std::invalid_argument("Part sampling requires a frame at committed UT");
  }
  const auto &registered = craft(id);
  if (local_physics_authoritative(id)) {
    const auto &world = local_physics_->world;
    const auto transform = CoordTransform::between(origins_, world.snapshot(), frame);
    auto states = world.part_states();
    for (auto &state : states)
      state = transform.transform_state(state);
    return states;
  }

  const auto sample = sample_live_craft(id).value();
  return registered.sample_parts({sample.ut_sec, sample.state, sample.output_origin_id}, frame);
}

CraftId Universe::add_craft(
    craft::CraftConfig config, std::vector<craft::PartTypeConfig> part_types
) {
  if (config.instantiate_ids) craft::instantiate_craft_ids(config);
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
    craft_.emplace(id, CraftEntry{std::move(craft), seed, seed_revision});
  } catch (...) {
    craft_order_.pop_back();
    throw;
  }
  ++next_craft_id_;
  return id;
}

const orbit::OrbitForecast *Universe::predict_craft(
    CraftId id, double end_ut, std::size_t search_steps
) {
  if (!std::isfinite(end_ut) || end_ut < ut_sec_) return nullptr;
  auto *craft = mutable_craft(id);
  return craft ? &craft->predict_patches(ut_sec_, end_ut, search_steps) : nullptr;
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

const craft::Craft *Universe::find_craft(CraftId id) const noexcept {
  const auto found = craft_.find(id);
  return found == craft_.end() ? nullptr : found->second.craft.get();
}

craft::Craft *Universe::mutable_craft(CraftId id) noexcept {
  const auto found = craft_.find(id);
  return found == craft_.end() ? nullptr : found->second.craft.get();
}

void Universe::enable_local_physics(
    CraftId craft_id,
    CraftId anchor_id,
    std::span<const physics::PartColliders> colliders,
    const physics::WeldSettings &weld,
    const RecenterThresholds &thresholds,
    int substeps,
    LocalPhysicsPolicy policy
) {
  if (local_physics_) throw std::logic_error("Universe already has a local physics world");
  if (substeps <= 0) throw std::invalid_argument("Local physics requires a positive substep count");

  auto *registered = mutable_craft(craft_id);
  if (!registered) throw std::out_of_range("Unknown local physics craft");
  const auto anchor = sample_live_craft(anchor_id);
  if (!anchor) throw std::out_of_range("Unknown local physics anchor");
  const auto center = sample_live_craft(craft_id).value();
  const orbit::OrbitState anchor_state{ut_sec_, anchor->state, anchor->output_origin_id};
  const orbit::OrbitState center_state{ut_sec_, center.state, center.output_origin_id};
  auto frame = std::make_unique<ComovingFrame>(anchor_state, thresholds);
  const auto frame_snapshot = frame->snapshot();
  auto local = std::unique_ptr<LocalPhysics>(new LocalPhysics{
      craft_id,
      anchor_id,
      substeps,
      std::move(frame),
      physics::LocalPhysicsWorld(
          *registered, origins_, center_state, frame_snapshot, colliders, weld
      ),
      {colliders.begin(), colliders.end()},
      weld,
      policy,
      policy == LocalPhysicsPolicy::manual,
  });
  const auto inertia_per_mass = local->world.part_inertia_per_mass_m2();
  registered->part_inertia_per_mass_m2_.assign(inertia_per_mass.begin(), inertia_per_mass.end());
  if (!local->authoritative) {
    registered->newtonian().coast(registered->mass_properties().moment_of_inertia_kg_m2, 0);
  }
  local_physics_ = std::move(local);
}

bool Universe::can_return_to_rails(CraftId craft_id) const {
  if (!local_physics_authoritative(craft_id) ||
      local_physics_->world.snapshot().origin.epoch != ut_sec_ || !local_physics_->quiet_since_ut ||
      ut_sec_ - *local_physics_->quiet_since_ut < RAILS_QUIET_SEC) {
    return false;
  }
  const auto &registered = craft(craft_id);
  return registered.control().throttle() == 0 && registered.control().manual_steering() == 0 &&
         registered.newtonian().pending_part_loads().empty();
}

bool Universe::return_to_rails(CraftId craft_id) {
  return can_return_to_rails(craft_id) && return_to_rails_for_warp(craft_id);
}

bool Universe::return_to_rails_for_warp(CraftId craft_id) {
  if (!local_physics_ || local_physics_->craft_id != craft_id ||
      local_physics_->world.snapshot().origin.epoch != ut_sec_) {
    return false;
  }

  if (!local_physics_->authoritative) {
    local_physics_.reset();
    return true;
  }

  auto &entry = craft_.at(craft_id);
  auto &craft = *entry.craft;
  auto &newtonian = craft.newtonian();

  // The tick publishes the solved COM before narrowing the rebased part states.
  const auto sample = sample_craft_orbit(entry, entry.published_seed.origin_id);
  const orbit::OrbitState seed{ut_sec_, sample.state, sample.output_origin_id};
  const auto mu = origins_.origin(seed.origin_id).gravitational_parameter;
  (void)orbit::UniversalPropagator(mu, seed);

  const double inertia = craft.mass_properties().moment_of_inertia_kg_m2;
  craft.install_orbit_seed(seed);
  // Keep the published command heading and assembly momentum. Rails uses rigid inertia.
  newtonian.coast(inertia, 0);
  entry.published_seed = craft.orbit_state();
  entry.published_seed_revision = craft.seed_revision();
  local_physics_.reset();
  return true;
}

const physics::LocalPhysicsWorld *Universe::local_physics_world() const noexcept {
  return local_physics_ ? &local_physics_->world : nullptr;
}

bool Universe::local_physics_authoritative(CraftId craft_id) const noexcept {
  return local_physics_ && local_physics_->craft_id == craft_id && local_physics_->authoritative;
}

void Universe::publish_tick(double ut_sec) noexcept {
  for (auto &[id, entry] : craft_) {
    entry.published_seed = entry.craft->orbit_state();
    entry.published_seed_revision = entry.craft->seed_revision();
  }
  ut_sec_ = ut_sec;
}

CoordFrameHandle Universe::effect_frame(CraftId id) {
  auto *craft = mutable_craft(id);
  if (!craft) return {};
  if (!craft->effect_frame_) {
    const auto sample = sample_live_craft(id);
    if (!sample) return {};
    const orbit::OrbitState state{sample->ut_sec, sample->state, sample->output_origin_id};
    craft->effect_frame_ = std::make_shared<ComovingFrame>(state, RecenterThresholds{1e4, 100});
  }
  return CoordFrameHandle{craft->effect_frame_};
}

void Universe::update_nozzle_frames() {
  for (auto &craft : crafts()) {
    const auto id = static_cast<CraftId>(craft.runtime_id());
    const auto sample = sample_live_craft(id);
    if (!sample) continue;
    const orbit::OrbitState center{sample->ut_sec, sample->state, sample->output_origin_id};
    const CoordFrameSnapshot center_frame{center};
    const auto states = sample_craft_parts(id, center_frame);
    const auto parts = craft.parts();
    for (std::size_t i = 0; i < parts.size(); ++i) {
      const auto &part = parts[i];
      const auto &state = states[i];
      const CoordFrameSnapshot part_frame{
          center,
          state.pose.angle_rad,
          state.angular_velocity_rad_per_s,
          state.pose.position_meters,
          state.velocity_m_per_s
      };
      for (const auto &plugin : part.installed_plugins())
        if (auto *engine = dynamic_cast<craft::plugin::EnginePlugin *>(plugin.get()))
          engine->update_nozzle_frame(part_frame);
    }
  }
}

TickResult Universe::tick(double dt_sec) {
  if (!std::isfinite(dt_sec) || dt_sec < 0) {
    throw std::invalid_argument("Universe tick must be finite and nonnegative");
  }
  const double next_ut_sec = ut_sec_ + dt_sec;
  if (dt_sec > 0 && (!std::isfinite(next_ut_sec) || next_ut_sec <= ut_sec_)) {
    throw std::invalid_argument("Universe tick must advance to a finite UT");
  }

  (void)controls_.apply_commands();
  if (dt_sec == 0) {
    return {};
  }

  std::optional<ComovingFrame::PreparedStep> frame_step;
  std::vector<Vec2d> effective_accelerations;
  if (local_physics_) {
    auto &local = *local_physics_;
    frame_step = local.frame->prepare_step(origins_, next_ut_sec);
    if (!frame_step) {
      return {
          {},
          BlockedTick{
              local.craft_id,
              next_ut_sec,
              std::nullopt,
              TickBlockReason::incomplete_coverage,
              "Local physics frame did not reach the requested UT"
          }
      };
    }
    try {
      effective_accelerations = local.world.effective_accelerations(frame_step->motion(), *this);
    } catch (const std::domain_error &error) {
      return {
          {},
          BlockedTick{
              local.craft_id,
              next_ut_sec,
              std::nullopt,
              TickBlockReason::invalid_trajectory,
              error.what()
          }
      };
    }
  }

  std::vector<PreparedCraftStep> steps;
  std::vector<PreparedCrossing> crossings;
  steps.reserve(craft_order_.size());
  for (const auto id : craft_order_) {
    if (local_physics_authoritative(id)) continue;
    const auto &craft = *craft_.at(id).craft;
    const auto invalid_trajectory = [&](const std::exception &error) -> TickResult {
      return {
          {},
          BlockedTick{
              id, next_ut_sec, std::nullopt, TickBlockReason::invalid_trajectory, error.what()
          }
      };
    };

    try {
      // Resolve crossings only over this tick, starting from the committed orbit.
      const auto coverage =
          orbit::build_patches(origins_, craft.orbit_state(), ut_sec_, next_ut_sec);
      const auto *destination = coverage.patch_at(next_ut_sec);
      if (!destination) {
        const bool resolved = coverage.endpoint_resolved;
        return {
            {},
            BlockedTick{
                id,
                next_ut_sec,
                coverage.searched_through,
                resolved ? TickBlockReason::incomplete_coverage
                         : TickBlockReason::unresolved_endpoint,
                resolved ? "SOI search did not reach the requested UT"
                         : "SOI search ended at an unresolved crossing"
            }
        };
      }

      const auto &seed = destination->orbit;
      const auto mu = origins_.origin(seed.origin_id).gravitational_parameter;
      const auto state = seed == craft.orbit_state()
                             ? craft.state_at(next_ut_sec)
                             : orbit::UniversalPropagator(mu, seed).state_at(next_ut_sec);
      // Each destination patch already carries both vectors translated at its crossing UT.
      const auto *first = coverage.patches.data();
      for (const auto *patch = first + 1; patch <= destination; ++patch) {
        crossings.push_back({id, (patch - 1)->orbit.origin_id, patch->orbit});
      }
      steps.push_back(
          {id,
           {next_ut_sec,
            dt_sec,
            seed.origin_id,
            state,
            controls_.pilot_locked(),
            orbit::orbital_orientation(seed.state)}}
      );
    } catch (const std::domain_error &error) {
      return invalid_trajectory(error);
    } catch (const std::runtime_error &error) {
      return invalid_trajectory(error);
    }
  }

  // Both backends are prepared before plugins consume resources or either state is published.
  auto *local = local_physics_.get();
  double rails_start_inertia{};
  bool physics_event{};
  std::optional<SolvedLocalMotion> physics_motion;
  if (local) {
    auto &registered = *craft_.at(local->craft_id).craft;
    if (!local->authoritative) {
      rails_start_inertia = registered.mass_properties().moment_of_inertia_kg_m2;
    }
    const auto &start = registered.orbit_state();
    const auto start_state = registered.state_at(ut_sec_);
    registered.tick_part_plugins({
        ut_sec_,
        dt_sec,
        start.origin_id,
        start_state,
        controls_.pilot_locked(),
        orbit::orbital_orientation(start_state),
    });

    std::vector<double> part_masses_kg;
    part_masses_kg.reserve(registered.parts().size());
    for (const auto &part : registered.parts()) {
      part_masses_kg.push_back(registered.resources().part_mass_kg(part));
    }

    auto &newtonian = registered.newtonian();
    const auto loads = newtonian.pending_part_loads();
    const bool applied_loads = std::ranges::any_of(loads, [](const craft::PartLoad &load) {
      return load.force_in_part_newtons != Vec2d{} || load.torque_newton_meters != 0;
    });
    const auto candidate = frame_step->motion().end();
    local->world.step_in_frame(
        local->craft_id, loads, part_masses_kg, effective_accelerations, candidate, local->substeps
    );
    newtonian.clear_part_loads();
    physics_event = applied_loads || local->world.had_contact_impulse();
    if (local->authoritative || physics_event) {
      const auto assembly = local->world.assembly_motion();
      physics_motion = SolvedLocalMotion{
          candidate.from_local(origins_, assembly.center_of_mass, candidate.origin.origin_id),
          assembly.angular_momentum_kg_m2_per_s,
      };
    }
  }

  // Preserve each same-UT chain and insertion order across craft for ties.
  std::ranges::stable_sort(crossings, {}, [](const PreparedCrossing &crossing) {
    return crossing.destination.epoch;
  });

  TickResult result;
  for (const auto &crossing : crossings) {
    if (physics_motion && crossing.id == local->craft_id) continue;
    auto &craft = *craft_.at(crossing.id).craft;
    const auto &seed = crossing.destination;
    craft.install_orbit_seed(seed);
    result.facts.emplace_back(
        AppliedSOICrossing{crossing.id, seed.epoch, crossing.from, seed.origin_id}
    );
  }
  for (auto &step : steps) {
    auto &craft = *craft_.at(step.id).craft;
    if (local && step.id == local->craft_id) {
      if (!physics_motion) {
        // Plugins already ran. With no applied loads, rails needs only the analytical coast.
        craft.newtonian().coast(rails_start_inertia, dt_sec);
        craft.newtonian().coast(craft.mass_properties().moment_of_inertia_kg_m2, 0);
      }
      continue;
    }
    const auto delta_v = craft.step(step.endpoint);
    if (delta_v != Vec2d{}) {
      result.facts.emplace_back(
          AppliedDeltaV{
              step.id,
              next_ut_sec,
              delta_v,
              step.endpoint.origin_id,
              step.endpoint.state,
              craft.orbit_state().state
          }
      );
    }
  }
  if (local) {
    auto &registered = *craft_.at(local->craft_id).craft;
    const auto &anchor = craft(local->anchor_id);
    const auto anchor_endpoint =
        physics_motion && local->anchor_id == local->craft_id
            ? physics_motion->center_of_mass
            : orbit::OrbitState{next_ut_sec, anchor.state_at(next_ut_sec), anchor.origin_id()};
    const auto committed_frame = local->frame->finish_step(std::move(*frame_step), anchor_endpoint);
    local->world.finish_frame_step(*committed_frame);

    bool stays_authoritative = physics_motion.has_value();
    if (physics_motion) {
      const auto parts = registered.parts();
      const auto command_part = std::ranges::find_if(parts, [](const craft::Part &part) {
        return part.get_plugin<craft::plugin::CommandPlugin>() != nullptr;
      });
      const auto heading_index = command_part == parts.end() ? 0 : command_part - parts.begin();
      const auto heading = local->world.part_state(heading_index);
      auto &newtonian = registered.newtonian();
      newtonian.set_solved_attitude(
          heading.pose.angle_rad - registered.parts()[heading_index].angle_rad,
          heading.angular_velocity_rad_per_s,
          physics_motion->angular_momentum_kg_m2_per_s
      );
      registered.install_orbit_seed(physics_motion->center_of_mass);
      const bool quiet =
          !physics_event && !local->world.has_touching_contacts() &&
          fits_rails_motion(registered, local->world, physics_motion->center_of_mass);
      if (!quiet) {
        local->quiet_since_ut.reset();
      } else if (!local->quiet_since_ut) {
        local->quiet_since_ut = next_ut_sec;
      } else if (
          local->policy == LocalPhysicsPolicy::event_driven &&
          next_ut_sec - *local->quiet_since_ut >= RAILS_QUIET_SEC
      ) {
        newtonian.coast(registered.mass_properties().moment_of_inertia_kg_m2, 0);
        stays_authoritative = false;
        local->quiet_since_ut.reset();
      }
    } else {
      const orbit::OrbitState rails_endpoint{
          next_ut_sec, registered.state_at(next_ut_sec), registered.origin_id()
      };
      if (!fits_rails_motion(registered, local->world, rails_endpoint)) {
        local->world.reseed(registered, origins_, rails_endpoint, local->colliders, local->weld);
      }
    }
    local->authoritative = stays_authoritative;
  }
  publish_tick(next_ut_sec);
  for (const auto id : craft_order_) {
    auto &frame = craft_.at(id).craft->effect_frame_;
    if (!frame) continue;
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
  return result;
}


} // namespace flop::world
