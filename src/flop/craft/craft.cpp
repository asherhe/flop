#include "flop/craft/craft.hpp"

#include <algorithm>
#include <cmath>
#include <ranges>
#include <stdexcept>
#include <utility>

#include "flop/craft/plugins/part_plugin.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/math/utils.hpp"
#include "flop/orbit/propagators/universal.hpp"

namespace flop::craft {
Craft::Craft(
    CraftConfig config,
    const world::UniverseContext &context,
    std::vector<PartTypeConfig> part_types,
    std::uint64_t runtime_id
) : context_(&context), runtime_id_(runtime_id), name_(std::move(config.name)) {
  const auto &origins = context.orbital_origins();
  if (!config.orbit.has_value()) {
    throw std::invalid_argument(
        "Craft '" + name_ + "' has no orbit; a template cannot be placed without a save instance"
    );
  }
  const auto &orbit_config = *config.orbit;
  if (name_.empty() || orbit_config.parent_name.empty() ||
      !is_finite(orbit_config.state.position) || !is_finite(orbit_config.state.velocity) ||
      orbit_config.state.position == Vec2d{} || !std::isfinite(orbit_config.epoch_sec)) {
    throw std::invalid_argument("Invalid craft configuration");
  }
  const auto origin_id = origins.origin_id(orbit_config.parent_name);
  install_orbit_seed({orbit_config.epoch_sec, orbit_config.state, origin_id});

  if (config.parts.empty()) throw std::invalid_argument("Craft requires at least one part");

  for (auto type = part_types.begin(); type != part_types.end(); ++type) {
    if (type->type_id.empty() || type->name.empty() || !positive_finite(type->mass_kg) ||
        std::ranges::find(part_types.begin(), type, type->type_id, &PartTypeConfig::type_id) !=
            type)
      throw std::invalid_argument("Invalid or duplicate part type");
    for (auto node = type->attachment_nodes.begin(); node != type->attachment_nodes.end(); ++node) {
      if (node->name.empty() || !is_finite(node->position_meters) ||
          std::ranges::find(
              type->attachment_nodes.begin(), node, node->name, &AttachmentNodeConfig::name
          ) != node)
        throw std::invalid_argument("Invalid or duplicate attachment node");
    }
  }

  part_inertia_per_mass_m2_.reserve(config.parts.size());
  for (const auto &placement : config.parts) {
    const auto type = std::ranges::find(part_types, placement.type_id, &PartTypeConfig::type_id);
    if (type == part_types.end())
      throw std::invalid_argument("Unknown part type: " + placement.type_id);
    if (std::ranges::find(parts_, placement.id, &Part::id) != parts_.end())
      throw std::invalid_argument("Duplicate craft part ID: " + placement.id);
    if (!is_finite(placement.position_meters) || !std::isfinite(placement.angle_rad))
      throw std::invalid_argument("Invalid part placement");
    if (!config.plugins_resolved && !type->plugins.empty())
      throw std::invalid_argument("Craft plugins must be resolved by the config loader");
    auto plugins = config.plugins_resolved ? placement.plugins : type->plugins;
    Part part;
    part.type_id = placement.type_id;
    part.id = placement.id;
    part.name = placement.name;
    part.position_meters = placement.position_meters;
    part.angle_rad = placement.angle_rad;
    part.dry_mass_kg = type->mass_kg;
    part.crossfeed = type->crossfeed;
    part.attachment_nodes = type->attachment_nodes;
    part.colliders = type->colliders;
    part.aero = type->aero;
    part_inertia_per_mass_m2_.push_back(physics::collider_specific_inertia_m2(part.colliders));
    part.attachments = placement.attachments;
    part.plugins = std::move(plugins);
    parts_.push_back(std::move(part));
  }
  for (const auto &part : parts_) {
    std::vector<std::string_view> occupied_nodes;
    for (const auto &attachment : part.attachments) {
      if (std::ranges::find(occupied_nodes, attachment.node_name) != occupied_nodes.end())
        throw std::invalid_argument("Attachment node is occupied more than once");
      occupied_nodes.push_back(attachment.node_name);
      const auto other = std::ranges::find(parts_, attachment.attach_part_id, &Part::id);
      if (other == parts_.end() || other->id == part.id)
        throw std::invalid_argument("Unknown or self-referencing part attachment");
      if (std::ranges::find(
              part.attachment_nodes, attachment.node_name, &AttachmentNodeConfig::name
          ) == part.attachment_nodes.end() ||
          std::ranges::find(
              other->attachment_nodes, attachment.attach_node_name, &AttachmentNodeConfig::name
          ) == other->attachment_nodes.end())
        throw std::invalid_argument("Unknown attachment node");
      if (std::ranges::find_if(other->attachments, [&](const PartAttachmentConfig &reverse) {
            return reverse.attach_part_id == part.id &&
                   reverse.node_name == attachment.attach_node_name &&
                   reverse.attach_node_name == attachment.node_name;
          }) == other->attachments.end())
        throw std::invalid_argument("Part attachment is not reciprocal");
    }
  }

  // built once parts_ is fully validated: each part builds its own runtime
  // plugin objects from its authored plugin configuration, bound to its index
  for (std::size_t index = 0; index < parts_.size(); ++index) {
    parts_[index].install_plugins(context.resources(), index);
  }

  for (const auto &stage : config.stages) {
    std::vector<PluginId> actions;
    for (const auto &id : stage) {
      const PluginId plugin_id(id);
      const auto owner = std::ranges::find_if(parts_, [&](const Part &part) {
        return part.find_plugin(plugin_id) != nullptr;
      });
      if (owner == parts_.end()) throw std::invalid_argument("Unknown stage plugin: " + id);
      actions.push_back(plugin_id);
    }
    if (!actions.empty()) stages_.push_back(std::move(actions));
  }

  // resource state reads the installed container plugins and the shared
  // resource registry
  resources_ = CraftResources(parts_, context);
  newtonian_ = CraftNewtonian(config.initial_attitude);
  newtonian_.coast(mass_properties().moment_of_inertia_kg_m2, 0);
}

Craft::Craft(const Craft &source, std::uint64_t runtime_id) :
    context_(source.context_), runtime_id_(runtime_id), name_(source.name_),
    seed_revision_(source.seed_revision_),
    forecast_{{}, source.forecast_.forecast_revision + 1, {}},
    velocity_reference_(source.velocity_reference_),
    altitude_reference_(source.altitude_reference_), control_(source.control_) {}

std::vector<physics::PartColliders> Craft::part_colliders() const {
  std::vector<physics::PartColliders> result;
  result.reserve(parts_.size());
  for (const auto &part : parts_) {
    if (part.colliders.polygons.empty())
      throw std::invalid_argument("Missing colliders for part type " + part.type_id);
    result.push_back(part.colliders);
  }
  return result;
}

const Part &Craft::part(std::string_view id) const {
  const auto found = std::ranges::find(parts_, id, &Part::id);
  if (found == parts_.end()) throw std::invalid_argument("Unknown craft part: " + std::string(id));
  return *found;
}

Part &Craft::part(std::string_view id) {
  const auto found = std::ranges::find(parts_, id, &Part::id);
  if (found == parts_.end()) throw std::invalid_argument("Unknown craft part: " + std::string(id));
  return *found;
}

const Part *Craft::find_part(const PartId &part_id) const {
  const auto found =
      std::ranges::find_if(parts_, [&](const Part &part) { return part.part_id() == part_id; });
  return found == parts_.end() ? nullptr : &*found;
}

Part *Craft::find_part(const PartId &part_id) {
  const auto found =
      std::ranges::find_if(parts_, [&](const Part &part) { return part.part_id() == part_id; });
  return found == parts_.end() ? nullptr : &*found;
}

const plugin::CommandPlugin *Craft::find_auto_steer_command() const {
  for (const auto &part : parts_) {
    for (const auto &installed : part.installed_plugins()) {
      const auto *command = dynamic_cast<const plugin::CommandPlugin *>(installed.get());
      if (command && command->enabled() && command->config().auto_steerable) return command;
    }
  }
  return nullptr;
}

plugin::CommandPlugin *Craft::find_auto_steer_command() {
  return const_cast<plugin::CommandPlugin *>(std::as_const(*this).find_auto_steer_command());
}

bool Craft::has_command_plugin() const {
  for (const auto &part : parts_)
    for (const auto &installed : part.installed_plugins())
      if (dynamic_cast<const plugin::CommandPlugin *>(installed.get())) return true;
  return false;
}

ActuationCapability Craft::actuation_capability() const {
  ActuationCapability capability;
  for (const auto &part : parts_) {
    for (const auto &plugin : part.installed_plugins()) {
      if (!plugin->enabled()) continue;
      const auto available = plugin->available_actuation(*this);
      capability.can_actuate_throttle |= available.can_actuate_throttle;
      capability.can_actuate_steering |= available.can_actuate_steering;
      if (capability.can_actuate_throttle && capability.can_actuate_steering) return capability;
    }
  }
  return capability;
}

ActuationCapacity actuation_capacity(const CraftContext &ctx) {
  ActuationCapacity total;
  for (const auto &part : ctx.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      if (!plugin->enabled()) continue;
      const auto capacity = plugin->actuation_capacity(ctx);
      total.steering_torque_newton_meters += capacity.steering_torque_newton_meters;
      total.thrust_newtons += capacity.thrust_newtons;
    }
  }
  return total;
}

BurnEstimate burn_estimate(const CraftContext &ctx) {
  BurnEstimate total;
  for (const auto &part : ctx.parts()) {
    for (const auto &plugin : part.installed_plugins()) {
      if (!plugin->enabled()) continue;
      const auto estimate = plugin->burn_estimate(ctx);
      total.thrust_newtons += estimate.thrust_newtons;
      total.mass_flow_kg_per_s += estimate.mass_flow_kg_per_s;
    }
  }
  return total;
}

const orbit::UniversalPropagator &Craft::propagator() const {
  if (!propagator_.has_value()) {
    const double mu =
        context_->orbital_origins().origin(orbit_state_.origin_id).gravitational_parameter;
    propagator_.emplace(mu, orbit_state_);
  }
  return *propagator_;
}

std::vector<world::CoordState> Craft::sample_parts(
    const orbit::OrbitState &center_of_mass, const world::CoordFrameSnapshot &frame
) const {
  return sample_parts(center_of_mass, frame, mass_properties());
}

std::vector<world::CoordState> Craft::sample_parts(
    const orbit::OrbitState &center_of_mass,
    const world::CoordFrameSnapshot &frame,
    const MassProperties &mass
) const {
  const double inertia = mass.moment_of_inertia_kg_m2;
  const double spin = inertia > 0.0 ? newtonian_.angular_momentum_kg_m2_per_s() / inertia : 0.0;
  const world::CoordFrameSnapshot craft_frame{center_of_mass, newtonian_.angle_rad(), spin};
  const auto transform =
      world::CoordTransform::between(context_->orbital_origins(), craft_frame, frame);

  std::vector<world::CoordState> states;
  states.reserve(parts_.size());
  for (const auto &part : parts_) {
    states.push_back(transform.transform_state(
        {{part.position_meters - mass.center_of_mass_meters, part.angle_rad}, {}}
    ));
  }
  return states;
}

orbit::StateVectors Craft::state_at(double ut_sec) const {
  if (native_orbit_sample_ && native_orbit_sample_->ut_sec == ut_sec &&
      native_orbit_sample_->seed_revision == seed_revision_) {
    return native_orbit_sample_->state;
  }
  const auto radius = orbit_state_.state.position.length();
  if (ut_sec == orbit_state_.epoch && radius > 0 && std::isfinite(radius) &&
      is_finite(orbit_state_.state.velocity))
    return orbit_state_.state;
  const auto state = propagator().state_at(ut_sec);
  native_orbit_sample_ = NativeOrbitSample{ut_sec, seed_revision_, state};
  return state;
}

void Craft::install_orbit_seed(const orbit::OrbitState &seed) noexcept {
  if (seed == orbit_state_) {
    return;
  }
  orbit_state_ = seed;
  ++seed_revision_;
  propagator_.reset();
  native_orbit_sample_.reset();
  if (forecast_.source_seed_revision) {
    forecast_.segments = {{}, 0, false};
    forecast_.source_seed_revision.reset();
    ++forecast_.forecast_revision;
  }
}

Vec2d Craft::step(double endpoint_ut, double dt_sec) {
  return step({
      endpoint_ut,
      dt_sec,
      origin_id(),
      state_at(endpoint_ut),
      false,
      orbit::orbital_orientation(orbit_state_.state),
  });
}

void Craft::set_velocity_reference(VelocityReference reference) noexcept {
  if (velocity_reference_ == reference) return;
  velocity_reference_ = reference;
  for (auto &part : parts_)
    for (const auto &installed : part.installed_plugins())
      if (auto *command = dynamic_cast<plugin::CommandPlugin *>(installed.get());
          command && command->auto_steer_mode() != AutoSteerMode::manual &&
          command->auto_steer_mode() != AutoSteerMode::maneuver)
        command->suspend_steering();
}

orbit::StateVectors Craft::reference_state(
    orbit::OriginId origin_id, orbit::StateVectors state
) const noexcept {
  if (velocity_reference_ == VelocityReference::surface)
    state.velocity -=
        context_->body_rotation_rate_rad_per_s(origin_id) * state.position.perpendicular();
  return state;
}

plugin::StepState Craft::steering_step(const plugin::StepState &step) const noexcept {
  auto result = step;
  if (velocity_reference_ == VelocityReference::surface)
    result.steering_reference = reference_state(step.origin_id, step.state);
  else result.steering_reference.reset();
  return result;
}

void Craft::tick_part_plugins(const plugin::StepState &step) {
  newtonian_.discard_prepared_part_loads();
  newtonian_.prepared_load_begin_ = newtonian_.accumulated_loads_.size();
  newtonian_.prepared_load_end_ = newtonian_.prepared_load_begin_;
  for (auto &part : parts_) {
    for (const auto &plugin : part.installed_plugins())
      plugin->reset_step();
  }

  control_.reset_steering();

  // control-phase plugins (the command pod) write steering before actuation-phase
  // plugins read it, regardless of the order parts were installed in
  const auto steering = steering_step(step);
  for (auto &part : parts_) {
    part.step_phase(*this, steering, plugin::TickPhase::control);
  }
  for (auto &part : parts_) {
    part.step_phase(*this, step, plugin::TickPhase::actuation);
  }
  newtonian_.prepared_load_end_ = newtonian_.accumulated_loads_.size();
}

void Craft::settle_prepared(double committed_dt_sec) {
  for (auto &part : parts_)
    for (const auto &plugin : part.installed_plugins())
      plugin->settle_prepared(*this, committed_dt_sec);
}

Vec2d Craft::step(const plugin::StepState &step) {
  coast_rails_motion(step.dt_sec);
  tick_part_plugins(step);
  settle_prepared(step.dt_sec);
  return commit_rails_motion(step);
}

void Craft::coast_rails_motion(double dt_sec) {
  newtonian_.coast(mass_properties().moment_of_inertia_kg_m2, dt_sec);
}

Vec2d Craft::commit_rails_motion(const plugin::StepState &step, bool retain_loads) {
  auto state = step.state;
  const Vec2d delta_v = newtonian_.apply_impulse(
      parts_, mass_properties(), state.velocity, step.dt_sec, retain_loads
  );
  if (delta_v != Vec2d{}) {
    install_orbit_seed({step.ut_sec, state, step.origin_id});
  }
  return delta_v;
}

void Craft::publish_forecast(orbit::OrbitPatchSegments segments) {
  forecast_ = {std::move(segments), forecast_.forecast_revision + 1, seed_revision_};
}

const orbit::OrbitForecast &Craft::predict_patches(
    double begin_ut_sec, double end_ut_sec, std::size_t step_limit
) {
  if (!std::isfinite(begin_ut_sec) || !std::isfinite(end_ut_sec) || end_ut_sec < begin_ut_sec) {
    throw std::invalid_argument("Invalid craft forecast interval");
  }
  const auto &origins = context_->orbital_origins();
  auto &cached = forecast_.segments;
  if (forecast_.source_seed_revision == seed_revision_ && !cached.patches.empty() &&
      cached.patches.front().begin_ut <= begin_ut_sec) {
    if (orbit::extend_patches(origins, cached, end_ut_sec, step_limit)) {
      ++forecast_.forecast_revision;
    }
    return forecast_;
  }

  auto segments = orbit::build_patches(origins, orbit_state_, begin_ut_sec, end_ut_sec, step_limit);
  if (forecast_.source_seed_revision != seed_revision_ || forecast_.segments != segments) {
    publish_forecast(std::move(segments));
  }
  return forecast_;
}

} // namespace flop::craft
