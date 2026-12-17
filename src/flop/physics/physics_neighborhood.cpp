#include "flop/physics/physics_neighborhood.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <box2d/box2d.h>
#include <box2d/math_functions.h>
#include <cassert>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string_view>

#include "flop/craft/craft.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/contact_refinement.hpp"

namespace flop::physics {
namespace {

float solver_scalar(double value) {
  if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) {
    throw std::invalid_argument("Value outside Box2D's numeric range");
  }
  return static_cast<float>(value);
}

b2Vec2 solver_vector(Vec2d value) {
  return {solver_scalar(value.x), solver_scalar(value.y)};
}

b2Rot solver_rotation(double angle_rad) {
  // match the angle used to place the parts before narrowing to solver precision
  return {solver_scalar(std::cos(angle_rad)), solver_scalar(std::sin(angle_rad))};
}

float checked_step_duration(double dt_sec, int substeps) {
  const float solver_dt_sec = solver_scalar(dt_sec);
  if (solver_dt_sec <= 0 || substeps <= 0) {
    throw std::invalid_argument("A physics step needs a positive duration and substep count");
  }
  return solver_dt_sec;
}

Vec2d from_solver(b2Vec2 value) {
  return {value.x, value.y};
}

b2Polygon make_polygon(std::span<const Vec2d> vertices) {
  if (vertices.size() < 3 || vertices.size() > B2_MAX_POLYGON_VERTICES) {
    throw std::invalid_argument("Invalid part collider vertex count");
  }

  std::array<b2Vec2, B2_MAX_POLYGON_VERTICES> points;
  std::ranges::transform(vertices, points.begin(), solver_vector);
  const auto hull = b2ComputeHull(points.data(), static_cast<int>(vertices.size()));
  if (hull.count == 0) {
    throw std::invalid_argument("Degenerate part collider");
  }
  if (static_cast<std::size_t>(hull.count) != vertices.size())
    throw std::invalid_argument("Collider vertices must form a strictly convex polygon");
  return b2MakePolygon(&hull, 0.0f);
}

double inertia_per_mass_m2(std::span<const b2Polygon> polygons) {
  double shape_mass_kg{};
  double inertia_at_origin_kg_m2{};
  for (const auto &polygon : polygons) {
    const auto shape_mass = b2ComputePolygonMass(&polygon, 1.0f);
    shape_mass_kg += shape_mass.mass;
    inertia_at_origin_kg_m2 +=
        shape_mass.rotationalInertia +
        static_cast<double>(shape_mass.mass) * b2LengthSquared(shape_mass.center);
  }
  if (!positive_finite(shape_mass_kg)) throw std::invalid_argument("Invalid part collider mass");
  const double inertia = inertia_at_origin_kg_m2 / shape_mass_kg;
  if (!positive_finite(inertia)) throw std::invalid_argument("Invalid part collider inertia");
  return inertia;
}

b2MassData part_mass_data(float mass_kg, double inertia_per_mass_m2) {
  const float inertia = solver_scalar(mass_kg * inertia_per_mass_m2);
  if (!positive_finite(mass_kg) || !positive_finite(inertia)) {
    throw std::invalid_argument("A dynamic part needs positive mass and inertia");
  }
  return {mass_kg, {}, inertia};
}

b2BodyId create_body(
    b2WorldId world,
    const world::CoordState &state,
    std::span<const b2Polygon> polygons,
    const b2MassData &mass
) {
  auto body_def = b2DefaultBodyDef();
  body_def.type = b2_dynamicBody;
  body_def.position = b2ToPos(solver_vector(state.pose.position_meters));
  body_def.rotation = solver_rotation(state.pose.angle_rad);
  body_def.linearVelocity = solver_vector(state.velocity_m_per_s);
  body_def.angularVelocity = solver_scalar(state.angular_velocity_rad_per_s);
  const auto body = b2CreateBody(world, &body_def);
  if (!b2Body_IsValid(body)) {
    throw std::runtime_error("Could not create a Box2D part body");
  }

  auto shape_def = b2DefaultShapeDef();
  shape_def.updateBodyMass = false;

  for (const auto &polygon : polygons) {
    if (!b2Shape_IsValid(b2CreatePolygonShape(body, &shape_def, &polygon))) {
      b2DestroyBody(body);
      throw std::runtime_error("Could not create a Box2D part collider");
    }
  }

  b2Body_SetMassData(body, mass);
  return body;
}

Vec2d node_position(const craft::Part &part, std::string_view name) {
  const auto node =
      std::ranges::find(part.attachment_nodes, name, &craft::AttachmentNodeConfig::name);
  if (node == part.attachment_nodes.end()) {
    throw std::invalid_argument("Unknown part attachment node");
  }
  return node->position_meters;
}

// destroying a body also destroys its shapes and attached joints
struct CraftAssembly {
  CraftAssembly() = default;
  CraftAssembly(const CraftAssembly &) = delete;
  CraftAssembly &operator=(const CraftAssembly &) = delete;
  ~CraftAssembly() {
    for (auto body : bodies)
      b2DestroyBody(body);
  }

  std::vector<b2BodyId> bodies;
  std::vector<craft::PartId> part_ids;
  std::vector<std::vector<ContactShape>> contact_shapes;
  std::vector<double> part_inertia_per_mass_m2;
  std::vector<b2JointId> welds;
  WeldSettings weld;

  [[nodiscard]] world::CoordState part_state(std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] AssemblyMotion motion() const;
  [[nodiscard]] bool has_touching_contacts() const;
  [[nodiscard]] bool had_contact_impulse() const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;
};

std::vector<std::vector<b2Polygon>> prepare_colliders(std::span<const PartColliders> colliders) {
  std::vector<std::vector<b2Polygon>> part_polygons;
  part_polygons.reserve(colliders.size());
  for (const auto &collider : colliders) {
    auto &polygons = part_polygons.emplace_back();
    polygons.reserve(collider.polygons.size());
    for (const auto &vertices : collider.polygons)
      polygons.push_back(make_polygon(vertices));
  }
  return part_polygons;
}

std::unique_ptr<CraftAssembly> make_assembly(
    b2WorldId world_id,
    const craft::Craft &craft,
    std::span<const world::CoordState> states,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  auto assembly = std::make_unique<CraftAssembly>();
  assembly->weld = weld;
  const auto parts = craft.parts();
  assert(states.size() == parts.size());
  const auto part_polygons = prepare_colliders(colliders);
  const auto inertias = craft.part_specific_inertias_m2();
  assembly->part_inertia_per_mass_m2.assign(inertias.begin(), inertias.end());
  assembly->bodies.reserve(parts.size());
  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto body_mass = part_mass_data(
        solver_scalar(craft.resources().part_mass_kg(parts[index])),
        assembly->part_inertia_per_mass_m2[index]
    );
    assembly->bodies.push_back(
        create_body(world_id, states[index], part_polygons[index], body_mass)
    );
    assembly->part_ids.push_back(parts[index].part_id());
    auto &shapes = assembly->contact_shapes.emplace_back();
    for (const auto &polygon : part_polygons[index]) {
      float radius = 0;
      for (int vertex = 0; vertex < polygon.count; ++vertex)
        radius = std::max(radius, b2Length(b2Sub(polygon.vertices[vertex], body_mass.center)));
      shapes.push_back({
          polygon, b2MakeProxy(polygon.vertices, polygon.count, polygon.radius), radius + polygon.radius
      });
    }
  }

  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto &part = parts[index];
    for (const auto &attachment : part.attachments) {
      const auto other = std::ranges::find(parts, attachment.attach_part_id, &craft::Part::id);
      if (other == parts.end()) {
        throw std::invalid_argument("Unknown part attachment target");
      }
      const auto other_index = static_cast<std::size_t>(other - parts.begin());
      if (index >= other_index) continue; // each authored attachment is reciprocal

      auto definition = b2DefaultWeldJointDef();
      definition.base.bodyIdA = assembly->bodies[index];
      definition.base.bodyIdB = assembly->bodies[other_index];
      definition.base.localFrameA = {
          solver_vector(node_position(part, attachment.node_name)), b2Rot_identity
      };
      definition.base.localFrameB = {
          solver_vector(node_position(*other, attachment.attach_node_name)),
          solver_rotation(part.angle_rad - other->angle_rad),
      };
      definition.base.collideConnected = false;
      definition.linearHertz = weld.linear_frequency_hz;
      definition.angularHertz = weld.angular_frequency_hz;
      definition.linearDampingRatio = weld.linear_damping_ratio;
      definition.angularDampingRatio = weld.angular_damping_ratio;

      const auto id = b2CreateWeldJoint(world_id, &definition);
      if (!b2Joint_IsValid(id)) {
        throw std::runtime_error("Could not create a Box2D weld");
      }
      assembly->welds.push_back(id);
    }
  }
  return assembly;
}

std::unique_ptr<CraftAssembly> make_rails_assembly(
    b2WorldId world,
    const craft::Craft &craft,
    const orbit::OrbitState &center,
    const world::CoordFrameSnapshot &frame,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (center.epoch != frame.origin.epoch) {
    throw std::invalid_argument("Assembly and physics frame must have the same epoch");
  }
  validate_assembly_setup(craft, colliders, weld);
  return make_assembly(world, craft, craft.sample_parts(center, frame), colliders, weld);
}

world::CoordState CraftAssembly::part_state(std::size_t part_index) const {
  const auto body = bodies.at(part_index);
  const auto rotation = b2Body_GetRotation(body);
  return {
      {from_solver(b2ToVec2(b2Body_GetPosition(body))), std::atan2(rotation.s, rotation.c)},
      from_solver(b2Body_GetLocalPointVelocity(body, {})),
      b2Body_GetAngularVelocity(body),
  };
}

std::vector<world::CoordState> CraftAssembly::part_states() const {
  std::vector<world::CoordState> states;
  states.reserve(bodies.size());
  for (std::size_t index = 0; index < bodies.size(); ++index) {
    states.push_back(part_state(index));
  }
  return states;
}

AssemblyMotion CraftAssembly::motion() const {
  double total_mass_kg{};
  Vec2d weighted_position;
  Vec2d momentum;
  double angular_momentum{};
  for (const auto body : bodies) {
    const double mass_kg = b2Body_GetMass(body);
    const auto position = from_solver(b2ToVec2(b2Body_GetWorldCenter(body)));
    const auto body_momentum = mass_kg * from_solver(b2Body_GetLinearVelocity(body));
    total_mass_kg += mass_kg;
    weighted_position += mass_kg * position;
    momentum += body_momentum;
    angular_momentum +=
        position.cross(body_momentum) +
        static_cast<double>(b2Body_GetRotationalInertia(body)) * b2Body_GetAngularVelocity(body);
  }
  const auto center = weighted_position / total_mass_kg;
  return {{center, momentum / total_mass_kg}, angular_momentum - center.cross(momentum)};
}

bool CraftAssembly::has_touching_contacts() const {
  return std::ranges::any_of(bodies, [](b2BodyId body) {
    b2ContactData contact;
    return b2Body_GetContactData(body, &contact, 1) > 0;
  });
}

bool CraftAssembly::had_contact_impulse() const {
  std::vector<b2ContactData> contacts;
  for (const auto body : bodies) {
    const int capacity = b2Body_GetContactCapacity(body);
    if (capacity == 0) continue;
    contacts.resize(capacity);
    const int count = b2Body_GetContactData(body, contacts.data(), capacity);
    for (const auto &contact : std::span(contacts).first(count)) {
      for (int index = 0; index < contact.manifold.pointCount; ++index) {
        if (contact.manifold.points[index].totalNormalImpulse > 0) return true;
      }
    }
  }
  return false;
}

std::vector<WeldSeparation> CraftAssembly::weld_separations() const {
  std::vector<WeldSeparation> result;
  result.reserve(welds.size());
  for (const auto joint : welds) {
    // measure the actual joint frames, including stretch permitted by the soft weld
    const auto body_a = b2Joint_GetBodyA(joint);
    const auto body_b = b2Joint_GetBodyB(joint);
    const auto local_a = b2Joint_GetLocalFrameA(joint);
    const auto local_b = b2Joint_GetLocalFrameB(joint);
    const auto point_a = b2Body_GetWorldPoint(body_a, local_a.p);
    const auto point_b = b2Body_GetWorldPoint(body_b, local_b.p);
    const auto rotation_a = b2MulRot(b2Body_GetRotation(body_a), local_a.q);
    const auto rotation_b = b2MulRot(b2Body_GetRotation(body_b), local_b.q);
    result.push_back({
        b2Length(b2SubPos(point_b, point_a)),
        std::abs(b2RelativeAngle(rotation_a, rotation_b)),
    });
  }
  return result;
}

// convert the entire batch before changing any mass or accumulating any force
struct SolverInputs {
  struct BodyUpdate {
    b2BodyId body;
    b2MassData mass;
    b2Vec2 gravity_force_newtons;
    Vec2d force_newtons;
    double torque_newton_meters{};
    b2Vec2 acceleration{};
    float angular_acceleration{};
  };
  struct SolverLoad {
    b2BodyId body;
    b2Vec2 force_newtons;
    b2Pos point_meters;
    float torque_newton_meters;
    float moment_newton_meters;
  };
  std::vector<BodyUpdate> bodies;
  std::vector<SolverLoad> loads;

  void append(const CraftAssembly &assembly, const AssemblyStep &input) {
    const auto count = assembly.bodies.size();
    if (input.part_masses_kg.size() != count || input.accelerations_m_per_s2.size() != count) {
      throw std::invalid_argument("Each part needs a mass and an acceleration");
    }
    const auto first_body = bodies.size();
    for (std::size_t i = 0; i < count; ++i) {
      const auto mass = part_mass_data(
          solver_scalar(input.part_masses_kg[i]), assembly.part_inertia_per_mass_m2[i]
      );
      bodies.push_back(
          {assembly.bodies[i], mass, solver_vector(mass.mass * input.accelerations_m_per_s2[i]), {}}
      );
    }
    for (const auto &load : input.loads) {
      const auto body = assembly.bodies.at(load.part_index);
      const auto force = b2Body_GetWorldVector(body, solver_vector(load.force_in_part_newtons));
      const auto point = b2Body_GetWorldPoint(body, solver_vector(load.point_in_part_meters));
      auto &update = bodies[first_body + load.part_index];
      const float torque = solver_scalar(load.torque_newton_meters);
      const float moment = solver_scalar(b2Cross(b2SubPos(point, b2Body_GetWorldCenter(body)), force));
      (void)solver_vector(from_solver(b2ToVec2(point)));
      update.force_newtons += from_solver(force);
      update.torque_newton_meters += moment;
      (void)solver_scalar(update.torque_newton_meters);
      update.torque_newton_meters += torque;
      (void)solver_scalar(update.torque_newton_meters);
      (void)solver_vector(update.force_newtons);
      loads.push_back({body, force, point, torque, moment});
    }
    for (std::size_t i = first_body; i < bodies.size(); ++i) {
      auto &update = bodies[i];
      const auto force = update.force_newtons + from_solver(update.gravity_force_newtons);
      (void)solver_vector(force);
      update.acceleration = solver_vector(force / update.mass.mass);
      update.angular_acceleration =
          solver_scalar(update.torque_newton_meters / update.mass.rotationalInertia);
    }
  }

  void apply(bool first_step = true) const {
    for (const auto &update : bodies) {
      if (update.mass.mass != b2Body_GetMass(update.body)) {
        b2Body_SetMassData(update.body, update.mass);
      }
    }
    for (const auto &load : loads) {
      if (load.force_newtons.x != 0 || load.force_newtons.y != 0) {
        if (first_step) {
          b2Body_ApplyForce(load.body, load.force_newtons, load.point_meters, true);
        } else {
          // Box2D clears forces after each world step. Reapply the original
          // force and moment about the COM in the prepared solver axes.
          b2Body_ApplyForceToCenter(load.body, load.force_newtons, true);
          b2Body_ApplyTorque(load.body, load.moment_newton_meters, true);
        }
      }
      if (load.torque_newton_meters != 0) {
        b2Body_ApplyTorque(load.body, load.torque_newton_meters, true);
      }
    }
    for (const auto &update : bodies) {
      b2Body_ApplyForceToCenter(update.body, update.gravity_force_newtons, true);
    }
  }
};

} // namespace

void validate_assembly_setup(
    const craft::Craft &craft, std::span<const PartColliders> colliders, const WeldSettings &weld
) {
  const auto parts = craft.parts();
  if (parts.empty() || parts.size() != colliders.size()) {
    throw std::invalid_argument("Collider definitions must match the installed parts");
  }
  const std::array tuning{
      weld.linear_frequency_hz,
      weld.angular_frequency_hz,
      weld.linear_damping_ratio,
      weld.angular_damping_ratio,
  };
  if (std::ranges::any_of(tuning, [](float value) { return !std::isfinite(value) || value < 0; })) {
    throw std::invalid_argument("Weld frequency and damping must be nonnegative and finite");
  }
  if (!std::ranges::equal(colliders, parts, [](const auto &geometry, const auto &part) {
        return !geometry.polygons.empty() && geometry.polygons == part.colliders.polygons;
      }))
    throw std::invalid_argument("Physics requires the installed part colliders");
}

void validate_collider_polygon(std::span<const Vec2d> vertices) {
  (void)make_polygon(vertices);
}

double collider_specific_inertia_m2(const PartColliders &colliders) {
  if (colliders.polygons.empty()) return 0;
  std::vector<b2Polygon> polygons;
  polygons.reserve(colliders.polygons.size());
  for (const auto &vertices : colliders.polygons)
    polygons.push_back(make_polygon(vertices));
  return inertia_per_mass_m2(polygons);
}

world::CoordFrameSnapshot coasting_frame(
    const orbit::OriginHierarchy &origins, const orbit::OrbitState &reference
) {
  auto root = reference.origin_id;
  while (const auto parent = origins.origin(root).parent) {
    root = *parent;
  }

  // keep the native reference state separate from the large offset of its primary
  return {
      .origin = {reference.epoch, origins.offset(reference.origin_id, root, reference.epoch), root},
      .origin_offset_meters = reference.state.position,
      .origin_offset_velocity_m_per_s = reference.state.velocity,
  };
}

namespace {
std::atomic<int> neighborhood_worlds{};
} // namespace

struct PhysicsNeighborhood::Solver {
  Solver() {
    constexpr float MAXIMUM_LINEAR_SPEED_M_PER_S = 2000.0f;
    auto definition = b2DefaultWorldDef();
    definition.maximumLinearSpeed = MAXIMUM_LINEAR_SPEED_M_PER_S;
    definition.gravity = {};
    definition.enableSleep = false;
    definition.workerCount = 0;
    world = b2CreateWorld(&definition);
    if (!b2World_IsValid(world)) {
      throw std::runtime_error("Box2D world capacity exhausted");
    }
    ++neighborhood_worlds;
  }

  ~Solver() {
    assemblies.clear();
    b2DestroyWorld(world);
    --neighborhood_worlds;
  }

  b2WorldId world;
  std::map<world::CraftId, std::unique_ptr<CraftAssembly>> assemblies;
  ContactRefinement refinement;
  std::vector<NeighborhoodContactSample> contact_samples;
  std::set<world::CraftId> impacted_craft;
  int world_steps{};
  world::ContactRefinementStats contact_stats;

  void advance(double begin_ut, double duration, int substeps, const SolverInputs *inputs);

  const CraftAssembly &assembly(world::CraftId id) const { return *assemblies.at(id); }
};

void PhysicsNeighborhood::Solver::advance(
    double begin_ut, double duration, int substeps, const SolverInputs *inputs
) {
  world_steps = 0;
  contact_stats = {};
  contact_samples.clear();
  impacted_craft.clear();
  if (assemblies.size() < 2) {
    refinement = {};
    b2World_Step(world, static_cast<float>(duration), substeps);
    world_steps = 1;
    return;
  }

  std::vector<ContactBody> bodies;
  for (const auto &[craft, assembly] : assemblies) {
    for (std::size_t part = 0; part < assembly->bodies.size(); ++part) {
      const auto *input = inputs ? &inputs->bodies[bodies.size()] : nullptr;
      bodies.push_back({
          assembly->bodies[part], {craft, assembly->part_ids[part]},
          assembly->contact_shapes[part], input ? input->acceleration : b2Vec2_zero,
          input ? input->angular_acceleration : 0
      });
    }
  }
  refinement.begin(bodies);
  double elapsed = 0;
  while (elapsed < duration) {
    const double remaining = duration - elapsed;
    const double step = refinement.plan(
        bodies, remaining, substeps, ContactRefinement::MAX_WORLD_STEPS - world_steps, contact_stats
    );
    if (inputs && world_steps > 0) inputs->apply(false);
    b2World_Step(world, static_cast<float>(step), substeps);
    ++world_steps;
    const double start_ut = begin_ut + elapsed;
    elapsed = step == remaining ? duration : elapsed + step;
    auto sample = refinement.observe(bodies, start_ut, begin_ut + elapsed, step);
    for (const auto &impulse : sample.impulses) {
      impacted_craft.insert(impulse.first.craft);
      impacted_craft.insert(impulse.second.craft);
    }
    if (!sample.nearby.empty() || !sample.impulses.empty())
      contact_samples.push_back(std::move(sample));
  }
}

PhysicsNeighborhood::PhysicsNeighborhood(
    const orbit::OriginHierarchy &origins, const world::CoordFrameSnapshot &frame
) : frame_(frame), solver_(std::make_unique<Solver>()) {
  (void)origins.origin(frame_.origin.origin_id);
  if (frame_.orientation_rad != 0 || frame_.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("A local physics world needs parallel nonrotating axes");
  }
}

PhysicsNeighborhood::~PhysicsNeighborhood() = default;

bool PhysicsNeighborhood::at_world_capacity() noexcept {
  return neighborhood_worlds >= B2_MAX_WORLDS;
}

void PhysicsNeighborhood::add_craft(
    const craft::Craft &craft,
    const orbit::OrbitState &center_of_mass,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  const auto id = static_cast<world::CraftId>(craft.runtime_id());
  if (id == world::CraftId::invalid || contains(id)) {
    throw std::invalid_argument("Local physics requires a distinct assigned craft ID");
  }
  solver_->assemblies.emplace(
      id, make_rails_assembly(solver_->world, craft, center_of_mass, frame_, colliders, weld)
  );
}

AssemblySnapshot PhysicsNeighborhood::export_assembly(world::CraftId id) const {
  assert(!awaiting_frame_finish_);
  const auto &assembly = solver_->assembly(id);
  return {id, frame_, assembly.part_states(), assembly.weld};
}

void PhysicsNeighborhood::import_assembly(
    const craft::Craft &craft,
    const AssemblySnapshot &assembly,
    const world::CoordTransform &into_this_frame,
    std::span<const PartColliders> geometry
) {
  assert(!awaiting_frame_finish_);
  assert(assembly.craft == static_cast<world::CraftId>(craft.runtime_id()));
  assert(assembly.frame.origin.epoch == frame_.origin.epoch);
  auto states = assembly.parts;
  for (auto &part : states)
    part = into_this_frame.transform_state(part);

  // Installed parts supply the same colliders, attachment frames and specific inertias.
  // The replacement uses current resource masses and the original weld rest frames.
  const auto installed = geometry.empty() ? craft.part_colliders() : std::vector<PartColliders>{};
  if (geometry.empty()) geometry = installed;
  solver_->assemblies.insert_or_assign(
      assembly.craft, make_assembly(solver_->world, craft, states, geometry, assembly.weld)
  );
}

const ContactTiming &PhysicsNeighborhood::contact_timing() const {
  return solver_->refinement.timing();
}

void PhysicsNeighborhood::inherit_contact_timing(ContactTiming timing) {
  std::erase_if(timing.pairs, [&](const auto &pair) {
    return !contains(pair.first) || !contains(pair.second);
  });
  std::erase_if(timing.loaded_pairs, [&](const auto &pair) {
    return !timing.pairs.contains(pair);
  });
  solver_->refinement.inherit(std::move(timing));
}

void PhysicsNeighborhood::remove_craft(world::CraftId id) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  if (!solver_->assemblies.erase(id)) throw std::out_of_range("Unknown physics assembly");
  solver_->refinement.remove(id);
}

bool PhysicsNeighborhood::contains(world::CraftId id) const noexcept {
  return solver_->assemblies.contains(id);
}

world::CoordState PhysicsNeighborhood::part_state(world::CraftId id, std::size_t part_index) const {
  return solver_->assembly(id).part_state(part_index);
}

std::vector<world::CoordState> PhysicsNeighborhood::part_states(world::CraftId id) const {
  return solver_->assembly(id).part_states();
}

AssemblyMotion PhysicsNeighborhood::assembly_motion(world::CraftId id) const {
  return solver_->assembly(id).motion();
}

bool PhysicsNeighborhood::has_touching_contacts(world::CraftId id) const {
  return solver_->assembly(id).has_touching_contacts();
}

bool PhysicsNeighborhood::has_touching_contacts(world::CraftId a, world::CraftId b) const {
  const auto &other = solver_->assembly(b).bodies;
  for (const auto body : solver_->assembly(a).bodies) {
    const int capacity = b2Body_GetContactCapacity(body);
    if (capacity == 0) continue;
    std::vector<b2ContactData> contacts(capacity);
    const auto count = b2Body_GetContactData(body, contacts.data(), capacity);
    for (int i = 0; i < count; ++i) {
      const auto &contact = contacts[i];
      const auto first = b2Shape_GetBody(contact.shapeIdA);
      const auto second = b2Shape_GetBody(contact.shapeIdB);
      if (std::ranges::any_of(other, [&](b2BodyId id) {
            return id.index1 == first.index1 || id.index1 == second.index1;
          }))
        return true;
    }
  }
  return false;
}

bool PhysicsNeighborhood::had_contact_impulse(world::CraftId id) const {
  const auto &assembly = solver_->assembly(id);
  return solver_->impacted_craft.contains(id) || assembly.had_contact_impulse();
}

std::vector<NeighborhoodContactSample> PhysicsNeighborhood::take_contact_samples() {
  return std::exchange(solver_->contact_samples, {});
}

int PhysicsNeighborhood::last_world_steps() const noexcept {
  return solver_->world_steps;
}

world::ContactRefinementStats PhysicsNeighborhood::contact_refinement_stats() const noexcept {
  return solver_->contact_stats;
}

double PhysicsNeighborhood::part_mass_kg(world::CraftId id, std::size_t part_index) const {
  return b2Body_GetMass(solver_->assembly(id).bodies.at(part_index));
}

double PhysicsNeighborhood::part_inertia_kg_m2(world::CraftId id, std::size_t part_index) const {
  return b2Body_GetRotationalInertia(solver_->assembly(id).bodies.at(part_index));
}

std::vector<WeldSeparation> PhysicsNeighborhood::weld_separations(world::CraftId id) const {
  return solver_->assembly(id).weld_separations();
}

std::vector<Vec2d> PhysicsNeighborhood::weld_constraint_forces(world::CraftId id) const {
  const auto &welds = solver_->assembly(id).welds;
  std::vector<Vec2d> forces;
  forces.reserve(welds.size());
  for (const auto joint : welds)
    forces.push_back(from_solver(b2Joint_GetConstraintForce(joint)));
  return forces;
}

void PhysicsNeighborhood::apply_impulse_at_part_center(
    world::CraftId id, std::size_t part_index, Vec2d impulse_newton_sec
) {
  b2Body_ApplyLinearImpulseToCenter(
      solver_->assembly(id).bodies.at(part_index), solver_vector(impulse_newton_sec), true
  );
}

void PhysicsNeighborhood::step(double dt_sec, int substeps) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  checked_step_duration(dt_sec, substeps);
  solver_->advance(frame_.origin.epoch, dt_sec, substeps, nullptr);
  advance_coasting_frame(dt_sec);
}

void PhysicsNeighborhood::advance_coasting_frame(double dt_sec) {
  frame_.origin.epoch += dt_sec;
  frame_.origin.state.position += frame_.origin.state.velocity * dt_sec;
  frame_.origin_offset_meters += frame_.origin_offset_velocity_m_per_s * dt_sec;
}

void PhysicsNeighborhood::step(const AssemblySteps &inputs, double dt_sec, int substeps) {
  solve(inputs, dt_sec, substeps);
  advance_coasting_frame(dt_sec);
}

std::vector<Vec2d> PhysicsNeighborhood::effective_accelerations(
    world::CraftId id, const world::CoordFrameStep &motion, const world::GravityField &gravity
) const {
  const auto begin = motion.begin();
  if (begin.origin != frame_.origin || begin.orientation_rad != frame_.orientation_rad ||
      begin.angular_velocity_rad_per_s != frame_.angular_velocity_rad_per_s ||
      begin.origin_offset_meters != frame_.origin_offset_meters ||
      begin.origin_offset_velocity_m_per_s != frame_.origin_offset_velocity_m_per_s) {
    throw std::invalid_argument("Frame motion must start at the solver snapshot");
  }
  const auto &bodies = solver_->assembly(id).bodies;
  std::vector<Vec2d> accelerations;
  accelerations.reserve(bodies.size());
  for (const auto body : bodies) {
    const orbit::StateVectors state{
        from_solver(b2ToVec2(b2Body_GetWorldCenter(body))),
        from_solver(b2Body_GetLinearVelocity(body)),
    };
    accelerations.push_back(
        motion.effective_acceleration_m_per_s2(begin.origin.epoch, state, gravity)
    );
  }
  return accelerations;
}

void PhysicsNeighborhood::step_in_frame(
    const AssemblySteps &inputs, const world::CoordFrameSnapshot &end, int substeps
) {
  if (end.orientation_rad != 0 || end.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("Frame step requires parallel axes");
  }
  solve(inputs, end.origin.epoch - frame_.origin.epoch, substeps);
  frame_ = end;
  awaiting_frame_finish_ = true;
}

void PhysicsNeighborhood::finish_frame_step(const world::CoordFrameStep &step) {
  const auto end = step.end();
  if (!awaiting_frame_finish_) throw std::logic_error("No solved frame step to finish");
  if (end.origin.epoch != frame_.origin.epoch || end.orientation_rad != 0 ||
      end.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("Rebase must preserve the solver time and parallel axes");
  }
  if (const auto rebase = step.rebase()) {
    // parallel axes keep both rotation and spin unchanged
    struct RebasedBody {
      b2BodyId body;
      b2Pos position;
      b2Vec2 velocity;
    };
    std::vector<RebasedBody> rebased;
    for (const auto &[id, assembly] : solver_->assemblies) {
      for (const auto body : assembly->bodies) {
        const auto position = from_solver(b2ToVec2(b2Body_GetPosition(body)));
        const auto velocity = from_solver(b2Body_GetLinearVelocity(body));
        const auto state = rebase->transform_motion({position, velocity});
        rebased.push_back(
            {body, b2ToPos(solver_vector(state.position)), solver_vector(state.velocity)}
        );
      }
    }
    for (const auto &state : rebased) {
      b2Body_SetTransform(state.body, state.position, b2Body_GetRotation(state.body));
      b2Body_SetLinearVelocity(state.body, state.velocity);
    }
  }
  frame_ = end;
  awaiting_frame_finish_ = false;
}

void PhysicsNeighborhood::align_shadow(
    const craft::Craft &craft, const orbit::OrbitState &center_of_mass
) {
  const auto id = static_cast<world::CraftId>(craft.runtime_id());
  const auto states = craft.sample_parts(center_of_mass, frame_);
  const auto &bodies = solver_->assembly(id).bodies;
  struct Target {
    b2Pos position;
    b2Rot rotation;
    b2Vec2 velocity;
    float spin;
  };
  std::vector<Target> targets;
  targets.reserve(states.size());
  for (const auto &state : states) {
    targets.push_back({
        b2ToPos(solver_vector(state.pose.position_meters)),
        solver_rotation(state.pose.angle_rad),
        solver_vector(state.velocity_m_per_s),
        solver_scalar(state.angular_velocity_rad_per_s),
    });
  }
  for (std::size_t index = 0; index < bodies.size(); ++index) {
    const auto &target = targets[index];
    b2Body_SetTransform(bodies[index], target.position, target.rotation);
    b2Body_SetLinearVelocity(bodies[index], target.velocity);
    b2Body_SetAngularVelocity(bodies[index], target.spin);
  }
}

void PhysicsNeighborhood::reseed(
    const craft::Craft &craft,
    const orbit::OrbitState &center_of_mass,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  auto &slot = solver_->assemblies.at(static_cast<world::CraftId>(craft.runtime_id()));
  slot = make_rails_assembly(solver_->world, craft, center_of_mass, frame_, colliders, weld);
}

void PhysicsNeighborhood::solve(const AssemblySteps &inputs, double dt_sec, int substeps) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  checked_step_duration(dt_sec, substeps);
  if (inputs.size() != solver_->assemblies.size()) {
    throw std::invalid_argument("A physics step needs input for every assembly");
  }

  SolverInputs batch;
  for (const auto &[id, assembly] : solver_->assemblies) {
    const auto input = inputs.find(id);
    if (input == inputs.end()) throw std::invalid_argument("Missing physics assembly input");
    batch.append(*assembly, input->second);
  }
  batch.apply();
  solver_->advance(frame_.origin.epoch, dt_sec, substeps, &batch);
}

} // namespace flop::physics
