#include "flop/physics/local_physics_world.hpp"

#include <algorithm>
#include <array>
#include <box2d/box2d.h>
#include <box2d/math_functions.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

#include "flop/craft/craft.hpp"
#include "flop/math/utils.hpp"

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

// Box2D owns the objects. each assembly indexes only its craft's parts and joints
struct CraftAssembly {
  world::CraftId craft_id{world::CraftId::invalid};
  std::vector<b2BodyId> bodies;
  std::vector<double> part_inertia_per_mass_m2;
  std::vector<b2JointId> welds;

  [[nodiscard]] world::CoordState part_state(std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] AssemblyMotion motion() const;
  [[nodiscard]] bool has_touching_contacts() const;
  [[nodiscard]] bool had_contact_impulse() const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;
  void apply_loads(
      std::span<const craft::PartLoad> pending,
      std::span<const double> part_masses_kg,
      std::span<const Vec2d> accelerations_m_per_s2
  );
};

CraftAssembly make_assembly(
    b2WorldId world_id,
    const craft::Craft &craft,
    const orbit::OrbitState &center_of_mass,
    const world::CoordFrameSnapshot &frame,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  CraftAssembly assembly;
  assembly.craft_id = static_cast<world::CraftId>(craft.runtime_id());
  if (assembly.craft_id == world::CraftId::invalid) {
    throw std::invalid_argument("A local physics world needs an assigned craft ID");
  }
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

  std::vector<std::vector<b2Polygon>> part_polygons;
  part_polygons.reserve(parts.size());
  assembly.part_inertia_per_mass_m2.reserve(parts.size());
  for (const auto &collider : colliders) {
    auto &polygons = part_polygons.emplace_back();
    polygons.reserve(collider.polygons.size());
    for (const auto &vertices : collider.polygons)
      polygons.push_back(make_polygon(vertices));
    assembly.part_inertia_per_mass_m2.push_back(inertia_per_mass_m2(polygons));
  }

  const auto mass = craft.resources().mass_properties(craft, assembly.part_inertia_per_mass_m2);
  const auto states = craft.sample_parts(center_of_mass, frame, mass);
  assembly.bodies.reserve(parts.size());
  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto body_mass = part_mass_data(
        solver_scalar(craft.resources().part_mass_kg(parts[index])),
        assembly.part_inertia_per_mass_m2[index]
    );
    assembly.bodies.push_back(
        create_body(world_id, states[index], part_polygons[index], body_mass)
    );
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
      definition.base.bodyIdA = assembly.bodies[index];
      definition.base.bodyIdB = assembly.bodies[other_index];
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
      assembly.welds.push_back(id);
    }
  }
  return assembly;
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

void CraftAssembly::apply_loads(
    std::span<const craft::PartLoad> pending,
    std::span<const double> part_masses_kg,
    std::span<const Vec2d> accelerations_m_per_s2
) {
  if (part_masses_kg.size() != bodies.size()) {
    throw std::invalid_argument("Loaded masses must match the bound part bodies");
  }

  struct SolverLoad {
    b2BodyId body;
    b2Vec2 force_newtons;
    b2Pos point_meters;
    float torque_newton_meters;
  };
  std::vector<SolverLoad> loads;
  loads.reserve(pending.size());
  for (const auto &load : pending) {
    const auto body = bodies.at(load.part_index);
    loads.push_back({
        body,
        b2Body_GetWorldVector(body, solver_vector(load.force_in_part_newtons)),
        b2Body_GetWorldPoint(body, solver_vector(load.point_in_part_meters)),
        solver_scalar(load.torque_newton_meters),
    });
  }

  std::vector<b2MassData> masses;
  masses.reserve(part_masses_kg.size());
  for (std::size_t index = 0; index < part_masses_kg.size(); ++index) {
    masses.push_back(
        part_mass_data(solver_scalar(part_masses_kg[index]), part_inertia_per_mass_m2[index])
    );
  }
  std::vector<b2Vec2> gravity_forces;
  gravity_forces.reserve(accelerations_m_per_s2.size());
  for (std::size_t index = 0; index < accelerations_m_per_s2.size(); ++index) {
    gravity_forces.push_back(solver_vector(masses[index].mass * accelerations_m_per_s2[index]));
  }

  for (std::size_t index = 0; index < part_masses_kg.size(); ++index) {
    const auto body = bodies[index];
    if (masses[index].mass != b2Body_GetMass(body)) {
      b2Body_SetMassData(body, masses[index]);
    }
  }
  for (const auto &load : loads) {
    if (load.force_newtons.x != 0 || load.force_newtons.y != 0) {
      b2Body_ApplyForce(load.body, load.force_newtons, load.point_meters, true);
    }
    if (load.torque_newton_meters != 0) {
      b2Body_ApplyTorque(load.body, load.torque_newton_meters, true);
    }
  }
  for (std::size_t index = 0; index < gravity_forces.size(); ++index) {
    b2Body_ApplyForceToCenter(bodies[index], gravity_forces[index], true);
  }
}

} // namespace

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

struct LocalPhysicsWorld::Solver {
  Solver() {
    auto definition = b2DefaultWorldDef();
    definition.gravity = {};
    definition.enableSleep = false;
    definition.workerCount = 0;
    world = b2CreateWorld(&definition);
    if (!b2World_IsValid(world)) {
      throw std::runtime_error("Could not create a Box2D world");
    }
  }

  ~Solver() { b2DestroyWorld(world); }

  b2WorldId world;
  CraftAssembly assembly;
};

LocalPhysicsWorld::LocalPhysicsWorld(
    const craft::Craft &craft,
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &center_of_mass,
    const world::CoordFrameSnapshot &frame,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) : frame_(frame), solver_(std::make_unique<Solver>()) {
  (void)origins.origin(frame_.origin.origin_id);
  if (frame_.orientation_rad != 0 || frame_.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("A local physics world needs parallel nonrotating axes");
  }
  solver_->assembly = make_assembly(solver_->world, craft, center_of_mass, frame_, colliders, weld);
}

LocalPhysicsWorld::~LocalPhysicsWorld() = default;

world::CoordState LocalPhysicsWorld::part_state(std::size_t part_index) const {
  return solver_->assembly.part_state(part_index);
}

std::vector<world::CoordState> LocalPhysicsWorld::part_states() const {
  return solver_->assembly.part_states();
}

AssemblyMotion LocalPhysicsWorld::assembly_motion() const {
  return solver_->assembly.motion();
}

bool LocalPhysicsWorld::has_touching_contacts() const {
  return solver_->assembly.has_touching_contacts();
}

bool LocalPhysicsWorld::had_contact_impulse() const {
  return solver_->assembly.had_contact_impulse();
}

double LocalPhysicsWorld::part_mass_kg(std::size_t part_index) const {
  return b2Body_GetMass(solver_->assembly.bodies.at(part_index));
}

double LocalPhysicsWorld::part_inertia_kg_m2(std::size_t part_index) const {
  return b2Body_GetRotationalInertia(solver_->assembly.bodies.at(part_index));
}

std::span<const double> LocalPhysicsWorld::part_inertia_per_mass_m2() const noexcept {
  return solver_->assembly.part_inertia_per_mass_m2;
}

std::vector<WeldSeparation> LocalPhysicsWorld::weld_separations() const {
  return solver_->assembly.weld_separations();
}

void LocalPhysicsWorld::apply_impulse_at_part_center(
    std::size_t part_index, Vec2d impulse_newton_sec
) {
  b2Body_ApplyLinearImpulseToCenter(
      solver_->assembly.bodies.at(part_index), solver_vector(impulse_newton_sec), true
  );
}

void LocalPhysicsWorld::step(double dt_sec, int substeps) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  const float solver_dt_sec = checked_step_duration(dt_sec, substeps);
  b2World_Step(solver_->world, solver_dt_sec, substeps);
  advance_coasting_frame(dt_sec);
}

void LocalPhysicsWorld::advance_coasting_frame(double dt_sec) {
  frame_.origin.epoch += dt_sec;
  frame_.origin.state.position += frame_.origin.state.velocity * dt_sec;
  frame_.origin_offset_meters += frame_.origin_offset_velocity_m_per_s * dt_sec;
}

void LocalPhysicsWorld::step(
    world::CraftId craft_id,
    std::span<const craft::PartLoad> pending,
    std::span<const double> part_masses_kg,
    double dt_sec,
    int substeps
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  solve(craft_id, pending, part_masses_kg, {}, dt_sec, substeps);
  advance_coasting_frame(dt_sec);
}

std::vector<Vec2d> LocalPhysicsWorld::effective_accelerations(
    const world::CoordFrameStep &motion, const world::GravityField &gravity
) const {
  const auto begin = motion.begin();
  if (begin.origin != frame_.origin || begin.orientation_rad != frame_.orientation_rad ||
      begin.angular_velocity_rad_per_s != frame_.angular_velocity_rad_per_s ||
      begin.origin_offset_meters != frame_.origin_offset_meters ||
      begin.origin_offset_velocity_m_per_s != frame_.origin_offset_velocity_m_per_s) {
    throw std::invalid_argument("Frame motion must start at the solver snapshot");
  }
  const auto &bodies = solver_->assembly.bodies;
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

void LocalPhysicsWorld::step_in_frame(
    world::CraftId craft_id,
    std::span<const craft::PartLoad> pending,
    std::span<const double> part_masses_kg,
    std::span<const Vec2d> accelerations_m_per_s2,
    const world::CoordFrameSnapshot &end,
    int substeps
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  if (accelerations_m_per_s2.size() != solver_->assembly.bodies.size() ||
      end.orientation_rad != 0 || end.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("Frame step requires one acceleration per body and parallel axes");
  }
  solve(
      craft_id,
      pending,
      part_masses_kg,
      accelerations_m_per_s2,
      end.origin.epoch - frame_.origin.epoch,
      substeps
  );
  frame_ = end;
  awaiting_frame_finish_ = true;
}

void LocalPhysicsWorld::finish_frame_step(const world::CoordFrameStep &step) {
  const auto end = step.end();
  if (!awaiting_frame_finish_) throw std::logic_error("No solved frame step to finish");
  if (end.origin.epoch != frame_.origin.epoch || end.orientation_rad != 0 ||
      end.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("Rebase must preserve the solver time and parallel axes");
  }
  if (const auto rebase = step.rebase()) {
    // parallel axes keep both rotation and spin unchanged
    const auto &bodies = solver_->assembly.bodies;
    struct RebasedBody {
      b2Pos position;
      b2Vec2 velocity;
    };
    std::vector<RebasedBody> rebased;
    rebased.reserve(bodies.size());
    for (const auto body : bodies) {
      const auto position = from_solver(b2ToVec2(b2Body_GetPosition(body)));
      const auto velocity = from_solver(b2Body_GetLinearVelocity(body));
      const auto state = rebase->transform_motion({position, velocity});
      rebased.push_back({b2ToPos(solver_vector(state.position)), solver_vector(state.velocity)});
    }
    for (std::size_t index = 0; index < rebased.size(); ++index) {
      const auto body = bodies[index];
      b2Body_SetTransform(body, rebased[index].position, b2Body_GetRotation(body));
      b2Body_SetLinearVelocity(body, rebased[index].velocity);
    }
  }
  frame_ = end;
  awaiting_frame_finish_ = false;
}

void LocalPhysicsWorld::reseed(
    const craft::Craft &craft,
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitState &center_of_mass,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (awaiting_frame_finish_ ||
      static_cast<world::CraftId>(craft.runtime_id()) != solver_->assembly.craft_id ||
      center_of_mass.epoch != frame_.origin.epoch) {
    throw std::invalid_argument("Reseed requires the bound craft at the committed solver snapshot");
  }
  LocalPhysicsWorld replacement(craft, origins, center_of_mass, frame_, colliders, weld);
  solver_.swap(replacement.solver_);
}

void LocalPhysicsWorld::solve(
    world::CraftId craft_id,
    std::span<const craft::PartLoad> pending,
    std::span<const double> part_masses_kg,
    std::span<const Vec2d> accelerations_m_per_s2,
    double dt_sec,
    int substeps
) {
  if (craft_id != solver_->assembly.craft_id) {
    throw std::invalid_argument("Part loads must come from the craft bound to this world");
  }
  const auto solver_dt_sec = checked_step_duration(dt_sec, substeps);
  solver_->assembly.apply_loads(pending, part_masses_kg, accelerations_m_per_s2);
  b2World_Step(solver_->world, solver_dt_sec, substeps);
}

} // namespace flop::physics
