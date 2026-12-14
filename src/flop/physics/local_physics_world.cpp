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

std::vector<b2Polygon> rigid_polygons(RigidProxy proxy, double coast_sec) {
  const auto parts = proxy.craft.parts();
  if (parts.size() != proxy.colliders.size())
    throw std::invalid_argument("Missing rigid colliders");
  const auto mass = proxy.craft.mass_properties();
  const auto &motion = proxy.craft.newtonian();
  const double spin = motion.angular_momentum_kg_m2_per_s() / mass.moment_of_inertia_kg_m2;
  const double angle = motion.angle_rad() + spin * coast_sec;
  std::vector<b2Polygon> polygons;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    const auto &part = parts[i];
    const auto offset = (part.position_meters - mass.center_of_mass_meters).rotate(angle);
    const b2Transform transform{solver_vector(offset), solver_rotation(angle + part.angle_rad)};
    for (const auto &polygon : proxy.colliders[i].polygons) {
      const auto shape = make_polygon(polygon);
      polygons.push_back(b2TransformPolygon(transform, &shape));
    }
  }
  return polygons;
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
  std::vector<double> part_inertia_per_mass_m2;
  std::vector<b2JointId> welds;

  [[nodiscard]] world::CoordState part_state(std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] AssemblyMotion motion() const;
  [[nodiscard]] bool has_touching_contacts() const;
  [[nodiscard]] bool had_contact_impulse() const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;
};

std::vector<double> prepare_colliders(
    const craft::Craft &craft,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld,
    std::vector<std::vector<b2Polygon>> &part_polygons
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

  std::vector<double> inertias;
  part_polygons.reserve(parts.size());
  inertias.reserve(parts.size());
  for (const auto &collider : colliders) {
    auto &polygons = part_polygons.emplace_back();
    polygons.reserve(collider.polygons.size());
    for (const auto &vertices : collider.polygons)
      polygons.push_back(make_polygon(vertices));
    inertias.push_back(inertia_per_mass_m2(polygons));
  }
  return inertias;
}

std::unique_ptr<CraftAssembly> make_assembly(
    b2WorldId world_id,
    const craft::Craft &craft,
    const orbit::OrbitState &center_of_mass,
    const world::CoordFrameSnapshot &frame,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (center_of_mass.epoch != frame.origin.epoch) {
    throw std::invalid_argument("Assembly and physics frame must have the same epoch");
  }
  auto assembly = std::make_unique<CraftAssembly>();
  const auto parts = craft.parts();
  std::vector<std::vector<b2Polygon>> part_polygons;
  assembly->part_inertia_per_mass_m2 = prepare_colliders(craft, colliders, weld, part_polygons);
  const auto mass = craft.resources().mass_properties(craft, assembly->part_inertia_per_mass_m2);
  const auto states = craft.sample_parts(center_of_mass, frame, mass);
  assembly->bodies.reserve(parts.size());
  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto body_mass = part_mass_data(
        solver_scalar(craft.resources().part_mass_kg(parts[index])),
        assembly->part_inertia_per_mass_m2[index]
    );
    assembly->bodies.push_back(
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
  };
  struct SolverLoad {
    b2BodyId body;
    b2Vec2 force_newtons;
    b2Pos point_meters;
    float torque_newton_meters;
  };
  std::vector<BodyUpdate> bodies;
  std::vector<SolverLoad> loads;

  void append(const CraftAssembly &assembly, const AssemblyStep &input) {
    const auto count = assembly.bodies.size();
    if (input.part_masses_kg.size() != count || input.accelerations_m_per_s2.size() != count) {
      throw std::invalid_argument("Each part needs a mass and an acceleration");
    }
    for (std::size_t i = 0; i < count; ++i) {
      const auto mass = part_mass_data(
          solver_scalar(input.part_masses_kg[i]), assembly.part_inertia_per_mass_m2[i]
      );
      bodies.push_back(
          {assembly.bodies[i], mass, solver_vector(mass.mass * input.accelerations_m_per_s2[i])}
      );
    }
    for (const auto &load : input.loads) {
      const auto body = assembly.bodies.at(load.part_index);
      loads.push_back({
          body,
          b2Body_GetWorldVector(body, solver_vector(load.force_in_part_newtons)),
          b2Body_GetWorldPoint(body, solver_vector(load.point_in_part_meters)),
          solver_scalar(load.torque_newton_meters),
      });
    }
  }

  void apply() const {
    for (const auto &update : bodies) {
      if (update.mass.mass != b2Body_GetMass(update.body)) {
        b2Body_SetMassData(update.body, update.mass);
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
    for (const auto &update : bodies) {
      b2Body_ApplyForceToCenter(update.body, update.gravity_force_newtons, true);
    }
  }
};

} // namespace

std::optional<RigidContact> cast_rigid_craft(
    RigidProxy first,
    RigidProxy second,
    const orbit::StateVectors &relative,
    double coast_sec,
    double duration_sec
) {
  const auto left = rigid_polygons(first, coast_sec);
  const auto right = rigid_polygons(second, coast_sec);
  b2ShapeCastPairInput input{};
  input.transform = {solver_vector(relative.position), solver_rotation(0)};
  input.translationB = solver_vector(relative.velocity * duration_sec);
  input.maxFraction = 1;
  std::optional<RigidContact> first_hit;
  for (const auto &a : left) {
    input.proxyA = b2MakeProxy(a.vertices, a.count, 0);
    for (const auto &b : right) {
      input.proxyB = b2MakeProxy(b.vertices, b.count, 0);
      const auto hit = b2CastShape(&input);
      if (!hit.hit) continue;
      auto transform = input.transform;
      transform.p = b2MulAdd(transform.p, hit.fraction, input.translationB);
      const auto contacts = b2CollidePolygons(&a, &b, transform);
      auto normal = from_solver(hit.normal);
      auto point = from_solver(hit.point);
      if (contacts.pointCount > 0) {
        // a cast starting in contact has no normal, and a flat face has two support points
        normal = from_solver(contacts.normal);
        point = {};
        for (int i = 0; i < contacts.pointCount; ++i)
          point += from_solver(contacts.points[i].point);
        point = point / contacts.pointCount;
      }
      if (relative.velocity.dot(normal) >= 0) continue;
      first_hit = RigidContact{hit.fraction * duration_sec, point, normal};
      if (hit.fraction == 0) return first_hit;
      input.maxFraction = hit.fraction;
    }
  }
  return first_hit;
}

std::vector<double> collider_inertias_per_mass_m2(
    const craft::Craft &craft, std::span<const PartColliders> colliders, const WeldSettings &weld
) {
  std::vector<std::vector<b2Polygon>> polygons;
  return prepare_colliders(craft, colliders, weld, polygons);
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

  ~Solver() {
    assemblies.clear();
    b2DestroyWorld(world);
  }

  b2WorldId world;
  std::map<world::CraftId, std::unique_ptr<CraftAssembly>> assemblies;

  const CraftAssembly &assembly(world::CraftId id) const { return *assemblies.at(id); }
};

LocalPhysicsWorld::LocalPhysicsWorld(
    const orbit::OriginHierarchy &origins, const world::CoordFrameSnapshot &frame
) : frame_(frame), solver_(std::make_unique<Solver>()) {
  (void)origins.origin(frame_.origin.origin_id);
  if (frame_.orientation_rad != 0 || frame_.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("A local physics world needs parallel nonrotating axes");
  }
}

LocalPhysicsWorld::~LocalPhysicsWorld() = default;

void LocalPhysicsWorld::add_craft(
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
      id, make_assembly(solver_->world, craft, center_of_mass, frame_, colliders, weld)
  );
}

void LocalPhysicsWorld::remove_craft(world::CraftId id) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  if (!solver_->assemblies.erase(id)) throw std::out_of_range("Unknown physics assembly");
}

bool LocalPhysicsWorld::contains(world::CraftId id) const noexcept {
  return solver_->assemblies.contains(id);
}

world::CoordState LocalPhysicsWorld::part_state(world::CraftId id, std::size_t part_index) const {
  return solver_->assembly(id).part_state(part_index);
}

std::vector<world::CoordState> LocalPhysicsWorld::part_states(world::CraftId id) const {
  return solver_->assembly(id).part_states();
}

AssemblyMotion LocalPhysicsWorld::assembly_motion(world::CraftId id) const {
  return solver_->assembly(id).motion();
}

bool LocalPhysicsWorld::has_touching_contacts(world::CraftId id) const {
  return solver_->assembly(id).has_touching_contacts();
}

bool LocalPhysicsWorld::had_contact_impulse(world::CraftId id) const {
  return solver_->assembly(id).had_contact_impulse();
}

double LocalPhysicsWorld::part_mass_kg(world::CraftId id, std::size_t part_index) const {
  return b2Body_GetMass(solver_->assembly(id).bodies.at(part_index));
}

double LocalPhysicsWorld::part_inertia_kg_m2(world::CraftId id, std::size_t part_index) const {
  return b2Body_GetRotationalInertia(solver_->assembly(id).bodies.at(part_index));
}

std::span<const double> LocalPhysicsWorld::part_inertia_per_mass_m2(world::CraftId id) const {
  return solver_->assembly(id).part_inertia_per_mass_m2;
}

std::vector<WeldSeparation> LocalPhysicsWorld::weld_separations(world::CraftId id) const {
  return solver_->assembly(id).weld_separations();
}

void LocalPhysicsWorld::apply_impulse_at_part_center(
    world::CraftId id, std::size_t part_index, Vec2d impulse_newton_sec
) {
  b2Body_ApplyLinearImpulseToCenter(
      solver_->assembly(id).bodies.at(part_index), solver_vector(impulse_newton_sec), true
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

void LocalPhysicsWorld::step(const AssemblySteps &inputs, double dt_sec, int substeps) {
  solve(inputs, dt_sec, substeps);
  advance_coasting_frame(dt_sec);
}

std::vector<Vec2d> LocalPhysicsWorld::effective_accelerations(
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

void LocalPhysicsWorld::step_in_frame(
    const AssemblySteps &inputs, const world::CoordFrameSnapshot &end, int substeps
) {
  if (end.orientation_rad != 0 || end.angular_velocity_rad_per_s != 0) {
    throw std::invalid_argument("Frame step requires parallel axes");
  }
  solve(inputs, end.origin.epoch - frame_.origin.epoch, substeps);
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

void LocalPhysicsWorld::reseed(
    const craft::Craft &craft,
    const orbit::OrbitState &center_of_mass,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  auto &slot = solver_->assemblies.at(static_cast<world::CraftId>(craft.runtime_id()));
  slot = make_assembly(solver_->world, craft, center_of_mass, frame_, colliders, weld);
}

void LocalPhysicsWorld::solve(const AssemblySteps &inputs, double dt_sec, int substeps) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  const auto solver_dt_sec = checked_step_duration(dt_sec, substeps);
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
  b2World_Step(solver_->world, solver_dt_sec, substeps);
}

} // namespace flop::physics
