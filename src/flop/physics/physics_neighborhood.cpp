#include "flop/physics/physics_neighborhood.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <box2d/box2d.h>
#include <box2d/constants.h>
#include <box2d/math_functions.h>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string_view>

#include "flop/craft/craft.hpp"
#include "flop/math/utils.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/physics/contact_refinement.hpp"
#include "flop/physics/contact_settings.hpp"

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

b2BodyId create_body(b2WorldId world, const world::CoordState &state, bool surface_frame) {
  auto body_def = b2DefaultBodyDef();
  body_def.type = b2_dynamicBody;
  body_def.isBullet = surface_frame;
  body_def.position = b2ToPos(solver_vector(state.pose.position_meters));
  body_def.rotation = solver_rotation(state.pose.angle_rad);
  body_def.linearVelocity = solver_vector(state.velocity_m_per_s);
  body_def.angularVelocity = solver_scalar(state.angular_velocity_rad_per_s);
  // Box2D otherwise caps angular speed at a quarter turn per world-step
  // duration, silently destroying spin the analytic paths preserve.
  body_def.allowFastRotation = true;
  const auto body = b2CreateBody(world, &body_def);
  if (!b2Body_IsValid(body)) {
    throw std::runtime_error("Could not create a Box2D part body");
  }

  return body;
}

void install_shapes(
    b2BodyId body,
    craft::PartId &part_id,
    std::span<const b2Polygon> polygons,
    const PartColliders &colliders,
    bool surface_frame,
    std::vector<ContactShape> &shapes
) {
  auto shape_def = b2DefaultShapeDef();
  shape_def.updateBodyMass = false;
  shape_def.userData = &part_id;
  shape_def.material.friction = colliders.friction.value_or(PART_FRICTION);
  shape_def.material.restitution = colliders.restitution.value_or(
      surface_frame ? PART_RESTITUTION : shape_def.material.restitution
  );
  for (const auto &polygon : polygons) {
    if (!b2Shape_IsValid(b2CreatePolygonShape(body, &shape_def, &polygon)))
      throw std::runtime_error("Could not create a Box2D part collider");
    float radius = 0;
    for (int vertex = 0; vertex < polygon.count; ++vertex)
      radius = std::max(radius, b2Length(polygon.vertices[vertex]));
    shapes.push_back(
        {polygon,
         b2MakeProxy(polygon.vertices, polygon.count, polygon.radius),
         radius + polygon.radius}
    );
  }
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
  std::vector<world::CoordPose> rigid_parts;
  std::vector<double> part_masses_kg;
  std::vector<std::vector<ContactShape>> contact_shapes;
  std::vector<double> part_inertia_per_mass_m2;
  std::vector<b2JointId> welds;
  WeldSettings weld;

  [[nodiscard]] bool compound() const noexcept { return !rigid_parts.empty(); }
  [[nodiscard]] b2MassData compound_mass(std::span<const double> masses) const;
  [[nodiscard]] world::CoordState part_state(std::size_t part_index) const;
  [[nodiscard]] std::vector<world::CoordState> part_states() const;
  [[nodiscard]] AssemblyMotion motion(double frame_spin = 0) const;
  [[nodiscard]] bool has_touching_contacts(bool include_terrain = true) const;
  [[nodiscard]] bool had_contact_impulse(bool include_terrain = true) const;
  [[nodiscard]] std::vector<WeldSeparation> weld_separations() const;
};

std::vector<std::vector<b2Polygon>> prepare_colliders(std::span<const PartColliders> colliders) {
  std::vector<std::vector<b2Polygon>> part_polygons;
  part_polygons.reserve(colliders.size());
  for (const auto &collider : colliders) {
    if ((collider.friction && (!std::isfinite(*collider.friction) || *collider.friction < 0)) ||
        (collider.restitution && (!std::isfinite(*collider.restitution) ||
                                  *collider.restitution < 0 || *collider.restitution > 1)))
      throw std::invalid_argument("Invalid part contact material");
    auto &polygons = part_polygons.emplace_back();
    polygons.reserve(collider.polygons.size());
    for (const auto &vertices : collider.polygons)
      polygons.push_back(make_polygon(vertices));
  }
  return part_polygons;
}

b2MassData CraftAssembly::compound_mass(std::span<const double> masses) const {
  double total{};
  Vec2d center;
  for (std::size_t i = 0; i < masses.size(); ++i) {
    total += masses[i];
    center += masses[i] * rigid_parts[i].position_meters;
  }
  if (!positive_finite(total)) throw std::invalid_argument("A compound craft needs positive mass");
  center = center / total;
  double inertia{};
  for (std::size_t i = 0; i < masses.size(); ++i) {
    const auto offset = rigid_parts[i].position_meters - center;
    inertia += masses[i] * (part_inertia_per_mass_m2[i] + offset.dot(offset));
  }
  if (!positive_finite(inertia))
    throw std::invalid_argument("A compound craft needs positive inertia");
  return {solver_scalar(total), solver_vector(center), solver_scalar(inertia)};
}

std::unique_ptr<CraftAssembly> make_assembly(
    b2WorldId world_id,
    const craft::Craft &craft,
    std::span<const world::CoordState> states,
    std::span<const PartColliders> colliders,
    const WeldSettings &weld,
    world::CollisionRepresentation representation,
    bool surface_frame,
    bool preserve_part_poses = false
) {
  auto assembly = std::make_unique<CraftAssembly>();
  assembly->weld = weld;
  const auto parts = craft.parts();
  assert(states.size() == parts.size());
  auto part_polygons = prepare_colliders(colliders);
  const auto inertias = craft.part_specific_inertias_m2();
  assembly->part_inertia_per_mass_m2.assign(inertias.begin(), inertias.end());
  assembly->part_ids.reserve(parts.size());
  assembly->part_masses_kg.reserve(parts.size());
  for (const auto &part : parts) {
    assembly->part_ids.push_back(part.part_id());
    assembly->part_masses_kg.push_back(craft.resources().part_mass_kg(part));
  }

  if (representation == world::CollisionRepresentation::compound) {
    const double angle = states.front().pose.angle_rad - parts.front().angle_rad;
    const auto origin =
        states.front().pose.position_meters - parts.front().position_meters.rotate(angle);
    for (std::size_t i = 0; i < parts.size(); ++i)
      assembly->rigid_parts.push_back(
          preserve_part_poses
              ? world::CoordPose{(states[i].pose.position_meters - origin).rotate(-angle),
                                 states[i].pose.angle_rad - angle}
              : world::CoordPose{parts[i].position_meters, parts[i].angle_rad}
      );
    const auto mass = assembly->compound_mass(assembly->part_masses_kg);
    Vec2d center;
    Vec2d velocity;
    for (std::size_t i = 0; i < parts.size(); ++i) {
      center += assembly->part_masses_kg[i] * states[i].pose.position_meters;
      velocity += assembly->part_masses_kg[i] * states[i].velocity_m_per_s;
    }
    center = center / mass.mass;
    velocity = velocity / mass.mass;
    double momentum{};
    for (std::size_t i = 0; i < parts.size(); ++i) {
      momentum +=
          assembly->part_masses_kg[i] *
          ((states[i].pose.position_meters - center).cross(states[i].velocity_m_per_s - velocity) +
           inertias[i] * states[i].angular_velocity_rad_per_s);
    }
    assembly->bodies.reserve(1);
    const auto body = create_body(
        world_id,
        {{center - from_solver(mass.center).rotate(angle), angle},
         velocity,
         momentum / mass.rotationalInertia},
        surface_frame
    );
    assembly->bodies.push_back(body);
    auto &shapes = assembly->contact_shapes.emplace_back();
    for (std::size_t i = 0; i < parts.size(); ++i) {
      const b2Transform offset{
          solver_vector(assembly->rigid_parts[i].position_meters),
          solver_rotation(assembly->rigid_parts[i].angle_rad)
      };
      for (auto &polygon : part_polygons[i])
        polygon = b2TransformPolygon(offset, &polygon);
      install_shapes(
          body, assembly->part_ids[i], part_polygons[i], colliders[i], surface_frame, shapes
      );
    }
    b2Body_SetMassData(body, mass);
    b2Body_SetLinearVelocity(body, solver_vector(velocity));
    return assembly;
  }

  assembly->bodies.reserve(parts.size());
  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto body_mass = part_mass_data(
        solver_scalar(craft.resources().part_mass_kg(parts[index])),
        assembly->part_inertia_per_mass_m2[index]
    );
    const auto body = create_body(world_id, states[index], surface_frame);
    assembly->bodies.push_back(body);
    install_shapes(
        body,
        assembly->part_ids[index],
        part_polygons[index],
        colliders[index],
        surface_frame,
        assembly->contact_shapes.emplace_back()
    );
    b2Body_SetMassData(body, body_mass);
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
    const WeldSettings &weld,
    world::CollisionRepresentation representation,
    bool surface_frame
) {
  if (center.epoch != frame.origin.epoch) {
    throw std::invalid_argument("Assembly and physics frame must have the same epoch");
  }
  validate_assembly_setup(craft, colliders, weld);
  return make_assembly(
      world,
      craft,
      craft.sample_parts(center, frame),
      colliders,
      weld,
      representation,
      surface_frame
  );
}

world::CoordState CraftAssembly::part_state(std::size_t part_index) const {
  const auto body = compound() ? bodies.front() : bodies.at(part_index);
  const auto local = compound() ? rigid_parts.at(part_index) : world::CoordPose{};
  const auto point = solver_vector(local.position_meters);
  const auto rotation = b2Body_GetRotation(body);
  return {
      {from_solver(b2ToVec2(b2Body_GetWorldPoint(body, point))),
       std::atan2(rotation.s, rotation.c) + local.angle_rad},
      from_solver(b2Body_GetLocalPointVelocity(body, point)),
      b2Body_GetAngularVelocity(body),
  };
}

std::vector<world::CoordState> CraftAssembly::part_states() const {
  std::vector<world::CoordState> states;
  states.reserve(part_ids.size());
  for (std::size_t index = 0; index < part_ids.size(); ++index) {
    states.push_back(part_state(index));
  }
  return states;
}

AssemblyMotion CraftAssembly::motion(double frame_spin) const {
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
  angular_momentum -= center.cross(momentum);
  if (frame_spin != 0) {
    for (const auto body : bodies) {
      const auto arm = from_solver(b2ToVec2(b2Body_GetWorldCenter(body))) - center;
      const double inertia =
          b2Body_GetRotationalInertia(body) + b2Body_GetMass(body) * arm.dot(arm);
      angular_momentum += inertia * frame_spin;
    }
  }
  return {{center, momentum / total_mass_kg}, angular_momentum};
}

bool CraftAssembly::has_touching_contacts(bool include_terrain) const {
  if (include_terrain) {
    return std::ranges::any_of(bodies, [](b2BodyId body) {
      b2ContactData contact;
      return b2Body_GetContactData(body, &contact, 1) > 0;
    });
  }
  std::vector<b2ContactData> contacts;
  for (const auto body : bodies) {
    const int capacity = b2Body_GetContactCapacity(body);
    if (capacity == 0) continue;
    contacts.resize(capacity);
    const int count = b2Body_GetContactData(body, contacts.data(), capacity);
    for (const auto &contact : std::span(contacts).first(count)) {
      if (b2Shape_GetType(contact.shapeIdA) != b2_chainSegmentShape &&
          b2Shape_GetType(contact.shapeIdB) != b2_chainSegmentShape)
        return true;
    }
  }
  return false;
}

bool CraftAssembly::had_contact_impulse(bool include_terrain) const {
  std::vector<b2ContactData> contacts;
  for (const auto body : bodies) {
    const int capacity = b2Body_GetContactCapacity(body);
    if (capacity == 0) continue;
    contacts.resize(capacity);
    const int count = b2Body_GetContactData(body, contacts.data(), capacity);
    for (const auto &contact : std::span(contacts).first(count)) {
      if (!include_terrain && (b2Shape_GetType(contact.shapeIdA) == b2_chainSegmentShape ||
                               b2Shape_GetType(contact.shapeIdB) == b2_chainSegmentShape))
        continue;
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
    float gravity_torque_newton_meters{};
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
    const auto count = assembly.part_ids.size();
    if (input.part_masses_kg.size() != count || input.accelerations_m_per_s2.size() != count) {
      throw std::invalid_argument("Each part needs a mass and an acceleration");
    }
    if (assembly.compound()) {
      if (!input.loads.empty()) throw std::logic_error("Loaded craft needs detailed physics");
      const auto body = assembly.bodies.front();
      const auto mass = assembly.compound_mass(input.part_masses_kg);
      const auto center = from_solver(mass.center);
      const double angle = b2Rot_GetAngle(b2Body_GetRotation(body));
      Vec2d force;
      double torque{};
      for (std::size_t i = 0; i < count; ++i) {
        const auto part_force = input.part_masses_kg[i] * input.accelerations_m_per_s2[i];
        force += part_force;
        torque +=
            (assembly.rigid_parts[i].position_meters - center).rotate(angle).cross(part_force);
      }
      bodies.push_back(
          {body,
           mass,
           solver_vector(force),
           {},
           {},
           solver_vector(force / mass.mass),
           solver_scalar(torque / mass.rotationalInertia),
           solver_scalar(torque)}
      );
      return;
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
      const float moment =
          solver_scalar(b2Cross(b2SubPos(point, b2Body_GetWorldCenter(body)), force));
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

  void apply(bool first_step = true, double load_turn = 0) const {
    for (const auto &update : bodies) {
      const auto center = b2Body_GetLocalCenter(update.body);
      if (update.mass.mass != b2Body_GetMass(update.body) ||
          update.mass.rotationalInertia != b2Body_GetRotationalInertia(update.body) ||
          update.mass.center.x != center.x || update.mass.center.y != center.y) {
        b2Body_SetMassData(update.body, update.mass);
      }
    }
    for (const auto &load : loads) {
      if (load.force_newtons.x != 0 || load.force_newtons.y != 0) {
        if (first_step) {
          b2Body_ApplyForce(load.body, load.force_newtons, load.point_meters, true);
        } else {
          // Box2D clears forces after each world step. Reapply the original
          // force and moment about the COM, keeping the prepared inertial direction.
          const auto force = load_turn == 0
                                 ? load.force_newtons
                                 : solver_vector(from_solver(load.force_newtons).rotate(load_turn));
          b2Body_ApplyForceToCenter(load.body, force, true);
          b2Body_ApplyTorque(load.body, load.moment_newton_meters, true);
        }
      }
      if (load.torque_newton_meters != 0) {
        b2Body_ApplyTorque(load.body, load.torque_newton_meters, true);
      }
    }
    for (const auto &update : bodies) {
      b2Body_ApplyForceToCenter(update.body, update.gravity_force_newtons, true);
      if (update.gravity_torque_newton_meters != 0)
        b2Body_ApplyTorque(update.body, update.gravity_torque_newton_meters, true);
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
constexpr double MAX_QUIET_COMPOUND_STEP_SEC = 0.5;
constexpr double MAX_QUIET_COMPOUND_TURN_RAD = 0.004;
// Normal momentum transfer large enough to warrant a new encounter forecast.
constexpr double REFORECAST_SPEED_CHANGE_M_PER_S = 0.05;
std::atomic<int> neighborhood_worlds{};

struct CompoundInterval {
  const AssemblySteps &inputs;
  const world::CoordFrameStep &motion;
  const world::GravityField &gravity;
  const orbit::OriginHierarchy &origins;
  const PhysicsNeighborhood::FrameSample &sample;
  bool allow_analytic_coast;
};

bool arc_pair_clear(
    const orbit::OriginHierarchy &origins,
    const orbit::OrbitPatchSegments &a,
    const orbit::OrbitPatchSegments &b,
    double cursor,
    double end,
    double radius
) {
  const auto separated = [&](double ut) {
    const auto first = a.sample_at(ut, origins);
    const auto second = b.sample_at(ut, origins);
    if (!first || !second) return false;
    const auto shift = origins.offset(second->native_origin_id, first->native_origin_id, ut);
    return (second->state.position + shift.position - first->state.position).length() > radius;
  };
  if (!separated(cursor)) return false;
  while (cursor < end) {
    const auto *first = a.patch_at(cursor);
    const auto *second = b.patch_at(cursor);
    if (!first || !second) return false;
    const auto next = std::min({end, first->end_ut, second->end_ut});
    if (next <= cursor || !separated(next)) return false;
    const auto result = orbit::closest_approaches_in_first_origin(
        origins, first->orbit, second->orbit, cursor, next
    );
    if (result.searched_through != next ||
        std::ranges::any_of(result.encounters, [radius](const auto &encounter) {
          return (encounter.first.position - encounter.second.position).length() <= radius;
        }))
      return false;
    cursor = next;
  }
  return true;
}
} // namespace

struct PhysicsNeighborhood::Solver {
  Solver(world::CollisionRepresentation assembly_type, bool surface) :
      representation(assembly_type), surface_frame(surface) {
    if (assembly_type == world::CollisionRepresentation::rails)
      throw std::invalid_argument("A physics neighborhood cannot use the rails representation");
    auto definition = b2DefaultWorldDef();
    definition.maximumLinearSpeed = static_cast<float>(NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S);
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
    terrain.clear();
    assemblies.clear();
    b2DestroyWorld(world);
    --neighborhood_worlds;
  }

  struct TerrainChain {
    b2BodyId body{};
    std::vector<b2ShapeId> shapes;
    std::vector<ContactShape> contact_shapes;
    std::shared_ptr<const world::TerrainChunk> samples;
    ~TerrainChain() {
      if (b2Body_IsValid(body)) b2DestroyBody(body);
    }
  };

  world::CollisionRepresentation representation;
  bool surface_frame;
  b2WorldId world;
  std::optional<world::BodyId> terrain_body;
  std::map<std::int64_t, std::unique_ptr<TerrainChain>> terrain;
  std::uint64_t terrain_revision{};
  std::map<world::CraftId, std::unique_ptr<CraftAssembly>> assemblies;
  ContactRefinement refinement;
  std::vector<NeighborhoodContactSample> contact_samples;
  std::set<world::CraftId> impacted_craft;
  std::set<world::CraftId> impacted_by_terrain;
  int world_steps{};
  world::ContactRefinementStats contact_stats;

  void advance(
      double begin_ut,
      double duration,
      int substeps,
      const SolverInputs *inputs,
      const CompoundInterval *compound_interval = nullptr,
      double frame_spin = 0,
      std::set<world::CraftId> *changed = nullptr,
      double *stopped_ut = nullptr,
      const AerodynamicSample &aerodynamics = {}
  );
  [[nodiscard]] bool coast(const CompoundInterval &interval, double begin, double end) const;
  [[nodiscard]] SolverInputs sample_gravity(const CompoundInterval &interval, double ut) const;

  const CraftAssembly &assembly(world::CraftId id) const { return *assemblies.at(id); }
};

SolverInputs PhysicsNeighborhood::Solver::sample_gravity(
    const CompoundInterval &interval, double ut
) const {
  SolverInputs batch;
  for (const auto &[id, assembly] : assemblies) {
    AssemblyStep input = interval.inputs.at(id);
    for (std::size_t i = 0; i < input.accelerations_m_per_s2.size(); ++i) {
      const auto part = assembly->part_state(i);
      input.accelerations_m_per_s2[i] = interval.motion.effective_acceleration_m_per_s2(
          ut, {part.pose.position_meters, part.velocity_m_per_s}, interval.gravity
      );
    }
    batch.append(*assembly, input);
  }
  return batch;
}

bool PhysicsNeighborhood::Solver::coast(
    const CompoundInterval &interval, double begin, double end
) const try {
  if (!terrain.empty() || !refinement.timing().pairs.empty()) return false;
  const auto start_frame = interval.sample(begin);
  if (!start_frame) return false;
  const auto end_frame = interval.motion.end();
  struct Arc {
    b2BodyId body;
    double radius;
    orbit::OrbitPatchSegments patches;
    b2Pos position;
    b2Vec2 velocity;
    b2Rot rotation;
    float spin;
  };
  std::vector<Arc> arcs;
  arcs.reserve(assemblies.size());
  for (const auto &[id, assembly] : assemblies) {
    if (assembly->has_touching_contacts()) return false;
    const auto body = assembly->bodies.front();
    const auto center = b2Body_GetLocalCenter(body);
    double radius = 0;
    for (const auto &shape : assembly->contact_shapes.front()) {
      for (int i = 0; i < shape.polygon.count; ++i)
        radius = std::max(
            radius,
            static_cast<double>(
                shape.polygon.radius + b2Length(b2Sub(shape.polygon.vertices[i], center))
            )
        );
    }
    const auto motion = assembly->motion().center_of_mass;
    auto start = start_frame->from_local(interval.origins, motion, start_frame->origin.origin_id);
    auto patches = orbit::build_patches(interval.origins, start, begin, end);
    const auto destination = patches.sample_at(end, interval.origins);
    if (!destination) return false;
    const auto local = end_frame.to_local(
        interval.origins, {end, destination->state, destination->native_origin_id}
    );
    const double inertial_spin =
        b2Body_GetAngularVelocity(body) + start_frame->angular_velocity_rad_per_s;
    const auto angle = b2Rot_GetAngle(b2Body_GetRotation(body)) + start_frame->orientation_rad +
                       (end - begin) * inertial_spin - end_frame.orientation_rad;
    const auto rotation = solver_rotation(angle);
    const auto position = b2Sub(solver_vector(local.position), b2RotateVector(rotation, center));
    for (const auto &other : arcs)
      if (!arc_pair_clear(
              interval.origins, other.patches, patches, begin, end, other.radius + radius
          ))
        return false;
    arcs.push_back(
        {body,
         radius,
         std::move(patches),
         b2ToPos(position),
         solver_vector(local.velocity),
         rotation,
         solver_scalar(inertial_spin - end_frame.angular_velocity_rad_per_s)}
    );
  }
  for (const auto &arc : arcs) {
    b2Body_SetTransform(arc.body, arc.position, arc.rotation);
    b2Body_SetLinearVelocity(arc.body, arc.velocity);
    if (start_frame->angular_velocity_rad_per_s != end_frame.angular_velocity_rad_per_s)
      b2Body_SetAngularVelocity(arc.body, arc.spin);
  }
  return true;
} catch (const std::domain_error &) {
  return false;
} catch (const std::runtime_error &) {
  return false;
} catch (const std::invalid_argument &) {
  return false;
}

void PhysicsNeighborhood::Solver::advance(
    double begin_ut,
    double duration,
    int substeps,
    const SolverInputs *inputs,
    const CompoundInterval *compound_interval,
    double frame_spin,
    std::set<world::CraftId> *changed,
    double *stopped_ut,
    const AerodynamicSample &aerodynamics
) {
  world_steps = 0;
  contact_stats = {};
  contact_samples.clear();
  impacted_craft.clear();
  impacted_by_terrain.clear();
  const bool compound = representation == world::CollisionRepresentation::compound;
  if (!aerodynamics && !compound && assemblies.size() < 2 && terrain.empty()) {
    refinement = {};
    b2World_Step(world, static_cast<float>(duration), substeps);
    world_steps = 1;
    return;
  }

  std::vector<ContactBody> bodies;
  for (const auto &[craft, assembly] : assemblies) {
    for (std::size_t part = 0; part < assembly->bodies.size(); ++part) {
      const auto *input = inputs ? &inputs->bodies[bodies.size()] : nullptr;
      bodies.push_back(
          {assembly->bodies[part],
           craft,
           representation,
           assembly->contact_shapes[part],
           input ? input->acceleration : b2Vec2_zero,
           input ? input->angular_acceleration : 0}
      );
    }
  }
  for (const auto &[index, chain] : terrain)
    bodies.push_back(
        {chain->body, {}, representation, chain->contact_shapes, b2Vec2_zero, 0, true}
    );
  refinement.begin(bodies);
  double elapsed = 0;
  // provisional maximum between air-load samples, pending ascent measurements
  constexpr double aerodynamic_load_sample_interval_sec = 1.0 / 30;
  double window_end = compound || aerodynamics ? 0 : duration;
  int window_calls = 0;
  SolverInputs refreshed;
  while (elapsed < duration) {
    if (elapsed == window_end) {
      if (compound_interval && elapsed > 0) {
        if (compound_interval->allow_analytic_coast &&
            coast(*compound_interval, begin_ut + elapsed, begin_ut + duration))
          break;
        refreshed = sample_gravity(*compound_interval, begin_ut + elapsed);
        inputs = &refreshed;
        for (std::size_t i = 0; i < inputs->bodies.size(); ++i) {
          bodies[i].acceleration = inputs->bodies[i].acceleration;
          bodies[i].angular_acceleration = inputs->bodies[i].angular_acceleration;
        }
      }
      double bound =
          aerodynamics ? aerodynamic_load_sample_interval_sec : MAX_QUIET_COMPOUND_STEP_SEC;

      // The turn bound guards quiet contact; separated craft coast analytically and dynamic contact
      // is bounded by fine stepping. Applying it unconditionally splits every interval into windows
      // that each retry orbital coast certification.
      const bool touching = std::ranges::any_of(assemblies, [](const auto &entry) {
        return entry.second->has_touching_contacts();
      });
      if (touching) {
        for (const auto &body : bodies) {
          const double angular_speed = std::abs(b2Body_GetAngularVelocity(body.body)) +
                                       bound * std::abs(body.angular_acceleration);
          if (angular_speed > 0)
            bound = std::min(bound, MAX_QUIET_COMPOUND_TURN_RAD / angular_speed);
        }
      }
      window_end = std::min(duration, elapsed + bound);
      window_calls = 0;
    }
    const double remaining = window_end - elapsed;
    const double load_turn = -frame_spin * elapsed;
    if (inputs && (aerodynamics || (load_turn != 0 && !inputs->loads.empty()))) {
      for (std::size_t i = 0; i < inputs->bodies.size(); ++i) {
        const auto &update = inputs->bodies[i];
        bodies[i].acceleration = solver_vector(
            (from_solver(update.gravity_force_newtons) + update.force_newtons.rotate(load_turn)) /
            update.mass.mass
        );
        if (aerodynamics) bodies[i].angular_acceleration = update.angular_acceleration;
      }
    }
    if (aerodynamics) {
      std::size_t body_index = 0;
      for (const auto &[id, assembly] : assemblies) {
        for (std::size_t i = 0; i < assembly->part_ids.size(); ++i) {
          const auto part = assembly->part_state(i);
          const auto load = aerodynamics(id, i, part, begin_ut + elapsed);
          const auto index = body_index + (assembly->compound() ? 0 : i);
          auto &target = bodies[index];
          const auto &mass = inputs->bodies[index].mass;
          const auto force = load.force_in_part_newtons.rotate(part.pose.angle_rad);
          const auto point =
              part.pose.position_meters + load.point_in_part_meters.rotate(part.pose.angle_rad);
          const auto center = from_solver(b2ToVec2(b2Body_GetWorldCenter(target.body)));
          const auto torque = (point - center).cross(force) + load.torque_newton_meters;
          if (force != Vec2d{}) {
            b2Body_ApplyForceToCenter(target.body, solver_vector(force), true);
            target.acceleration = b2Add(target.acceleration, solver_vector(force / mass.mass));
          }
          if (torque != 0) {
            b2Body_ApplyTorque(target.body, solver_scalar(torque), true);
            target.angular_acceleration += solver_scalar(torque / mass.rotationalInertia);
          }
        }
        body_index += assembly->bodies.size();
      }
    }
    const double step = refinement.plan(
        bodies,
        remaining,
        substeps,
        ContactRefinement::MAX_WORLD_STEPS - window_calls,
        contact_stats
    );
    if (inputs && world_steps > 0) inputs->apply(false, load_turn);
    b2World_Step(world, static_cast<float>(step), substeps);
    ++world_steps;
    ++window_calls;
    const double start_ut = begin_ut + elapsed;
    elapsed = step == remaining ? window_end : elapsed + step;
    auto sample = refinement.observe(bodies, start_ut, begin_ut + elapsed, step, contact_stats);
    for (const auto &impulse : sample.impulses) {
      impacted_craft.insert(impulse.first.craft);
      impacted_craft.insert(impulse.second.craft);
    }
    if (changed && begin_ut + elapsed > begin_ut && !sample.impulses.empty()) {
      std::map<ContactPair, double> impulses;
      for (const auto &impulse : sample.impulses)
        impulses[{impulse.first.craft, impulse.second.craft}] += impulse.normal_impulse_newton_sec;
      for (const auto &[pair, impulse] : impulses) {
        const auto &quiet = refinement.timing().craft_contact_quiet_sec;
        if (const auto support = quiet.find(pair);
            support != quiet.end() && support->second >= SUPPORT_QUIET_SEC)
          continue;
        const auto mass = [&](world::CraftId id) {
          double total = 0;
          for (const auto body : assemblies.at(id)->bodies)
            total += b2Body_GetMass(body);
          return total;
        };
        if (impulse >=
            std::min(mass(pair.first), mass(pair.second)) * REFORECAST_SPEED_CHANGE_M_PER_S) {
          changed->insert(pair.first);
          changed->insert(pair.second);
        }
      }
    }
    for (const auto &contact : sample.terrain) {
      if (contact.normal_impulse_newton_sec <= 0) continue;
      impacted_by_terrain.insert(contact.part.craft);
      if (changed && contact.first_impact && begin_ut + elapsed > begin_ut)
        changed->insert(contact.part.craft);
    }
    if (!sample.nearby.empty() || !sample.impulses.empty() || !sample.terrain.empty())
      contact_samples.push_back(std::move(sample));
    if (changed && !changed->empty()) {
      *stopped_ut = begin_ut + elapsed;
      break;
    }
  }
}

PhysicsNeighborhood::PhysicsNeighborhood(
    const orbit::OriginHierarchy &origins,
    const world::CoordFrameSnapshot &frame,
    world::CollisionRepresentation representation,
    bool surface_frame
) : frame_(frame), solver_(std::make_unique<Solver>(representation, surface_frame)) {
  (void)origins.origin(frame_.origin.origin_id);
  if (!std::isfinite(frame_.orientation_rad) || !std::isfinite(frame_.angular_velocity_rad_per_s))
    throw std::invalid_argument("A local physics world needs finite frame rotation");
}

PhysicsNeighborhood::~PhysicsNeighborhood() = default;

world::CollisionRepresentation PhysicsNeighborhood::representation() const noexcept {
  return solver_->representation;
}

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
      id,
      make_rails_assembly(
          solver_->world,
          craft,
          center_of_mass,
          frame_,
          colliders,
          weld,
          representation(),
          solver_->surface_frame
      )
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
      assembly.craft,
      make_assembly(
          solver_->world,
          craft,
          states,
          geometry,
          assembly.weld,
          representation(),
          solver_->surface_frame,
          true
      )
  );
}


struct PhysicsNeighborhood::AssemblyReplacement::Pending {
  decltype(Solver::assemblies) assemblies;
};

PhysicsNeighborhood::AssemblyReplacement::AssemblyReplacement(
    PhysicsNeighborhood &neighborhood, world::CraftId original
) : neighborhood_(neighborhood), original_(original), pending_(std::make_unique<Pending>()) {
  if (neighborhood.awaiting_frame_finish_ || !neighborhood.contains(original))
    throw std::logic_error("Assembly replacement requires a committed original");
}

PhysicsNeighborhood::AssemblyReplacement::~AssemblyReplacement() = default;

void PhysicsNeighborhood::AssemblyReplacement::add(
    const craft::Craft &craft,
    const AssemblySnapshot &snapshot,
    std::span<const PartColliders> geometry
) {
  auto &solver = *neighborhood_.solver_;
  const auto id = snapshot.craft;
  if (pending_->assemblies.contains(id) || (id != original_ && solver.assemblies.contains(id)))
    throw std::logic_error("Duplicate replacement assembly");
  const auto installed = geometry.empty() ? craft.part_colliders() : std::vector<PartColliders>{};
  if (geometry.empty()) geometry = installed;
  pending_->assemblies.emplace(
      id,
      make_assembly(
          solver.world,
          craft,
          snapshot.parts,
          geometry,
          snapshot.weld,
          solver.representation,
          solver.surface_frame,
          true
      )
  );
}

void PhysicsNeighborhood::AssemblyReplacement::apply_impulses(std::span<const Impulse> impulses) {
  double requested_kg_m_per_s = 0;
  for (const auto &impulse : impulses)
    requested_kg_m_per_s = std::max(requested_kg_m_per_s, impulse.magnitude_kg_m_per_s);
  if (requested_kg_m_per_s == 0) return;

  struct BodyIncrement {
    b2BodyId body;
    Vec2d velocity_m_per_s;
    double spin_rad_per_s;
    Vec2d linear_per_impulse{};
    double angular_per_impulse{};
  };
  std::map<int, BodyIncrement> increments;
  for (const auto &impulse : impulses) {
    if (impulse.magnitude_kg_m_per_s == 0) continue;
    const auto &assembly = *pending_->assemblies.at(impulse.craft);
    const auto body = assembly.bodies.at(assembly.compound() ? 0 : impulse.part_index);
    const auto entry = increments
                           .try_emplace(
                               body.index1,
                               BodyIncrement{
                                   body,
                                   from_solver(b2Body_GetLinearVelocity(body)),
                                   b2Body_GetAngularVelocity(body)
                               }
                           )
                           .first;
    auto &increment = entry->second;
    const auto center = b2Body_GetWorldCenter(body);
    const auto point = from_solver(solver_vector(impulse.point_meters));
    const Vec2d lever_meters{point.x - center.x, point.y - center.y};
    // normalize before summing so even a request beyond solver precision can be capped
    const auto direction =
        (impulse.magnitude_kg_m_per_s / requested_kg_m_per_s) * impulse.direction;
    increment.linear_per_impulse += direction / b2Body_GetMass(body);
    increment.angular_per_impulse +=
        lever_meters.cross(direction) / b2Body_GetRotationalInertia(body);
  }

  const double speed_cap_m_per_s = b2World_GetMaxLinearSpeed(neighborhood_.solver_->world);
  // Box2D squares angular speed and the integrated rotation in float
  const double spin_cap_rad_per_s = std::sqrt(std::numeric_limits<float>::max() / 2.0);
  const auto fits = [&](double magnitude_kg_m_per_s) {
    return std::ranges::all_of(increments, [&](const auto &entry) {
      const auto &body = entry.second;
      const auto velocity_m_per_s =
          body.velocity_m_per_s + magnitude_kg_m_per_s * body.linear_per_impulse;
      const double spin_rad_per_s =
          body.spin_rad_per_s + magnitude_kg_m_per_s * body.angular_per_impulse;
      return velocity_m_per_s.length() <= speed_cap_m_per_s &&
             std::abs(spin_rad_per_s) <= spin_cap_rad_per_s &&
             b2LengthSquared(solver_vector(velocity_m_per_s)) <=
                 speed_cap_m_per_s * speed_cap_m_per_s;
    });
  };
  // an out-of-budget base velocity must never be clipped by a separation impulse
  if (!fits(0)) return;

  double magnitude_kg_m_per_s = requested_kg_m_per_s;
  for (const auto &[index, body] : increments) {
    const auto linear = body.linear_per_impulse.length();
    const auto angular = std::abs(body.angular_per_impulse);
    if (linear > 0)
      magnitude_kg_m_per_s = std::min(magnitude_kg_m_per_s, 2 * speed_cap_m_per_s / linear);
    if (angular > 0)
      magnitude_kg_m_per_s = std::min(magnitude_kg_m_per_s, 2 * spin_cap_rad_per_s / angular);
  }
  if (!fits(magnitude_kg_m_per_s)) {
    double lower_kg_m_per_s = 0;
    double upper_kg_m_per_s = magnitude_kg_m_per_s;
    for (int i = 0; i < 48; ++i) {
      const double midpoint_kg_m_per_s =
          lower_kg_m_per_s + (upper_kg_m_per_s - lower_kg_m_per_s) / 2;
      if (fits(midpoint_kg_m_per_s)) lower_kg_m_per_s = midpoint_kg_m_per_s;
      else upper_kg_m_per_s = midpoint_kg_m_per_s;
    }
    magnitude_kg_m_per_s = lower_kg_m_per_s;
  }

  // apply the combined increments so the solver cannot cap one side between impulses
  for (const auto &[index, body] : increments) {
    b2Body_SetLinearVelocity(
        body.body,
        solver_vector(body.velocity_m_per_s + magnitude_kg_m_per_s * body.linear_per_impulse)
    );
    b2Body_SetAngularVelocity(
        body.body,
        solver_scalar(body.spin_rad_per_s + magnitude_kg_m_per_s * body.angular_per_impulse)
    );
  }
}

AssemblyMotion PhysicsNeighborhood::AssemblyReplacement::motion(world::CraftId id) const {
  return pending_->assemblies.at(id)->motion(neighborhood_.frame_.angular_velocity_rad_per_s);
}

void PhysicsNeighborhood::AssemblyReplacement::commit(ContactTiming timing) noexcept {
  auto &solver = *neighborhood_.solver_;
  solver.assemblies.erase(original_);
  solver.assemblies.merge(pending_->assemblies);
  solver.refinement.remove(original_);
  neighborhood_.inherit_contact_timing(std::move(timing));
}

bool PhysicsNeighborhood::has_terrain() const noexcept {
  return !solver_->terrain.empty();
}

std::optional<world::BodyId> PhysicsNeighborhood::terrain_body() const noexcept {
  return solver_->terrain_body;
}

std::vector<TerrainSegment> PhysicsNeighborhood::terrain_segments() const {
  std::vector<TerrainSegment> result;
  for (const auto &[index, chain] : solver_->terrain) {
    const auto transform = b2Body_GetTransform(chain->body);
    for (std::size_t i = 0; i < chain->shapes.size(); ++i) {
      const auto segment = b2Shape_GetChainSegment(chain->shapes[i]).segment;
      result.push_back(
          {{*solver_->terrain_body, chain->samples->first_segment + static_cast<std::int64_t>(i)},
           from_solver(b2ToVec2(b2TransformWorldPoint(transform, segment.point1))),
           from_solver(b2ToVec2(b2TransformWorldPoint(transform, segment.point2)))}
      );
    }
  }
  return result;
}

void PhysicsNeighborhood::prepare_terrain(
    world::BodyId body,
    world::TerrainProfile &profile,
    std::span<const world::TerrainInterval> install,
    std::span<const world::TerrainInterval> retain
) {
  if (awaiting_frame_finish_) throw std::logic_error("Terrain requires a committed physics frame");
  if (solver_->terrain_body && *solver_->terrain_body != body)
    throw std::invalid_argument("Terrain must match the neighborhood body");
  constexpr double circumference_rad = 2 * std::numbers::pi;
  constexpr std::int64_t max_chunks_per_footprint = 64;
  const auto sample_count = profile.sample_count();
  const auto segment_angle_rad = circumference_rad / sample_count;
  const auto chunk_count = profile.chunk_count();
  const auto wrap = [](std::int64_t index, std::int64_t count) {
    const auto remainder = index % count;
    return remainder < 0 ? remainder + count : remainder;
  };
  const auto terrain_chunks = [&](std::span<const world::TerrainInterval> intervals) {
    std::set<std::int64_t> chunks;
    for (const auto &interval : intervals) {
      const auto length_rad = interval.end_rad - interval.begin_rad;
      if (!std::isfinite(interval.begin_rad) || !std::isfinite(length_rad) || length_rad < 0)
        throw std::invalid_argument("Invalid terrain coverage interval");
      const auto start_rad = std::remainder(interval.begin_rad, circumference_rad);
      const auto first_segment =
          static_cast<std::int64_t>(std::floor(start_rad / segment_angle_rad));
      const auto segment_count =
          static_cast<std::int64_t>(
              std::ceil(std::min(length_rad, circumference_rad) / segment_angle_rad)
          ) +
          2;
      if (segment_count > max_chunks_per_footprint * world::TerrainProfile::segments_per_chunk)
        throw std::domain_error("Terrain footprint exceeds the neighborhood coverage budget");
      const auto last_segment = first_segment + segment_count;
      for (auto index = first_segment; index < last_segment;) {
        const auto segment = wrap(index, sample_count);
        const auto chunk = segment / world::TerrainProfile::segments_per_chunk;
        chunks.insert(chunk);
        const auto next_segment =
            std::min(sample_count, (chunk + 1) * world::TerrainProfile::segments_per_chunk);
        index += next_segment - segment;
      }
    }
    return chunks;
  };
  const auto needed = terrain_chunks(install);
  auto retained = terrain_chunks(retain);
  retained.insert(needed.begin(), needed.end());
  for (const auto &[index, chain] : solver_->terrain) {
    if (b2Body_GetContactCapacity(chain->body) == 0) continue;
    b2ContactData contact;
    if (b2Body_GetContactData(chain->body, &contact, 1) > 0) {
      retained.insert(index);
      retained.insert(wrap(index - 1, chunk_count));
      retained.insert(wrap(index + 1, chunk_count));
    }
  }
  const auto local_origin_meters = frame_.origin_offset_meters.rotate(-frame_.orientation_rad);
  std::map<std::int64_t, std::unique_ptr<Solver::TerrainChain>> staged;
  auto material = b2DefaultSurfaceMaterial();
  material.friction = TERRAIN_FRICTION;
  material.restitution = TERRAIN_RESTITUTION;
  for (const auto index : needed) {
    if (solver_->terrain.contains(index)) continue;
    const auto samples = profile.chunk(index);
    const auto vertex = [&](std::size_t offset) {
      const auto segment = samples->first_segment - 1 + static_cast<std::int64_t>(offset);
      const auto angle_rad =
          circumference_rad * (static_cast<double>(wrap(segment, sample_count)) / sample_count);
      return (profile.radius_m() + samples->elevations[offset]) *
             Vec2d{std::cos(angle_rad), std::sin(angle_rad)};
    };
    const auto anchor_meters = vertex(1);
    std::vector<b2Vec2> vertices;
    vertices.reserve(samples->elevations.size());
    for (std::size_t i = 0; i < samples->elevations.size(); ++i) {
      vertices.push_back(solver_vector(vertex(i) - anchor_meters));
      if (i > 0 &&
          b2DistanceSquared(vertices[i], vertices[i - 1]) <= B2_LINEAR_SLOP * B2_LINEAR_SLOP)
        throw std::domain_error("Terrain segments are too short for the physics solver");
    }
    auto chain = std::make_unique<Solver::TerrainChain>();
    auto body_definition = b2DefaultBodyDef();
    body_definition.position = b2ToPos(solver_vector(anchor_meters - local_origin_meters));
    chain->body = b2CreateBody(solver_->world, &body_definition);
    if (!b2Body_IsValid(chain->body)) throw std::domain_error("Cannot allocate a terrain body");
    auto definition = b2DefaultChainDef();
    definition.points = vertices.data() + 1;
    definition.pointCount = static_cast<int>(vertices.size() - 2);
    definition.ghost1 = vertices.front();
    definition.ghost2 = vertices.back();
    definition.materials = &material;
    definition.materialCount = 1;
    const auto chain_id = b2CreateChain(chain->body, &definition);
    if (!b2Chain_IsValid(chain_id)) throw std::domain_error("Cannot allocate a terrain chain");
    const auto count = b2Chain_GetSegmentCount(chain_id);
    if (count != definition.pointCount - 1)
      throw std::domain_error("Terrain chain does not cover its canonical segments");
    chain->shapes.resize(count);
    if (b2Chain_GetSegments(chain_id, chain->shapes.data(), count) != count)
      throw std::domain_error("Terrain chain segment associations are incomplete");
    chain->samples = samples;
    chain->contact_shapes.reserve(chain->shapes.size());
    for (std::size_t i = 0; i < chain->shapes.size(); ++i) {
      const auto id = chain->shapes[i];
      const auto segment = b2Shape_GetChainSegment(id);
      b2Polygon polygon{};
      polygon.count = 2;
      polygon.vertices[0] = segment.segment.point1;
      polygon.vertices[1] = segment.segment.point2;
      chain->contact_shapes.push_back(
          {polygon,
           b2MakeProxy(polygon.vertices, polygon.count, 0),
           std::max(b2Length(polygon.vertices[0]), b2Length(polygon.vertices[1])),
           segment,
           world::TerrainSegmentId{body, samples->first_segment + static_cast<std::int64_t>(i)},
           id}
      );
    }
    staged.emplace(index, std::move(chain));
  }
  const auto removed = std::erase_if(solver_->terrain, [&](const auto &item) {
    return !retained.contains(item.first);
  });
  if (removed || !staged.empty()) ++solver_->terrain_revision;
  solver_->terrain.merge(staged);
  if (solver_->terrain.empty()) solver_->terrain_body.reset();
  else solver_->terrain_body = body;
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
  std::erase_if(timing.terrain_contacts, [&](const auto &contact) {
    return !contains(contact.craft);
  });
  std::erase_if(timing.terrain_episodes, [&](const auto &entry) {
    return !contains(entry.first.first);
  });
  std::erase_if(timing.craft_contact_quiet_sec, [&](const auto &entry) {
    return !contains(entry.first.first) || !contains(entry.first.second);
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
  return solver_->assembly(id).motion(frame_.angular_velocity_rad_per_s);
}

bool PhysicsNeighborhood::has_touching_contacts(world::CraftId id, bool include_terrain) const {
  return solver_->assembly(id).has_touching_contacts(include_terrain);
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

bool PhysicsNeighborhood::has_sustained_support(world::CraftId id) const {
  const auto &timing = solver_->refinement.timing();
  return std::ranges::any_of(
             timing.terrain_episodes,
             [&](const auto &entry) {
               return entry.first.first == id && entry.second.quiet_sec >= SUPPORT_QUIET_SEC;
             }
         ) ||
         std::ranges::any_of(timing.craft_contact_quiet_sec, [&](const auto &entry) {
           const auto &[pair, quiet_sec] = entry;
           return (pair.first == id || pair.second == id) && quiet_sec >= SUPPORT_QUIET_SEC;
         });
}

bool PhysicsNeighborhood::had_contact_impulse(world::CraftId id, bool include_terrain) const {
  const auto &assembly = solver_->assembly(id);
  return solver_->impacted_craft.contains(id) ||
         (include_terrain && solver_->impacted_by_terrain.contains(id)) ||
         assembly.had_contact_impulse(include_terrain);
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

bool PhysicsNeighborhood::synchronize_part_masses(
    world::CraftId id, std::span<const double> masses
) {
  auto &assembly = *solver_->assemblies.at(id);
  if (masses.size() != assembly.part_ids.size())
    throw std::invalid_argument("Each part needs a committed mass");
  if (assembly.compound()) {
    if (std::ranges::equal(assembly.part_masses_kg, masses)) return false;
    const auto mass = assembly.compound_mass(masses);
    assembly.part_masses_kg.assign(masses.begin(), masses.end());
    b2Body_SetMassData(assembly.bodies.front(), mass);
    return true;
  }

  std::vector<std::pair<b2BodyId, b2MassData>> changed;
  for (std::size_t i = 0; i < masses.size(); ++i) {
    const auto body = assembly.bodies[i];
    const auto mass = solver_scalar(masses[i]);
    if (mass != b2Body_GetMass(body))
      changed.emplace_back(body, part_mass_data(mass, assembly.part_inertia_per_mass_m2[i]));
  }
  for (const auto &[body, mass] : changed)
    b2Body_SetMassData(body, mass);
  return !changed.empty();
}

double PhysicsNeighborhood::part_mass_kg(world::CraftId id, std::size_t part_index) const {
  const auto &assembly = solver_->assembly(id);
  return assembly.compound() ? assembly.part_masses_kg.at(part_index)
                             : b2Body_GetMass(assembly.bodies.at(part_index));
}

double PhysicsNeighborhood::part_inertia_kg_m2(world::CraftId id, std::size_t part_index) const {
  const auto &assembly = solver_->assembly(id);
  return assembly.compound()
             ? part_mass_kg(id, part_index) * assembly.part_inertia_per_mass_m2.at(part_index)
             : b2Body_GetRotationalInertia(assembly.bodies.at(part_index));
}

void PhysicsNeighborhood::set_bullet_for_terrain_benchmark(world::CraftId id, bool bullet) {
  for (const auto body : solver_->assembly(id).bodies) {
    b2Body_SetBullet(body, bullet);
    if (b2Body_IsBullet(body) != bullet)
      throw std::logic_error("Terrain benchmark could not set the Box2D bullet flag");
  }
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
  const auto &assembly = solver_->assembly(id);
  const auto body = assembly.compound() ? assembly.bodies.front() : assembly.bodies.at(part_index);
  const auto point =
      assembly.compound() ? assembly.rigid_parts.at(part_index).position_meters : Vec2d{};
  b2Body_ApplyLinearImpulse(
      body,
      solver_vector(impulse_newton_sec),
      b2Body_GetWorldPoint(body, solver_vector(point)),
      true
  );
}

void PhysicsNeighborhood::apply_impulse_at_point(
    world::CraftId id, std::size_t part_index, Vec2d point_meters, Vec2d impulse_newton_sec
) {
  const auto &assembly = solver_->assembly(id);
  const auto body = assembly.compound() ? assembly.bodies.front() : assembly.bodies.at(part_index);
  b2Body_ApplyLinearImpulse(
      body, solver_vector(impulse_newton_sec), solver_vector(point_meters), true
  );
}

bool PhysicsNeighborhood::rigid_increment_within_cap(
    world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
) const {
  if (!is_finite(delta_velocity_m_per_s) || !std::isfinite(delta_spin_rad_per_s)) return false;
  const auto &assembly = solver_->assembly(id);
  const auto center = assembly.motion().center_of_mass.position;
  for (const auto body : assembly.bodies) {
    const auto body_center = from_solver(b2ToVec2(b2Body_GetWorldCenter(body)));
    const auto predicted = from_solver(b2Body_GetLinearVelocity(body)) + delta_velocity_m_per_s +
                           delta_spin_rad_per_s * (body_center - center).perpendicular();
    const double spin = b2Body_GetAngularVelocity(body) + delta_spin_rad_per_s;
    if (!is_finite(predicted) || !std::isfinite(spin) ||
        std::abs(spin) > std::numeric_limits<float>::max() ||
        predicted.length() > NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S)
      return false;
    const auto rounded = solver_vector(predicted);
    const double cap = NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S;
    if (from_solver(rounded).length() > cap || b2LengthSquared(rounded) > cap * cap) return false;
  }
  return true;
}

struct PhysicsNeighborhood::RigidIncrement::Targets {
  struct BodyVelocity {
    b2BodyId body;
    b2Vec2 velocity;
    float spin;
  };
  std::vector<BodyVelocity> bodies;
  std::set<world::CraftId>::node_type impacted;
};

PhysicsNeighborhood::RigidIncrement::RigidIncrement(std::unique_ptr<Targets> targets) :
    targets_(std::move(targets)) {}
PhysicsNeighborhood::RigidIncrement::RigidIncrement(RigidIncrement &&) noexcept = default;
PhysicsNeighborhood::RigidIncrement::~RigidIncrement() = default;

std::optional<PhysicsNeighborhood::RigidIncrement> PhysicsNeighborhood::prepare_rigid_increment(
    world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
) {
  if (awaiting_frame_finish_) throw std::logic_error("Finish the preceding physics frame step");
  if (delta_velocity_m_per_s == Vec2d{} && delta_spin_rad_per_s == 0)
    return RigidIncrement{nullptr};
  if (!rigid_increment_within_cap(id, delta_velocity_m_per_s, delta_spin_rad_per_s)) return {};
  const auto &assembly = solver_->assembly(id);
  const auto center = assembly.motion().center_of_mass.position;
  auto targets = std::make_unique<RigidIncrement::Targets>();
  targets->bodies.reserve(assembly.bodies.size());
  for (const auto body : assembly.bodies) {
    const auto body_center = from_solver(b2ToVec2(b2Body_GetWorldCenter(body)));
    targets->bodies.push_back(
        {body,
         solver_vector(
             from_solver(b2Body_GetLinearVelocity(body)) + delta_velocity_m_per_s +
             delta_spin_rad_per_s * (body_center - center).perpendicular()
         ),
         solver_scalar(b2Body_GetAngularVelocity(body) + delta_spin_rad_per_s)}
    );
  }
  if (!solver_->impacted_craft.contains(id)) {
    std::set<world::CraftId> impacted{id};
    targets->impacted = impacted.extract(impacted.begin());
  }
  return RigidIncrement{std::move(targets)};
}

void PhysicsNeighborhood::apply_rigid_increment(RigidIncrement increment) noexcept {
  if (!increment.targets_) return;
  solver_->impacted_craft.insert(std::move(increment.targets_->impacted));
  for (const auto &target : increment.targets_->bodies) {
    b2Body_SetLinearVelocity(target.body, target.velocity);
    b2Body_SetAngularVelocity(target.body, target.spin);
  }
}

void PhysicsNeighborhood::apply_rigid_increment(
    world::CraftId id, Vec2d delta_velocity_m_per_s, double delta_spin_rad_per_s
) {
  auto increment = prepare_rigid_increment(id, delta_velocity_m_per_s, delta_spin_rad_per_s);
  if (!increment)
    throw std::domain_error("Rigid increment exceeds the neighborhood velocity range");
  apply_rigid_increment(std::move(*increment));
}

void PhysicsNeighborhood::step(double dt_sec, int substeps) {
  if (frame_.angular_velocity_rad_per_s != 0)
    throw std::logic_error("A rotating neighborhood needs a sampled frame interval");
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
  if (frame_.angular_velocity_rad_per_s != 0)
    throw std::logic_error("A rotating neighborhood needs a sampled frame interval");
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
  const auto &assembly = solver_->assembly(id);
  std::vector<Vec2d> accelerations;
  accelerations.reserve(assembly.part_ids.size());
  for (std::size_t i = 0; i < assembly.part_ids.size(); ++i) {
    const auto part = assembly.part_state(i);
    const orbit::StateVectors state{part.pose.position_meters, part.velocity_m_per_s};
    accelerations.push_back(
        motion.effective_acceleration_m_per_s2(begin.origin.epoch, state, gravity)
    );
  }
  return accelerations;
}

Vec2d PhysicsNeighborhood::recenter_offset(double threshold_meters) const {
  Vec2d lo{}, hi{};
  bool first = true;
  bool outside = false;
  for (const auto &[id, assembly] : solver_->assemblies) {
    for (std::size_t i = 0; i < assembly->part_ids.size(); ++i) {
      const auto p = assembly->part_state(i).pose.position_meters;
      outside |= p.dot(p) > threshold_meters * threshold_meters;
      if (first) {
        lo = hi = p;
        first = false;
      } else {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
      }
    }
  }
  const auto center = (lo + hi) * 0.5;
  // A group wider than the precision envelope can still be centered. Use
  // center drift for such a group to avoid rebasing every step at its ends.
  if (outside && ((hi - lo).length() <= 2 * threshold_meters || center.length() > threshold_meters))
    return center;
  return {};
}

std::set<world::CraftId> PhysicsNeighborhood::step_in_frame(
    const AssemblySteps &inputs,
    const world::CoordFrameSnapshot &end,
    const FrameSample &sample,
    int substeps,
    bool stop_at_impulse,
    const AerodynamicSample &aerodynamics
) {
  if (!std::isfinite(end.orientation_rad) || !std::isfinite(end.angular_velocity_rad_per_s))
    throw std::invalid_argument("Frame step requires finite rotation");
  std::set<world::CraftId> changed;
  double stopped_ut = end.origin.epoch;
  solve(
      inputs,
      end.origin.epoch - frame_.origin.epoch,
      substeps,
      stop_at_impulse ? &changed : nullptr,
      &stopped_ut,
      aerodynamics
  );
  frame_ = stopped_ut < end.origin.epoch ? sample(stopped_ut).value() : end;
  awaiting_frame_finish_ = true;
  return changed;
}

struct PhysicsNeighborhood::Rollback::State {
  world::CoordFrameSnapshot frame;
  std::vector<std::uint8_t> image;
  std::vector<std::pair<b2ShapeId, void *>> shape_data;
  ContactRefinement refinement;
  std::uint64_t terrain_revision;
  const Solver *owner;
};

PhysicsNeighborhood::Rollback::Rollback(std::unique_ptr<State> state) : state_(std::move(state)) {}
PhysicsNeighborhood::Rollback::Rollback(Rollback &&) noexcept = default;
PhysicsNeighborhood::Rollback::~Rollback() = default;

PhysicsNeighborhood::Rollback PhysicsNeighborhood::save_for_rollback() const {
  assert(!awaiting_frame_finish_);
  auto state = std::make_unique<Rollback::State>();
  state->frame = frame_;
  state->refinement = solver_->refinement;
  state->terrain_revision = solver_->terrain_revision;
  state->owner = solver_.get();
  const int needed = b2World_GetSnapshot(solver_->world, nullptr, 0);
  if (needed <= 0) throw std::runtime_error("Could not snapshot a physics world between steps");
  state->image.resize(needed);
  if (b2World_GetSnapshot(solver_->world, state->image.data(), needed) != needed)
    throw std::runtime_error("Physics world changed while saving its state");
  std::vector<b2ShapeId> shapes;
  for (const auto &[id, assembly] : solver_->assemblies) {
    for (const auto body : assembly->bodies) {
      shapes.resize(b2Body_GetShapeCount(body));
      const auto count = b2Body_GetShapes(body, shapes.data(), static_cast<int>(shapes.size()));
      for (const auto shape : std::span(shapes).first(count))
        state->shape_data.emplace_back(shape, b2Shape_GetUserData(shape));
    }
  }
  return Rollback(std::move(state));
}

void PhysicsNeighborhood::restore(const Rollback &saved) {
  auto &state = *saved.state_;
  if (state.owner != solver_.get() || state.terrain_revision != solver_->terrain_revision)
    throw std::logic_error("Cannot restore a snapshot across a committed terrain change");
  if (!b2World_RestoreFromSnapshot(
          solver_->world, state.image.data(), static_cast<int>(state.image.size())
      ))
    throw std::runtime_error("Could not restore a physics world snapshot");
  // Box2D snapshots retain contact caches and shape IDs but clear host pointers.
  for (const auto &[shape, data] : state.shape_data)
    b2Shape_SetUserData(shape, data);
  // the snapshot preserves chain and shape ids, so the canonical segment
  // associations stay valid without restoring a host pointer on each edge
  solver_->refinement = state.refinement;
  solver_->contact_samples.clear();
  solver_->impacted_craft.clear();
  solver_->impacted_by_terrain.clear();
  solver_->contact_stats = {};
  solver_->world_steps = 0;
  frame_ = state.frame;
  awaiting_frame_finish_ = false;
}

std::set<world::CraftId> PhysicsNeighborhood::step_compound(
    const AssemblySteps &inputs,
    const world::CoordFrameStep &motion,
    const world::GravityField &gravity,
    const orbit::OriginHierarchy &origins,
    const FrameSample &sample,
    int substeps,
    bool stop_at_impulse,
    bool allow_analytic_coast,
    const AerodynamicSample &aerodynamics
) {
  assert(representation() == world::CollisionRepresentation::compound && !awaiting_frame_finish_);
  const auto end = motion.end();
  const auto duration = end.origin.epoch - frame_.origin.epoch;
  checked_step_duration(duration, substeps);
  std::set<world::CraftId> reforecast;
  double stopped_ut = end.origin.epoch;
  const CompoundInterval interval{
      inputs, motion, gravity, origins, sample, allow_analytic_coast && !aerodynamics
  };
  auto batch = solver_->sample_gravity(interval, frame_.origin.epoch);
  for (auto &[id, assembly] : solver_->assemblies)
    assembly->part_masses_kg = inputs.at(id).part_masses_kg;
  batch.apply();
  solver_->advance(
      frame_.origin.epoch,
      duration,
      substeps,
      &batch,
      &interval,
      0,
      stop_at_impulse ? &reforecast : nullptr,
      &stopped_ut,
      aerodynamics
  );
  frame_ = stopped_ut < end.origin.epoch ? sample(stopped_ut).value() : end;
  awaiting_frame_finish_ = true;
  return reforecast;
}

void PhysicsNeighborhood::synchronize_compound(
    const AssemblySteps &inputs,
    const world::CoordFrameSnapshot &end,
    const std::map<world::CraftId, world::CoordState> &states
) {
  assert(representation() == world::CollisionRepresentation::compound && !awaiting_frame_finish_);
  struct Target {
    CraftAssembly *assembly;
    b2MassData mass;
    b2Pos position;
    b2Rot rotation;
    b2Vec2 velocity;
    float spin;
  };
  std::vector<Target> targets;
  targets.reserve(inputs.size());
  for (auto &[id, assembly] : solver_->assemblies) {
    const auto mass = assembly->compound_mass(inputs.at(id).part_masses_kg);
    const auto &state = states.at(id);
    const auto rotation = solver_rotation(state.pose.angle_rad);
    const auto offset = b2RotateVector(rotation, mass.center);
    targets.push_back(
        {assembly.get(),
         mass,
         b2ToPos(b2Sub(solver_vector(state.pose.position_meters), offset)),
         rotation,
         solver_vector(state.velocity_m_per_s),
         solver_scalar(state.angular_velocity_rad_per_s)}
    );
  }
  std::size_t index = 0;
  for (const auto &[id, input] : inputs) {
    const auto &target = targets.at(index++);
    auto &assembly = *target.assembly;
    const auto body = assembly.bodies.front();
    assembly.part_masses_kg = input.part_masses_kg;
    b2Body_SetMassData(body, target.mass);
    b2Body_SetTransform(body, target.position, target.rotation);
    b2Body_SetLinearVelocity(body, target.velocity);
    b2Body_SetAngularVelocity(body, target.spin);
  }
  solver_->world_steps = 0;
  solver_->contact_stats = {};
  solver_->contact_samples.clear();
  solver_->impacted_craft.clear();
  solver_->impacted_by_terrain.clear();
  frame_ = end;
  awaiting_frame_finish_ = true;
}

void PhysicsNeighborhood::finish_frame_step(const world::CoordFrameStep &step) {
  const auto end = step.end();
  if (!awaiting_frame_finish_) throw std::logic_error("No solved frame step to finish");
  if (end.origin.epoch != frame_.origin.epoch)
    throw std::invalid_argument("Rebase must preserve the solver time");
  if (const auto rebase = step.rebase()) {
    struct RebasedBody {
      b2BodyId body;
      b2Pos position;
      b2Rot rotation;
      b2Vec2 velocity;
      float spin;
    };
    std::vector<RebasedBody> rebased;
    for (const auto &[id, assembly] : solver_->assemblies) {
      for (const auto body : assembly->bodies) {
        const auto position = from_solver(b2ToVec2(b2Body_GetPosition(body)));
        const auto rotation = b2Body_GetRotation(body);
        const auto pose = rebase->transform_pose({position, b2Rot_GetAngle(rotation)});
        const auto state = rebase->transform_state(
            {{from_solver(b2ToVec2(b2Body_GetWorldCenter(body))), 0},
             from_solver(b2Body_GetLinearVelocity(body)),
             b2Body_GetAngularVelocity(body)}
        );
        rebased.push_back(
            {body,
             b2ToPos(solver_vector(pose.position_meters)),
             end.orientation_rad == frame_.orientation_rad ? rotation
                                                           : solver_rotation(pose.angle_rad),
             solver_vector(state.velocity_m_per_s),
             solver_scalar(state.angular_velocity_rad_per_s)}
        );
      }
    }
    for (const auto &[index, chain] : solver_->terrain) {
      const auto pose = rebase->transform_pose(
          {from_solver(b2ToVec2(b2Body_GetPosition(chain->body))),
           b2Rot_GetAngle(b2Body_GetRotation(chain->body))}
      );
      b2Body_SetTransform(
          chain->body, b2ToPos(solver_vector(pose.position_meters)), solver_rotation(pose.angle_rad)
      );
    }
    for (const auto &state : rebased) {
      b2Body_SetTransform(state.body, state.position, state.rotation);
      b2Body_SetLinearVelocity(state.body, state.velocity);
      if (end.angular_velocity_rad_per_s != frame_.angular_velocity_rad_per_s)
        b2Body_SetAngularVelocity(state.body, state.spin);
    }
  }
  frame_ = end;
  awaiting_frame_finish_ = false;
}

void PhysicsNeighborhood::align_shadow(
    const craft::Craft &craft, const orbit::OrbitState &center_of_mass
) {
  const auto id = static_cast<world::CraftId>(craft.runtime_id());
  const auto &assembly = solver_->assembly(id);
  const auto &bodies = assembly.bodies;
  if (assembly.compound()) {
    const auto body = bodies.front();
    const auto state = craft.sample_parts(center_of_mass, frame_).front();
    const auto angle = state.pose.angle_rad - assembly.rigid_parts.front().angle_rad;
    const auto rotation = solver_rotation(angle);
    const auto offset = assembly.rigid_parts.front().position_meters.rotate(angle);
    const auto center_offset = from_solver(b2Body_GetLocalCenter(body)).rotate(angle) - offset;
    b2Body_SetTransform(
        body, b2ToPos(solver_vector(state.pose.position_meters - offset)), rotation
    );
    b2Body_SetLinearVelocity(
        body,
        solver_vector(
            state.velocity_m_per_s +
            state.angular_velocity_rad_per_s * center_offset.perpendicular()
        )
    );
    b2Body_SetAngularVelocity(body, solver_scalar(state.angular_velocity_rad_per_s));
    return;
  }
  const auto states = craft.sample_parts(center_of_mass, frame_);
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
  slot = make_rails_assembly(
      solver_->world,
      craft,
      center_of_mass,
      frame_,
      colliders,
      weld,
      representation(),
      solver_->surface_frame
  );
}

void PhysicsNeighborhood::solve(
    const AssemblySteps &inputs,
    double dt_sec,
    int substeps,
    std::set<world::CraftId> *changed,
    double *stopped_ut,
    const AerodynamicSample &aerodynamics
) {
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
  for (auto &[id, assembly] : solver_->assemblies) {
    if (assembly->compound()) assembly->part_masses_kg = inputs.at(id).part_masses_kg;
  }
  batch.apply();
  solver_->advance(
      frame_.origin.epoch,
      dt_sec,
      substeps,
      &batch,
      nullptr,
      frame_.angular_velocity_rad_per_s,
      changed,
      stopped_ut,
      aerodynamics
  );
}

} // namespace flop::physics
