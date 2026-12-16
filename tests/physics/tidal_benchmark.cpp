#include <algorithm>
#include <array>
#include <box2d/box2d.h>
#include <box2d/math_functions.h>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string_view>

namespace {

using Clock = std::chrono::steady_clock;
using Duration = std::chrono::duration<double>;
constexpr double nominal = 1.0 / 60;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
constexpr double clear_threshold = 0.0001;
constexpr double orbit_radius = 3.2e6;
constexpr double mean_motion_squared =
    9.8 * 3e6 * 3e6 / (orbit_radius * orbit_radius * orbit_radius);

enum class Motion { converge, separate, compress, reverse, rotate, chain };
enum class Strategy { fixed, alternating, analytic, analytic_approach };

struct Case {
  std::string_view name;
  Motion motion;
  double acceleration;
  double duration;
};

struct Configuration {
  double interval;
  int substeps;
  Strategy strategy = Strategy::fixed;
  bool reset_warm_start = false;
};

constexpr double approach_gap = 0.1;
constexpr double departure_gap = 0.0005;
constexpr double departure_speed = 0.0002;
constexpr double spin = 0.04;

using Hull = std::array<b2Polygon, 2>;

Hull hull(Motion motion, int index) {
  if (motion == Motion::rotate && index == 1) {
    return {
        b2MakeOffsetBox(0.12f, 0.2f, {-0.85f, 0.70f}, b2Rot_identity),
        b2MakeOffsetBox(0.12f, 0.2f, {0.85f, 0.86f}, b2Rot_identity),
    };
  }
  return {
      b2MakeOffsetBox(0.5f, 0.5f, {-0.5f, 0}, b2Rot_identity),
      b2MakeOffsetBox(0.5f, 0.5f, {0.5f, 0}, b2Rot_identity),
  };
}

// Largest signed separating-axis gap. At contact this crosses zero even for corner/face pairs.
double gap(const b2Polygon &a, b2WorldTransform ta, const b2Polygon &b, b2WorldTransform tb) {
  const auto face_gap =
      [](const b2Polygon &from, b2WorldTransform tf, const b2Polygon &to, b2WorldTransform tt) {
        double widest = -std::numeric_limits<double>::infinity();
        const auto transform = b2InvMulWorldTransforms(tf, tt);
        for (int face = 0; face < from.count; ++face) {
          double nearest = std::numeric_limits<double>::infinity();
          for (int vertex = 0; vertex < to.count; ++vertex) {
            const auto offset =
                b2Sub(b2TransformPoint(transform, to.vertices[vertex]), from.vertices[face]);
            nearest = std::min(nearest, double(b2Dot(from.normals[face], offset)));
          }
          widest = std::max(widest, nearest);
        }
        return widest;
      };
  return std::max(face_gap(a, ta, b, tb), face_gap(b, tb, a, ta));
}

struct World {
  b2WorldId world;
  std::array<b2BodyId, 3> bodies{};
  std::array<Hull, 3> hulls{};
  std::array<std::array<b2ShapeId, 2>, 3> shapes{};
  int count;

  explicit World(Case scenario) : count(scenario.motion == Motion::chain ? 3 : 2) {
    auto world_def = b2DefaultWorldDef();
    world_def.gravity = {};
    world_def.enableSleep = false;
    world = b2CreateWorld(&world_def);

    for (int i = 0; i < count; ++i) {
      auto body_def = b2DefaultBodyDef();
      body_def.type = b2_dynamicBody;
      double spacing = 2;
      if (scenario.motion == Motion::converge) spacing += approach_gap;
      if (scenario.motion == Motion::separate) spacing += departure_gap;
      if (scenario.motion == Motion::rotate) spacing = 0;
      const double offset = weight(i);
      body_def.position.x = static_cast<decltype(b2Pos::x)>(spacing * offset);
      if (scenario.motion == Motion::separate) {
        body_def.linearVelocity.x = float(departure_speed * offset);
      }
      if (scenario.motion == Motion::rotate && i == 0) body_def.angularVelocity = float(spin);

      bodies[i] = b2CreateBody(world, &body_def);
      hulls[i] = hull(scenario.motion, i);
      auto shape_def = b2DefaultShapeDef();
      shape_def.density = 500;
      shape_def.material.friction = 0;
      for (int part = 0; part < 2; ++part) {
        shapes[i][part] = b2CreatePolygonShape(bodies[i], &shape_def, &hulls[i][part]);
      }
      // Mass properties represent the complete craft, including components outside these colliders.
      b2Body_SetMassData(bodies[i], {1000, {}, 1000.0f * 5 / 12});
    }
  }

  ~World() { b2DestroyWorld(world); }
  World(const World &) = delete;
  World &operator=(const World &) = delete;

  double weight(int i) const { return i - 0.5 * (count - 1); }
};

double acceleration(Case scenario, double time, double dt) {
  if (scenario.motion != Motion::reverse) return scenario.acceleration;
  // Along the initial tangential line, n²[3 sin²(nt) - 1]. Average over each outer step.
  const double half_phase = std::sqrt(mean_motion_squared) * dt;
  const double phase = std::sqrt(mean_motion_squared) * (2 * time + dt);
  return scenario.acceleration * (0.5 - 1.5 * std::cos(phase) * std::sin(half_phase) / half_phase);
}

struct Sample {
  double clearance = std::numeric_limits<double>::infinity();
  double event_clearance = std::numeric_limits<double>::infinity();
  double kinetic = 0;
  double energy = 0;
  bool impulse = false;
  bool event_impulse = false;
  bool all_links_loaded = true;
  std::array<b2WorldTransform, 3> poses{};
  std::array<b2Vec2, 3> velocities{};
  std::array<float, 3> spins{};
};

Sample sample(const World &world, Case scenario) {
  Sample result;
  for (int i = 0; i < world.count; ++i) {
    const auto body = world.bodies[i];
    result.poses[i] = b2Body_GetTransform(body);
    result.velocities[i] = b2Body_GetLinearVelocity(body);
    result.spins[i] = b2Body_GetAngularVelocity(body);
    result.kinetic += 0.5 * (b2Body_GetMass(body) * b2LengthSquared(result.velocities[i]) +
                             b2Body_GetRotationalInertia(body) * result.spins[i] * result.spins[i]);
    if (scenario.motion != Motion::reverse) {
      result.energy -=
          b2Body_GetMass(body) * scenario.acceleration * world.weight(i) * result.poses[i].p.x;
    }
  }
  result.energy += result.kinetic;

  for (int i = 0; i + 1 < world.count; ++i) {
    bool link_loaded = false;
    for (int first = 0; first < 2; ++first) {
      for (int second = 0; second < 2; ++second) {
        const double clearance = gap(
            world.hulls[i][first], result.poses[i], world.hulls[i + 1][second], result.poses[i + 1]
        );
        result.clearance = std::min(result.clearance, clearance);
        if (scenario.motion != Motion::rotate || second == 1) {
          result.event_clearance = std::min(result.event_clearance, clearance);
        }
      }
    }
    // Each of the two polygons can touch at most four polygons in this fixture.
    for (const auto shape : world.shapes[i]) {
      std::array<b2ContactData, 4> contacts;
      const int count = b2Shape_GetContactData(shape, contacts.data(), int(contacts.size()));
      for (int j = 0; j < count; ++j) {
        const auto &contact = contacts[j];
        const auto other =
            B2_ID_EQUALS(contact.shapeIdA, shape) ? contact.shapeIdB : contact.shapeIdA;
        if (!B2_ID_EQUALS(b2Shape_GetBody(other), world.bodies[i + 1])) continue;
        for (int k = 0; k < contact.manifold.pointCount; ++k) {
          if (contact.manifold.points[k].totalNormalImpulse <= 0) continue;
          link_loaded = true;
          if (scenario.motion != Motion::rotate || B2_ID_EQUALS(other, world.shapes[i + 1][1])) {
            result.event_impulse = true;
          }
        }
      }
    }
    result.impulse |= link_loaded;
    result.all_links_loaded &= link_loaded;
  }
  return result;
}

double exact_event(Case scenario) {
  switch (scenario.motion) {
  case Motion::converge: return std::sqrt(-2 * approach_gap / scenario.acceleration);
  case Motion::reverse: return std::acos(1.0 / 3) / (2 * std::sqrt(mean_motion_squared));
  case Motion::rotate: {
    const auto rotor = hull(Motion::rotate, 0);
    const auto target = hull(Motion::rotate, 1)[1];
    double lo = 0;
    double hi = 8;
    for (int iteration = 0; iteration < 32; ++iteration) {
      const double mid = (lo + hi) / 2;
      const b2WorldTransform pose{{}, b2MakeRot(float(spin * mid))};
      if (std::min(
              gap(rotor[0], pose, target, b2WorldTransform_identity),
              gap(rotor[1], pose, target, b2WorldTransform_identity)
          ) > 0) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    return (lo + hi) / 2;
  }
  default: return missing;
  }
}

struct Result {
  Sample final;
  double penetration = 0;
  double first_touch = missing;
  double first_impulse = missing;
  double first_secondary_impulse = missing;
  double last_impulse = missing;
  double release = missing;
  double contact_seconds = 0;
  double all_links_seconds = 0;
  double peak_kinetic = 0;
  double peak_energy_gain = 0;
  double max_gap_error = 0;
  double max_speed_error = 0;
  double work_seconds = 0;
  int updates = 0;
};

Result run(Case scenario, Configuration config, bool measure = true) {
  World world(scenario);
  Result result;
  const auto initial = sample(world, scenario);
  const auto event = exact_event(scenario);
  // Stay beyond Box2D's speculative range before returning the retained world to the solver.
  const double analytic_end = config.strategy == Strategy::analytic_approach
                                  ? std::sqrt(-2 * (approach_gap - 0.04) / scenario.acceleration)
                                  : 0;
  double time = 0;
  double phase_end = config.strategy == Strategy::alternating ? 1 : scenario.duration;
  bool short_phase = config.strategy == Strategy::alternating;
  bool first_in_phase = false;
  double previous_gap = initial.event_clearance;
  while (time + 1e-7 < scenario.duration) {
    const double interval = short_phase ? nominal : config.interval;
    const bool approaching_analytically = time < analytic_end;
    const double dt =
        approaching_analytically ? analytic_end - time : std::min(interval, phase_end - time);
    const double tide = acceleration(scenario, time, dt);
    const auto start = Clock::now();
    if (config.strategy == Strategy::analytic || approaching_analytically) {
      // Monotone clearance certifies the interval in both translational fixtures.
      const double end = time + dt;
      const double gap_start = approaching_analytically ? approach_gap : departure_gap;
      const double speed_start = approaching_analytically ? 0 : departure_speed;
      for (int i = 0; i < world.count; ++i) {
        const double displacement = speed_start * end + 0.5 * tide * end * end;
        const double x = (2 + gap_start + displacement) * world.weight(i);
        b2Body_SetTransform(
            world.bodies[i], {static_cast<decltype(b2Pos::x)>(x), 0}, b2Rot_identity
        );
        b2Body_SetLinearVelocity(
            world.bodies[i], {float((speed_start + tide * end) * world.weight(i)), 0}
        );
      }
    } else {
      if (config.reset_warm_start) {
        b2World_EnableWarmStarting(world.world, !first_in_phase);
      }
      for (int i = 0; i < world.count; ++i) {
        const auto body = world.bodies[i];
        b2Body_ApplyForceToCenter(
            body, {float(b2Body_GetMass(body) * tide * world.weight(i)), 0}, true
        );
      }
      b2World_Step(world.world, float(dt), config.substeps);
    }
    result.work_seconds += Duration{Clock::now() - start}.count();
    ++result.updates;
    time += dt;
    first_in_phase = false;
    if (phase_end - time < 1e-7 && config.strategy == Strategy::alternating) {
      short_phase = !short_phase;
      first_in_phase = true;
      phase_end = std::min(scenario.duration, phase_end + (short_phase ? 1 : config.interval));
    }
    if (!measure) continue;

    const auto state = sample(world, scenario);
    result.final = state;
    result.penetration = std::max(result.penetration, -state.clearance);
    result.peak_kinetic = std::max(result.peak_kinetic, state.kinetic);
    result.peak_energy_gain = std::max(result.peak_energy_gain, state.energy - initial.energy);
    if (state.impulse) {
      if (std::isnan(result.first_impulse)) result.first_impulse = time;
      result.last_impulse = time;
      result.contact_seconds += dt;
    }
    if (state.all_links_loaded) result.all_links_seconds += dt;
    if (scenario.motion == Motion::rotate && state.event_impulse &&
        std::isnan(result.first_secondary_impulse)) {
      result.first_secondary_impulse = time;
    }
    if (std::isnan(result.first_touch) && previous_gap > 0 && state.event_clearance <= 0) {
      result.first_touch =
          time - dt * (-state.event_clearance) / (previous_gap - state.event_clearance);
    }
    previous_gap = state.event_clearance;
    if (scenario.motion == Motion::reverse && time > event && !state.impulse &&
        state.clearance > clear_threshold && std::isnan(result.release)) {
      result.release = time;
    }
    if (scenario.motion == Motion::separate) {
      const double expected_gap = departure_gap + departure_speed * time + 0.5 * tide * time * time;
      result.max_gap_error =
          std::max(result.max_gap_error, std::abs(state.clearance - expected_gap));
      const double speed = state.velocities[1].x - state.velocities[0].x;
      result.max_speed_error =
          std::max(result.max_speed_error, std::abs(speed - (departure_speed + tide * time)));
    }
  }
  return result;
}

void report(
    Case scenario,
    Configuration config,
    std::string_view label,
    const Result &reference,
    const Result &result
) {
  double position_error = 0;
  double velocity_error = 0;
  double angle_error = 0;
  double spin_error = 0;
  const int count = scenario.motion == Motion::chain ? 3 : 2;
  for (int i = 0; i < count; ++i) {
    const auto actual = result.final.poses[i].p;
    const auto expected = reference.final.poses[i].p;
    position_error = std::max(
        position_error, std::hypot(double(actual.x) - expected.x, double(actual.y) - expected.y)
    );
    velocity_error = std::max(
        velocity_error,
        double(b2Distance(result.final.velocities[i], reference.final.velocities[i]))
    );
    angle_error = std::max(
        angle_error,
        std::abs(double(b2RelativeAngle(result.final.poses[i].q, reference.final.poses[i].q)))
    );
    spin_error =
        std::max(spin_error, std::abs(double(result.final.spins[i] - reference.final.spins[i])));
  }
  std::cout << scenario.name << ',' << label << ',' << config.interval << ',' << config.substeps
            << ',' << scenario.acceleration << ',' << scenario.duration << ','
            << exact_event(scenario) << ',' << result.first_touch << ',' << result.first_impulse
            << ',' << result.first_secondary_impulse << ',' << result.last_impulse << ','
            << result.release << ',' << result.final.clearance << ',' << result.penetration << ','
            << result.contact_seconds / scenario.duration << ','
            << result.all_links_seconds / scenario.duration << ',' << result.peak_kinetic << ','
            << (scenario.motion == Motion::reverse ? missing : result.peak_energy_gain) << ','
            << result.final.kinetic << ',' << position_error << ',' << velocity_error << ','
            << angle_error << ',' << spin_error << ','
            << (scenario.motion == Motion::separate ? result.max_gap_error : missing) << ','
            << (scenario.motion == Motion::separate ? result.max_speed_error : missing) << ','
            << result.updates << ',' << 1e6 * result.work_seconds / result.updates << ','
            << 8e-3 * 60 * scenario.duration / result.work_seconds << '\n';
}

void timing() {
  std::cout << "case,interval_s,substeps,updates_per_trial,mean_update_us,mean_work_per_300s_us\n";
  constexpr Case separate{"B2", Motion::separate, 1e-6, 300};
  constexpr Case compress{"B3", Motion::compress, -1e-5, 300};
  constexpr Case chain{"B6", Motion::chain, -1e-5, 300};
  for (const auto scenario : {separate, compress, chain}) {
    for (const auto config :
         {Configuration{nominal, 4},
          Configuration{0.5, 4},
          Configuration{5, 4},
          Configuration{60, 4},
          Configuration{300, 4},
          Configuration{300, 0, Strategy::analytic}}) {
      if (config.strategy == Strategy::analytic && scenario.motion != Motion::separate) continue;
      const auto warmup = run(scenario, config, false);
      const int trials = std::clamp(10000 / warmup.updates, 7, 10000);
      double seconds = 0;
      for (int i = 0; i < trials; ++i) {
        seconds += run(scenario, config, false).work_seconds;
      }
      const double mean_us = 1e6 * seconds / trials;
      std::cout << scenario.name << ',' << config.interval << ',' << config.substeps << ','
                << warmup.updates << ',' << mean_us / warmup.updates << ',' << mean_us << '\n';
    }
  }
}

} // namespace

int main(int argc, char **argv) {
  std::cout << std::setprecision(10);
  if (argc == 2 && std::string_view(argv[1]) == "--timing") {
    timing();
    return 0;
  }
  const bool references_only = argc == 2 && std::string_view(argv[1]) == "--references";
  const bool transition_check = argc == 2 && std::string_view(argv[1]) == "--transition-check";
  if (argc != 1 && !references_only && !transition_check) {
    std::cerr << "Usage: flop_tidal_benchmark [--timing | --references | --transition-check]\n";
    return 1;
  }
  constexpr std::array scenarios{
      Case{"B1", Motion::converge, -1e-6, 900},
      Case{"B2", Motion::separate, 1e-6, 900},
      Case{"B3", Motion::compress, -1e-5, 900},
      Case{"B4", Motion::reverse, 2 * mean_motion_squared, 1200},
      Case{"B5", Motion::rotate, 0, 300},
      Case{"B6", Motion::chain, -1e-5, 900},
      Case{"B1-weak", Motion::converge, -1e-7, 1800},
      Case{"B1-strong", Motion::converge, -1e-2, 300},
      Case{"B3-weak", Motion::compress, -1e-7, 900},
      Case{"B3-strong", Motion::compress, -1e-4, 900},
  };
  constexpr std::array intervals{nominal, 1.0 / 30, 0.1, 0.5, 1.0, 5.0, 10.0, 60.0, 300.0};
  std::cout
      << "case,config,interval_s,substeps,acceleration_m_s2,duration_s,exact_event_s,"
         "geometry_touch_s,first_impulse_s,event_shape_impulse_s,last_impulse_s,release_s,"
         "final_gap_m,max_penetration_m,impulse_fraction,all_links_loaded_fraction,peak_kinetic_j,"
         "peak_energy_gain_j,final_kinetic_j,final_position_error_m,final_velocity_error_m_s,"
         "final_angle_error_rad,final_spin_error_rad_s,free_max_gap_error_m,free_max_speed_error_m_"
         "s,"
         "updates,mean_update_us,solver_only_warp_8ms_at_60fps\n";
  constexpr Configuration reference_config{1.0 / 480, 4};
  constexpr Configuration check_config{1.0 / 960, 4};
  std::array<Result, scenarios.size()> references;
  const auto evaluate = [&](std::size_t i, Configuration config, std::string_view label) {
    report(scenarios[i], config, label, references[i], run(scenarios[i], config));
  };
  if (transition_check) {
    for (std::size_t i : {2, 3, 5}) {
      references[i] = run(scenarios[i], reference_config);
      for (double dt : {5.0, 60.0, 300.0}) {
        evaluate(i, {dt, 4, Strategy::alternating}, "alternating");
        evaluate(i, {dt, 4, Strategy::alternating, true}, "reset_warm_start");
      }
    }
    return 0;
  }
  for (std::size_t i = 0; i < scenarios.size(); ++i) {
    references[i] = run(scenarios[i], reference_config);
    report(scenarios[i], reference_config, "reference", references[i], references[i]);
    evaluate(i, check_config, "reference_check");
    std::cout.flush();
  }
  if (references_only) return 0;
  for (double dt : intervals) {
    for (std::size_t i = 0; i < scenarios.size(); ++i) {
      evaluate(i, {dt, 4}, "fixed");
    }
  }
  for (int substeps : {1, 16, 64}) {
    for (double dt : {1.0, 5.0, 10.0, 60.0, 300.0}) {
      for (std::size_t i = 0; i < 6; ++i) {
        evaluate(i, {dt, substeps}, "fixed");
      }
    }
  }
  for (double dt : {0.5, 5.0, 60.0, 300.0}) {
    for (std::size_t i = 0; i < 6; ++i) {
      evaluate(i, {dt, 4, Strategy::alternating}, "alternating");
    }
  }
  evaluate(4, {2, 4}, "fixed");
  evaluate(4, {3, 4}, "fixed");
  evaluate(1, {300, 0, Strategy::analytic}, "analytic");
  evaluate(0, {0.5, 4, Strategy::analytic_approach}, "analytic_approach");
  evaluate(6, {0.5, 4, Strategy::analytic_approach}, "analytic_approach");
}
