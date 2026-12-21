#include <algorithm>
#include <array>
#include <box2d/box2d.h>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "flop/app/game_scene.hpp"
#include "flop/app/orbital_test_physics.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/config/body_catalog.hpp"
#include "flop/config/decode/resources.hpp"
#include "flop/config/decode/save.hpp"
#include "flop/math/utils.hpp"
#include "flop/physics/contact_index.hpp"
#include "flop/world/comoving_frame.hpp"
#include "flop/world/control_session.hpp"

#include "support/detailed_collision_fixture.hpp"
#include "support/orbital_scene.hpp"
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using flop::world::test::UniversePhysicsAccess;

using flop::world::test::UniverseTickAccess;

namespace {
using namespace flop;
using Clock = std::chrono::steady_clock;
constexpr double LINEAR_SETTLED_METERS = 0.001;
constexpr double ANGULAR_SETTLED_RAD = 0.001;
constexpr double RAD_TO_DEG = 180 / std::numbers::pi;

struct WeldProfile {
  std::string name;
  physics::WeldSettings settings;
};

struct Scenario {
  std::string assets;
  std::string save = app::scene_save_path().address();
  std::size_t craft_index{};
  YAML::Node colliders;
  double thrust_scale = 1;
  std::optional<double> initial_angular_momentum_kg_m2_per_s;
  double burn_sec = 4;
  double pulse_sec = 0.4;
  double coast_sec = 4;
  int substeps = app::ORBITAL_TEST_SUBSTEPS;
  int tick_hz = app::TickScheduler::SIMULATION_HZ;
  std::optional<int> scaled_min_tick_hz;
  std::optional<double> auto_steer_deg;
  std::vector<int> warps{1, 2, 5, 10, 20, 50, 100};
  std::vector<WeldProfile> welds{
      {"baseline", app::ORBITAL_TEST_BASELINE_WELD},
      {"stiffer", app::ORBITAL_TEST_PREVIEW_WELD},
  };
};

Scenario load_scenario(const std::filesystem::path &path, Scenario scenario = {}) {
  const auto node = YAML::LoadFile(path.string());
  if (!node.IsMap()) throw std::invalid_argument("Scenario must be a YAML mapping");
  if (const auto assets = node["assets"])
    scenario.assets = (path.parent_path() / assets.as<std::string>()).lexically_normal().string();
  scenario.save = node["save"].as<std::string>(scenario.save);
  scenario.craft_index = node["craft_index"].as<std::size_t>(scenario.craft_index);
  scenario.thrust_scale = node["thrust_scale"].as<double>(scenario.thrust_scale);
  if (const auto momentum = node["initial_angular_momentum_kg_m2_per_s"]) {
    scenario.initial_angular_momentum_kg_m2_per_s = momentum.as<double>();
    if (!std::isfinite(*scenario.initial_angular_momentum_kg_m2_per_s)) {
      throw std::invalid_argument("Initial angular momentum must be finite");
    }
  }
  scenario.burn_sec = node["burn_sec"].as<double>(scenario.burn_sec);
  scenario.pulse_sec = node["pulse_sec"].as<double>(scenario.pulse_sec);
  scenario.coast_sec = node["coast_sec"].as<double>(scenario.coast_sec);
  scenario.substeps = node["substeps"].as<int>(scenario.substeps);
  scenario.tick_hz = node["tick_hz"].as<int>(scenario.tick_hz);
  if (const auto rate = node["scaled_min_tick_hz"]) {
    scenario.scaled_min_tick_hz = rate.as<int>();
    if (*scenario.scaled_min_tick_hz <= 0 || *scenario.scaled_min_tick_hz > scenario.tick_hz) {
      throw std::invalid_argument("Scaled tick rate must be between 1 and the base tick rate");
    }
  }
  if (const auto heading = node["auto_steer_deg"]) {
    scenario.auto_steer_deg = heading.as<double>();
    if (!std::isfinite(*scenario.auto_steer_deg)) {
      throw std::invalid_argument("Autosteer angle must be finite");
    }
  }
  scenario.warps = node["warps"].as<std::vector<int>>(scenario.warps);
  if (const auto colliders = node["colliders"]) scenario.colliders = colliders;
  if (const auto welds = node["welds"]) {
    if (!welds.IsMap()) throw std::invalid_argument("Weld profiles must be a YAML mapping");
    scenario.welds.clear();
    for (const auto &entry : welds) {
      const auto values = entry.second.as<std::array<float, 4>>();
      scenario.welds.push_back(
          {entry.first.as<std::string>(), {values[0], values[1], values[2], values[3]}}
      );
    }
  }
  if (scenario.substeps <= 0 || scenario.tick_hz <= 0 || scenario.welds.empty() ||
      scenario.warps.empty() ||
      std::ranges::any_of(scenario.warps, [](int warp) { return warp <= 0; }) ||
      !std::isfinite(scenario.thrust_scale) || scenario.thrust_scale < 0 ||
      !std::isfinite(scenario.burn_sec) || scenario.burn_sec <= 0 ||
      !std::isfinite(scenario.pulse_sec) || scenario.pulse_sec < 0 ||
      !std::isfinite(scenario.coast_sec) || scenario.coast_sec <= 0) {
    throw std::invalid_argument(
        "Invalid benchmark duration, tick rate, thrust scale, warp, or weld settings"
    );
  }
  return scenario;
}

std::vector<physics::PartColliders> load_colliders(
    const craft::Craft &craft, const YAML::Node &shapes
) {
  if (!shapes || shapes.IsNull()) return craft.part_colliders();
  if (!shapes.IsMap()) throw std::invalid_argument("Colliders must be keyed by part type");
  std::vector<physics::PartColliders> result;
  for (const auto &part : craft.parts()) {
    const auto definition = shapes[part.type_id];
    if (!definition || !definition.IsSequence()) {
      throw std::invalid_argument("Missing collider polygons for " + part.type_id);
    }
    auto &collider = result.emplace_back();
    for (const auto &polygon : definition) {
      auto &vertices = collider.polygons.emplace_back();
      for (const auto &vertex : polygon) {
        const auto xy = vertex.as<std::array<double, 2>>();
        vertices.emplace_back(xy[0], xy[1]);
      }
    }
  }
  return result;
}

struct BenchmarkScene {
  std::unique_ptr<world::Universe> universe;
  world::CraftId id;
};

BenchmarkScene make_scene(const Scenario &scenario, const physics::WeldSettings &weld) {
  const config::AssetResolver assets(scenario.assets);
  auto catalog = config::load_body_catalog(assets);
  std::vector<world::BodyConfig> bodies;
  for (auto &definition : catalog)
    bodies.push_back(std::move(definition.physical));
  auto resources = config::load_config<std::vector<craft::ResourceTypeConfig>>(
      assets, config::AssetPath("assets/resources.yaml")
  );
  auto universe = std::make_unique<world::Universe>(
      world::UniverseConfig{.bodies = std::move(bodies), .resources = std::move(resources)}
  );
  auto save = config::load_save(assets, config::AssetPath(scenario.save));
  auto &selected = save.crafts.at(scenario.craft_index);
  if (scenario.initial_angular_momentum_kg_m2_per_s) {
    selected.initial_attitude.angular_momentum_kg_m2_per_s =
        *scenario.initial_angular_momentum_kg_m2_per_s;
  }
  for (auto &part : selected.parts) {
    for (auto &plugin : part.plugins) {
      if (auto *engine = std::get_if<craft::plugin::EngineConfig>(&plugin.values)) {
        engine->thrust_newtons *= scenario.thrust_scale;
      }
    }
  }
  std::vector<world::CraftId> ids;
  for (auto &craft : save.crafts) {
    ids.push_back(universe->add_craft(std::move(craft), save.part_types));
  }
  const auto id = ids.at(scenario.craft_index);
  const auto colliders = load_colliders(universe->craft(id), scenario.colliders);
  UniversePhysicsAccess::enable(*universe, id, id, colliders, weld, {100, 10}, scenario.substeps);
  return {std::move(universe), id};
}

enum class StepMode { fixed, scaled };

struct Measurement {
  orbit::StateVectors state;
  double tick_sec{};
  int ticks{};
  double wall_ms{};
  std::vector<double> frame_ms;
  physics::WeldSeparation peak{};
  double settle_sec{};
  double spin_after_pulse_rad_per_s{};
  std::optional<double> heading_error_at_cutoff_deg;
  std::optional<double> final_heading_error_deg;
  bool settled{true};
};

Measurement measure(const Scenario &scenario, const WeldProfile &profile, StepMode mode, int warp) {
  auto scene = make_scene(scenario, profile.settings);
  auto &universe = *scene.universe;
  auto parts = universe.crafts();
  auto &craft =
      *std::ranges::find(parts, static_cast<std::uint64_t>(scene.id), &craft::Craft::runtime_id);
  const auto &physics = *UniversePhysicsAccess::neighborhood(universe);
  const auto output_frame = craft.origin_id();
  const double base_tick_sec = 1.0 / scenario.tick_hz;
  // Share each nominal frame evenly across as many ticks as the coarser rate needs.
  const double requested_scaled_rate = scenario.scaled_min_tick_hz.value_or(0);
  const int scaled_ticks =
      std::max(1, static_cast<int>(std::ceil(warp * requested_scaled_rate / scenario.tick_hz)));
  const int ticks_per_frame = mode == StepMode::fixed ? warp : scaled_ticks;
  const double tick_sec =
      mode == StepMode::fixed ? base_tick_sec : base_tick_sec * warp / ticks_per_frame;
  Measurement result;
  result.tick_sec = tick_sec;

  std::optional<double> heading_target;
  if (scenario.auto_steer_deg) {
    using Controls = world::CommandRouter;
    heading_target = craft.newtonian().angle_rad() + *scenario.auto_steer_deg / RAD_TO_DEG;
    const auto session = universe.open_control(scene.id);
    if (!session) {
      throw std::invalid_argument("The selected craft could not start autosteer");
    }
    universe.control(*session)->submit(world::ToggleAutoSteer{});
    universe.control(*session)->submit(world::AimAutoSteer{*heading_target});
    const auto commands = universe.step(flop::world::StepRequest::service).commands;
    if (std::ranges::any_of(commands, [](const auto &entry) {
          return entry.status != Controls::Status::applied;
        })) {
      throw std::invalid_argument("The selected craft could not start autosteer");
    }
  }
  const auto heading_error_deg = [&]() {
    return std::abs(shortest_angle_delta(craft.newtonian().angle_rad(), *heading_target)) *
           RAD_TO_DEG;
  };

  // Split ticks at phase boundaries so both strategies get the same inputs in simulation time.
  const auto phase = [&](double duration, double throttle, double steering, bool settling) {
    craft.control().set_throttle(throttle);
    craft.control().set_steering(steering);
    constexpr double END_EPSILON_SEC = 1e-10;
    double frame_ms{};
    for (std::size_t index = 0;; ++index) {
      const double time_left = duration - static_cast<double>(index) * tick_sec;
      if (time_left <= END_EPSILON_SEC) break;
      const double dt = time_left + END_EPSILON_SEC >= tick_sec ? tick_sec : time_left;
      const double time = duration - time_left + dt;
      const auto start = Clock::now();
      const auto tick = UniverseTickAccess::tick(universe, dt);
      frame_ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
      if (tick.blocked) throw std::runtime_error(tick.blocked->detail);
      ++result.ticks;
      bool inside = true;
      for (const auto &weld : physics.weld_separations(scene.id)) {
        if (!std::isfinite(weld.linear_meters) || !std::isfinite(weld.angular_rad)) {
          throw std::runtime_error("Non-finite weld separation");
        }
        result.peak.linear_meters = std::max(result.peak.linear_meters, weld.linear_meters);
        result.peak.angular_rad = std::max(result.peak.angular_rad, weld.angular_rad);
        inside &=
            weld.linear_meters <= LINEAR_SETTLED_METERS && weld.angular_rad <= ANGULAR_SETTLED_RAD;
      }
      if (settling) {
        if (!inside) result.settle_sec = 0;
        if (inside && !result.settled) result.settle_sec = time;
      }
      result.settled = inside;
      if ((index + 1) % ticks_per_frame == 0 || time_left - dt <= END_EPSILON_SEC) {
        result.wall_ms += frame_ms;
        result.frame_ms.push_back(frame_ms);
        frame_ms = 0;
      }
    }
  };

  phase(scenario.burn_sec, 1, 0, false);
  if (heading_target) result.heading_error_at_cutoff_deg = heading_error_deg();
  phase(scenario.pulse_sec, 0, heading_target ? 0 : 1, false);
  result.spin_after_pulse_rad_per_s = craft.newtonian().angular_velocity_rad_per_s();
  phase(scenario.coast_sec, 0, 0, true);
  if (heading_target) result.final_heading_error_deg = heading_error_deg();
  result.state = universe.sample_live_craft(scene.id, output_frame)->state;
  if (!is_finite(result.state.position) || !is_finite(result.state.velocity)) {
    throw std::runtime_error("Non-finite orbital state");
  }
  std::ranges::sort(result.frame_ms);
  return result;
}
struct IdleScene {
  std::unique_ptr<world::Universe> universe;
  int count;
  bool controlled;
};

IdleScene idle_scene(
    int count, bool distributed, bool controlled = true, bool encounter = false,
    double encounter_speed = 100
) {
  using namespace flop::world;
  auto config = flop::test::orbital_system();
  config.physics.enabled = true;
  if (distributed) {
    config.bodies.insert(
        config.bodies.end(),
        {
            {"Mozza", 800e3, 2.5, 384000, BodyOrbitConfig{"Hamswell", 188e6, .062, 0, 0, .7}},
            {"Yerf", 2000e3, 5.9, 72000, BodyOrbitConfig{"Sun", 67e9, .012, 0, 0, 1.7}},
            {"Discus", 20000e3, 10.7, 41000, BodyOrbitConfig{"Sun", 550e9, .052, 0, 0, 3.2}},
            {"Cratos", 1300e3, 3.4, 92000, BodyOrbitConfig{"Discus", 143e6, .003, 0, 0, .3}},
            {"Yerb", 400e3, 1.2, 93000, BodyOrbitConfig{"Yerf", 49.2e6, .034, 0, 0, 2.1}},
        }
    );
  }
  auto universe = std::make_unique<Universe>(std::move(config));
  struct Population {
    const char *body;
    int count;
    double first_radius;
    double spacing;
  };
  const std::array population{
      Population{"Hamswell", 23, 3.3e6, 74e3},
      Population{"Mozza", 17, 850e3, 29e3},
      Population{"Yerf", 16, 2.15e6, 92e3},
      Population{"Discus", 4, 21e6, 2.5e6},
      Population{"Cratos", 3, 1.36e6, 130e3},
      Population{"Yerb", 1, 430e3, 0},
  };
  std::optional<flop::craft::CraftOrbitState> encounter_seed;
  const auto add_idle = [&](const char *body, double radius, double angle, int index) {
    auto craft = flop::test::powered_stack("idle-" + std::to_string(index) + "-");
    const auto origin = universe->origin_id(body);
    const auto mu = universe->orbital_origins().origin(origin).gravitational_parameter;
    craft.orbit = flop::craft::CraftOrbitState{
        body,
        {Vec2d{radius, 0}.rotate(angle), Vec2d{0, std::sqrt(mu / radius)}.rotate(angle)},
        0,
    };
    if (encounter && index == 0) encounter_seed = craft.orbit;
    if (encounter && index == 1) {
      craft.orbit = encounter_seed;
      craft.orbit->state.position += Vec2d{20, 0};
      craft.orbit->state.velocity += Vec2d{-encounter_speed, 0};
    }
    const auto id = universe->add_craft(std::move(craft), flop::test::stack_types());
    if (controlled && (!encounter || index == 0)) (void)universe->open_control(id).value();
  };
  if (distributed) {
    int index = 0;
    for (const auto &group : population)
      for (int i = 0; i < group.count; ++i, ++index)
        add_idle(group.body, group.first_radius + group.spacing * i, .63 * i + .17 * index, index);
  } else {
    for (int i = 0; i < count; ++i)
      add_idle("Hamswell", 3.3e6 + 40000.0 * i, .37 * i, i);
  }
  return {std::move(universe), count, controlled};
}

struct Timing {
  double mean_us;
  double p95_us;
};

template <class Operation> Timing time_samples(int samples, Operation operation) {
  std::vector<double> elapsed;
  elapsed.reserve(samples);
  double total{};
  for (int index = 0; index < samples; ++index) {
    const auto start = Clock::now();
    operation(index);
    const auto micros = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    elapsed.push_back(micros);
    total += micros;
  }
  std::ranges::sort(elapsed);
  return {total / samples, elapsed[(95 * samples + 99) / 100 - 1]};
}

Timing measure_idle(IdleScene scene, int warp_steps, int samples) {
  using namespace flop::world;
  auto &world = *scene.universe;
  world.submit(StepWarp{warp_steps});
  const auto step = [&](int) {
    const auto result = world.step();
    if (result.blocked) throw std::runtime_error(result.blocked->detail);
    if (!result.advanced || std::ranges::any_of(result.facts, [](const TickFact &fact) {
          return std::holds_alternative<PhysicsStop>(fact);
        }))
      throw std::runtime_error("Idle benchmark did not coast independently");
  };
  for (int warmup = 0; warmup < 40; ++warmup)
    step(warmup);
  if (scene.controlled) {
    for (const auto id : world.craft_ids())
      UniversePhysicsAccess::keep_resident(world, id);
  }
  const auto timing = time_samples(samples, step);
  std::set<const physics::PhysicsNeighborhood *> distinct;
  for (const auto id : world.craft_ids()) {
    if (const auto *local = UniversePhysicsAccess::neighborhood(world, id)) distinct.insert(local);
  }
  const int expected_worlds = scene.controlled ? scene.count : 0;
  if (world.craft_ids().size() != static_cast<std::size_t>(scene.count) ||
      distinct.size() != static_cast<std::size_t>(expected_worlds))
    throw std::runtime_error("Idle benchmark did not retain the requested craft and neighborhoods");
  std::cout << scene.count << ',' << distinct.size() << ',' << world.warp().warp << ',' << samples
            << ',' << timing.mean_us << ',' << timing.p95_us << '\n';
  return timing;
}

void measure_idle_neighborhoods() {
  std::cout << "craft,worlds,warp,steps,mean_step_us,p95_step_us\n";
  for (const int count : {0, 1, 2, 4, 8, 16}) {
    for (const int warp_steps : {0, 4})
      (void)measure_idle(idle_scene(count, false), warp_steps, 600);
  }
}

void measure_distributed_neighborhoods(bool controlled) {
  std::cout << "craft,worlds,warp,steps,mean_step_us,p95_step_us\n";
  for (const int warp_steps : {0, 4})
    (void)measure_idle(idle_scene(64, true, controlled), warp_steps, 120);
}

void compare_controlled_residency() {
  using namespace flop::world;
  std::cout << "craft,residency,warp,steps,mean_step_us,p95_step_us\n";
  for (const int count : {1, 16}) {
    for (const int warp_steps : {0, 4}) {
      for (const bool cold : {false, true}) {
        auto scene = idle_scene(count, false);
        auto &world = *scene.universe;
        world.submit(StepWarp{warp_steps});
        const auto step = [&](int) {
          const auto result = world.step();
          if (result.blocked || !result.advanced)
            throw std::runtime_error("Controlled residency step failed");
        };
        for (int i = 0; i < 40; ++i) step(i);
        for (const auto id : world.craft_ids()) {
          if (!cold) UniversePhysicsAccess::keep_resident(world, id);
          else if (!UniversePhysicsAccess::release_quiet_shadow(world, id))
            throw std::runtime_error("Could not release quiet controlled shadow");
        }
        const auto timing = time_samples(600, step);
        for (const auto id : world.craft_ids()) {
          const auto *local = UniversePhysicsAccess::neighborhood(world, id);
          if ((local == nullptr) != cold ||
              world.session_for_craft(id) == ControlSessionId::invalid)
            throw std::runtime_error("Unexpected residency or session during measurement");
          if (local && (local->representation() != CollisionRepresentation::detailed ||
                        local->last_world_steps() == 0))
            throw std::runtime_error("Resident controlled assembly did not step in detailed physics");
        }
        std::cout << count << ',' << (cold ? "cold" : "warm") << ',' << world.warp().warp
                  << ",600," << timing.mean_us << ',' << timing.p95_us << '\n';
      }
    }
  }
}

void measure_world_lifecycle() {
  constexpr int samples = 4000;
  auto scene = idle_scene(1, false);
  const auto &universe = *scene.universe;
  const auto id = universe.craft_ids().front();
  const auto &craft = universe.craft(id);
  const auto &seed = craft.orbit_state();
  const auto colliders = craft.part_colliders();
  const auto &origins = universe.orbital_origins();
  const world::CoordFrameSnapshot frame{seed};
  physics::PhysicsNeighborhood assembly_world(origins, frame);
  const world::PhysicsSettings settings;
  std::cout << "operation,samples,mean_us,p95_us\n";
  const auto report = [](const char *label, Timing time) {
    std::cout << label << ',' << samples << ',' << time.mean_us << ',' << time.p95_us << '\n';
  };
  report("box2d_world", time_samples(samples, [&](int) {
           const auto definition = b2DefaultWorldDef();
           const auto id = b2CreateWorld(&definition);
           if (!b2World_IsValid(id)) throw std::runtime_error("Box2D world capacity reached");
           b2DestroyWorld(id);
         }));
  report("neighborhood", time_samples(samples, [&](int) {
           physics::PhysicsNeighborhood neighborhood(origins, frame);
         }));
  report("assembly", time_samples(samples, [&](int) {
           assembly_world.add_craft(craft, seed, colliders, settings.weld);
           assembly_world.remove_craft(id);
         }));
}

void measure_wake_divergence() {
  using namespace flop::world;
  auto warm_scene = idle_scene(1, false);
  auto cold_scene = idle_scene(1, false);
  auto &warm = *warm_scene.universe;
  auto &cold = *cold_scene.universe;
  const auto a = warm.craft_ids().front();
  const auto b = cold.craft_ids().front();
  for (int i = 0; i < 40; ++i) {
    if (!warm.step().advanced || !cold.step().advanced)
      throw std::runtime_error("Divergence setup failed");
  }
  if (!UniversePhysicsAccess::release_quiet_shadow(cold, b))
    throw std::runtime_error("Divergence fixture was not quiet");
  const auto warm_session = warm.session_for_craft(a);
  const auto cold_session = cold.session_for_craft(b);
  warm.control(warm_session)->hold(HeldInput{std::nullopt, 0, 1});
  cold.control(cold_session)->hold(HeldInput{std::nullopt, 0, 1});
  double position{}, velocity{}, angle{}, spin{};
  int contact_mismatches{};
  for (int i = 0; i < 120; ++i) {
    if (!warm.step().advanced || !cold.step().advanced)
      throw std::runtime_error("Divergence replay failed");
    if (i == 0) {
      warm.control(warm_session)->hold(HeldInput{});
      cold.control(cold_session)->hold(HeldInput{});
    }
    const auto &wa = warm.craft(a);
    const auto &cb = cold.craft(b);
    const auto ws = wa.state_at(warm.ut_sec());
    const auto cs = cb.state_at(cold.ut_sec());
    position = std::max(position, (ws.position - cs.position).length());
    velocity = std::max(velocity, (ws.velocity - cs.velocity).length());
    angle = std::max(angle, std::abs(wa.newtonian().angle_rad() - cb.newtonian().angle_rad()));
    spin = std::max(spin, std::abs(wa.newtonian().angular_velocity_rad_per_s() -
                                   cb.newtonian().angular_velocity_rad_per_s()));
    const auto *wl = UniversePhysicsAccess::neighborhood(warm, a);
    const auto *cl = UniversePhysicsAccess::neighborhood(cold, b);
    if (!wl || !cl) throw std::runtime_error("Wake replay lost its resident shadow");
    if (wl->has_touching_contacts(a) != cl->has_touching_contacts(b)) ++contact_mismatches;
  }
  std::cout << "steps,warp,max_position_m,max_velocity_mps,max_heading_rad,max_spin_radps,"
               "contact_mismatches\n";
  std::cout << 120 << ",1," << position << ',' << velocity << ',' << angle << ',' << spin << ','
            << contact_mismatches << '\n';
}

// Normal advancing Universe steps, with release timed separately.
void measure_controlled_wake_step() {
  using namespace flop::world;
  constexpr int samples = 160;
  std::cout << "parts,warp,residency,samples,mean_step_us,p95_step_us,"
               "mean_release_us,p95_release_us\n";
  for (const int parts : {1, 3}) {
    for (const int warp_steps : {0, 4}) {
      for (const bool cold : {false, true}) {
        std::vector<double> elapsed, release;
        double actual_warp{};
        for (int i = 0; i < samples; ++i) {
          auto config = flop::test::orbital_system();
          config.physics.enabled = true;
          Universe world(std::move(config));
          auto fixture = flop::test::powered_stack();
          if (parts == 1) {
            fixture.parts.resize(1);
            fixture.parts.front().attachments.clear();
          }
          const auto id = world.add_craft(std::move(fixture), flop::test::stack_types());
          const auto session = world.open_control(id).value();
          world.submit(StepWarp{warp_steps});
          if (!world.step().advanced) throw std::runtime_error("Wake setup failed");
          if (cold) {
            const auto start = Clock::now();
            const bool released = UniversePhysicsAccess::release_quiet_shadow(world, id);
            release.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());
            if (!released) throw std::runtime_error("Wake fixture was not a quiet shadow");
          }
          world.control(session)->hold(HeldInput{std::nullopt, 0, 1});
          const auto start = Clock::now();
          const auto result = world.step();
          elapsed.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());
          if (result.blocked || !result.advanced || !UniversePhysicsAccess::neighborhood(world, id))
            throw std::runtime_error("Controlled craft did not wake");
          actual_warp = world.warp().warp;
          if (actual_warp != (warp_steps == 0 ? 1 : 20))
            throw std::runtime_error("Unexpected wake warp");
        }
        const auto report = [](std::vector<double> &values) {
          const double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
          std::ranges::sort(values);
          return Timing{mean, values[(95 * values.size() + 99) / 100 - 1]};
        };
        const auto timing = report(elapsed);
        std::cout << parts << ',' << actual_warp << ',' << (cold ? "cold" : "warm") << ','
                  << samples << ',' << timing.mean_us << ',' << timing.p95_us << ',';
        if (cold) {
          const auto release_timing = report(release);
          std::cout << release_timing.mean_us << ',' << release_timing.p95_us;
        } else {
          std::cout << ',';
        }
        std::cout << '\n';
      }
    }
  }
}

void measure_repeated_wake() {
  using namespace flop::world;
  auto make_world = [] {
    auto config = flop::test::orbital_system();
    config.physics.enabled = true;
    auto world = std::make_unique<Universe>(std::move(config));
    auto fixture = flop::test::powered_stack();
    fixture.parts.resize(1);
    fixture.parts.front().attachments.clear();
    const auto id = world->add_craft(std::move(fixture), flop::test::stack_types());
    (void)world->open_control(id).value();
    if (!world->step().advanced) throw std::runtime_error("Repeated wake setup failed");
    return world;
  };
  auto warm = make_world();
  auto cold = make_world();
  const auto a = warm->craft_ids().front();
  const auto b = cold->craft_ids().front();
  const auto ws = warm->session_for_craft(a);
  const auto cs = cold->session_for_craft(b);
  std::vector<double> wt, ct, rt;
  double max_position{}, max_velocity{}, max_angle{}, max_spin{};
  for (int cycle = 0; cycle < 20; ++cycle) {
    const auto release_start = Clock::now();
    const bool released = UniversePhysicsAccess::release_quiet_shadow(*cold, b);
    rt.push_back(std::chrono::duration<double, std::micro>(Clock::now() - release_start).count());
    if (!released) throw std::runtime_error("Repeated wake shadow was not quiet");
    const double steering = cycle % 2 == 0 ? 1 : -1;
    warm->control(ws)->hold(HeldInput{std::nullopt, 0, steering});
    cold->control(cs)->hold(HeldInput{std::nullopt, 0, steering});
    const auto start_warm = Clock::now();
    const auto warm_result = warm->step();
    wt.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start_warm).count());
    const auto start_cold = Clock::now();
    const auto cold_result = cold->step();
    ct.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start_cold).count());
    if (!warm_result.advanced || !cold_result.advanced ||
        !UniversePhysicsAccess::neighborhood(*cold, b) || cold->session_for_craft(b) != cs)
      throw std::runtime_error("Repeated wake failed");
    warm->control(ws)->hold(HeldInput{});
    cold->control(cs)->hold(HeldInput{});
    for (int step = 0; step < 60; ++step) {
      if (!warm->step().advanced || !cold->step().advanced)
        throw std::runtime_error("Repeated wake coast failed");
      const auto &wc = warm->craft(a);
      const auto &cc = cold->craft(b);
      const auto w = wc.state_at(warm->ut_sec());
      const auto c = cc.state_at(cold->ut_sec());
      max_position = std::max(max_position, (w.position - c.position).length());
      max_velocity = std::max(max_velocity, (w.velocity - c.velocity).length());
      max_angle = std::max(max_angle, std::abs(wc.newtonian().angle_rad() - cc.newtonian().angle_rad()));
      max_spin = std::max(max_spin, std::abs(wc.newtonian().angular_velocity_rad_per_s() -
                                               cc.newtonian().angular_velocity_rad_per_s()));
    }
  }
  const auto mean = [](const auto &v) { return std::accumulate(v.begin(), v.end(), 0.0) / v.size(); };
  std::cout << "cycles,quiet_steps,warp,warm_wake_mean_us,cold_wake_mean_us,release_mean_us,"
               "max_position_m,max_velocity_mps,max_heading_rad,max_spin_radps\n";
  std::cout << 20 << ",60,1," << mean(wt) << ',' << mean(ct) << ',' << mean(rt) << ','
            << max_position << ',' << max_velocity << ',' << max_angle << ',' << max_spin << '\n';
}

// Fixed pod and welded stack fixtures; timings include destruction or removal.
void measure_reconstruction_by_parts() {
  using namespace flop::world;
  constexpr int samples = 4000;
  std::cout << "parts,operation,samples,mean_us,p95_us\n";
  for (const int parts : {1, 3}) {
    auto config = flop::test::orbital_system();
    config.physics.enabled = true;
    Universe universe(std::move(config));
    auto craft_config = flop::test::powered_stack();
    if (parts == 1) {
      craft_config.parts.resize(1);
      craft_config.parts.front().attachments.clear();
    }
    const auto id = universe.add_craft(std::move(craft_config), flop::test::stack_types());
    const auto &craft = universe.craft(id);
    const auto seed = craft.orbit_state();
    const auto colliders = craft.part_colliders();
    const auto &origins = universe.orbital_origins();
    const CoordFrameSnapshot frame{seed};
    const PhysicsSettings settings;
    physics::PhysicsNeighborhood existing(origins, frame);
    const auto assembly = time_samples(samples, [&](int) {
      existing.add_craft(craft, seed, colliders, settings.weld);
      existing.remove_craft(id);
    });
    const auto combined = time_samples(samples, [&](int) {
      physics::PhysicsNeighborhood neighborhood(origins, frame);
      neighborhood.add_craft(craft, seed, colliders, settings.weld);
    });
    std::cout << parts << ",assembly_add_remove," << samples << ',' << assembly.mean_us << ','
              << assembly.p95_us << '\n';
    std::cout << parts << ",world_and_assembly_create_destroy," << samples << ','
              << combined.mean_us << ',' << combined.p95_us << '\n';
  }
}

// Contact release is intentionally not a production operation. This isolated
// solver replay measures the warm-start state lost by reconstructing a touching pair.
void measure_detailed_contact_rebuild() {
  using namespace flop::world;
  using world::test::CollisionFixture;
  CollisionFixture scene(CollisionFixture::Kind::centered, 1, 10, false);
  const auto a = scene.ids.front();
  const auto b = scene.ids.back();
  const auto &origins = scene.universe.orbital_origins();
  auto left = scene.universe.craft(a).orbit_state();
  auto right = left;
  right.state.position.x += 2;
  const auto frame = physics::coasting_frame(origins, left);
  physics::PhysicsNeighborhood warm{origins, frame};
  const PhysicsSettings settings;
  warm.add_craft(scene.universe.craft(a), left, scene.universe.craft(a).part_colliders(), settings.weld);
  warm.add_craft(scene.universe.craft(b), right, scene.universe.craft(b).part_colliders(), settings.weld);
  const physics::AssemblySteps compression{
      {a, {{}, {10}, {{1e-4, 0}}}}, {b, {{}, {10}, {{-1e-4, 0}}}},
  };
  warm.step(compression, 8, settings.substeps);
  if (!warm.has_touching_contacts(a, b)) throw std::runtime_error("Contact fixture did not settle");
  physics::PhysicsNeighborhood cold{origins, warm.snapshot()};
  const auto identity = CoordTransform::between(origins, warm.snapshot(), warm.snapshot());
  for (const auto id : scene.ids)
    cold.import_assembly(scene.universe.craft(id), warm.export_assembly(id), identity);
  const bool cold_before = cold.has_touching_contacts(a, b);
  double max_pos{}, max_vel{};
  int mismatch{};
  for (int i = 0; i < 40; ++i) {
    warm.step(compression, 0.05, settings.substeps);
    cold.step(compression, 0.05, settings.substeps);
    const auto wp = warm.assembly_motion(b).center_of_mass;
    const auto wq = warm.assembly_motion(a).center_of_mass;
    const auto cp = cold.assembly_motion(b).center_of_mass;
    const auto cq = cold.assembly_motion(a).center_of_mass;
    max_pos = std::max(max_pos, ((wp.position - wq.position) - (cp.position - cq.position)).length());
    max_vel = std::max(max_vel, ((wp.velocity - wq.velocity) - (cp.velocity - cq.velocity)).length());
    if (warm.has_touching_contacts(a, b) != cold.has_touching_contacts(a, b)) ++mismatch;
  }
  std::cout << "warm_contact_before,cold_contact_before,steps,step_sec,max_relative_position_m,"
               "max_relative_velocity_mps,contact_mismatches\n";
  std::cout << 1 << ',' << cold_before << ",40,0.05," << max_pos << ',' << max_vel << ','
            << mismatch << '\n';
}

void compare_quiet_contacts() {
  using namespace flop::world;
  using world::test::CollisionFixture;
  CollisionFixture scene(CollisionFixture::Kind::centered, 1, 10, false);
  const auto a = scene.ids.front();
  const auto b = scene.ids.back();
  const auto &origins = scene.universe.orbital_origins();
  auto left = scene.universe.craft(a).orbit_state();
  auto right = left;
  right.state.position.x += 2;
  const auto frame = physics::coasting_frame(origins, left);
  physics::PhysicsNeighborhood warm{origins, frame, CollisionRepresentation::compound};
  const world::PhysicsSettings settings;
  warm.add_craft(
      scene.universe.craft(a), left, scene.universe.craft(a).part_colliders(), settings.weld
  );
  warm.add_craft(
      scene.universe.craft(b), right, scene.universe.craft(b).part_colliders(), settings.weld
  );
  constexpr double tidal_acceleration = 1e-4;
  const physics::AssemblySteps compression{
      {a, {{}, {10}, {{tidal_acceleration, 0}}}},
      {b, {{}, {10}, {{-tidal_acceleration, 0}}}},
  };
  constexpr double settle_sec = 8;
  const auto relative = [&](const auto &neighborhood) {
    const auto first = neighborhood.assembly_motion(a).center_of_mass;
    const auto second = neighborhood.assembly_motion(b).center_of_mass;
    return orbit::StateVectors{second.position - first.position, second.velocity - first.velocity};
  };
  warm.step(compression, settle_sec, settings.substeps);
  if (!warm.has_touching_contacts(a, b))
    throw std::runtime_error("Weak compression did not retain contact");
  const auto quiet_calls = warm.last_world_steps();
  const auto start = relative(warm);
  physics::PhysicsNeighborhood promoted{origins, warm.snapshot()};
  physics::PhysicsNeighborhood cold{origins, warm.snapshot(), CollisionRepresentation::compound};
  const auto identity = CoordTransform::between(origins, warm.snapshot(), warm.snapshot());
  for (const auto id : scene.ids) {
    const auto assembly = warm.export_assembly(id);
    promoted.import_assembly(scene.universe.craft(id), assembly, identity);
    cold.import_assembly(scene.universe.craft(id), assembly, identity);
  }
  constexpr double transition_sec = 0.5;
  for (auto *neighborhood : {&warm, &cold, &promoted})
    neighborhood->step(compression, transition_sec, settings.substeps);
  const auto reference = relative(warm);
  const auto rebuilt = relative(cold);
  const auto promoted_result = relative(promoted);
  auto release = compression;
  for (auto &[id, input] : release)
    input.accelerations_m_per_s2.front().x *= -1;
  double clearance_ut{};
  constexpr double clearance_m = 0.0001;
  for (int i = 1; i <= 40; ++i) {
    warm.step(release, transition_sec, settings.substeps);
    if (relative(warm).position.x > 2 + clearance_m) {
      clearance_ut = i * transition_sec;
      break;
    }
  }
  if (clearance_ut == 0) throw std::runtime_error("The weak load reversal never cleared contact");
  const double energy = 2.5 * reference.velocity.dot(reference.velocity);
  std::cout << "quiet_duration_sec,world_calls,settled_overlap_m,relative_energy_j,"
               "cold_center_delta_m,cold_velocity_delta_mps,promoted_center_delta_m,"
               "promoted_velocity_delta_mps,clearance_after_reversal_sec\n";
  std::cout << settle_sec << ',' << quiet_calls << ',' << 2 - start.position.x << ',' << energy
            << ',' << (rebuilt.position - reference.position).length() << ','
            << (rebuilt.velocity - reference.velocity).length() << ','
            << (promoted_result.position - reference.position).length() << ','
            << (promoted_result.velocity - reference.velocity).length() << ',' << clearance_ut
            << '\n';
}

void compare_encounter_representations() {
  using namespace flop::world;
  using world::test::CollisionFixture;
  constexpr int samples = 24;
  constexpr int intervals = 8;
  std::cout
      << "fixture,representation,impact_ut_sec,normal_impulse_ns,relative_vx_mps,relative_vy_mps,"
         "relative_spin_radps,peak_committed_depth_m,peak_energy_gain_j,mean_us,p95_us\n";
  for (const bool detail : {true, false}) {
    for (auto kind :
         {CollisionFixture::Kind::centered,
          CollisionFixture::Kind::edge,
          CollisionFixture::Kind::welded}) {
      double impact{}, impulse{}, depth{}, gain{}, spin{};
      Vec2d rebound;
      std::vector<double> wall;
      for (int run = 0; run < samples; ++run) {
        CollisionFixture scene(kind, 20, 10, detail);
        auto &universe = scene.universe;
        if (const auto result = universe.step(StepRequest::service); result.blocked)
          throw std::runtime_error(result.blocked->detail);
        CollisionFixture::Measurements measured;
        double time_us{};
        std::optional<double> first;
        for (int i = 0; i < intervals; ++i) {
          const auto begin = Clock::now();
          const auto result = UniverseTickAccess::tick(universe, scene.outer_duration);
          time_us += std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
          if (result.blocked) throw std::runtime_error(result.blocked->detail);
          scene.measure_committed(result.facts, measured);
          for (const auto &fact : result.facts) {
            if (const auto *contact = std::get_if<PartCollision>(&fact)) {
              if (!first) first = contact->ut_sec;
              impulse += contact->normal_impulse_newton_sec;
            }
          }
        }
        if (!first) throw std::runtime_error("The encounter missed contact");
        impact += *first;
        depth = std::max(depth, measured.max_depth);
        gain = std::max(gain, measured.max_energy - scene.initial_energy);
        const auto a = universe.sample_live_craft(scene.ids.front()).value();
        const auto b = universe.sample_live_craft(scene.ids.back()).value();
        rebound += b.state.velocity - a.state.velocity;
        spin += universe.craft(scene.ids.back()).newtonian().angular_velocity_rad_per_s() -
                universe.craft(scene.ids.front()).newtonian().angular_velocity_rad_per_s();
        wall.push_back(time_us);
      }
      std::ranges::sort(wall);
      const auto mean = std::accumulate(wall.begin(), wall.end(), 0.0) / samples;
      std::cout << CollisionFixture::names[static_cast<std::size_t>(kind)] << ','
                << (detail ? "detailed" : "compound") << ',' << impact / samples << ','
                << impulse / samples << ',' << rebound.x / samples << ',' << rebound.y / samples
                << ',' << spin / samples << ',' << depth << ',' << gain << ',' << mean << ','
                << wall[(95 * samples + 99) / 100 - 1] << '\n';
    }
    std::vector<double> population_wall;
    for (int run = 0; run < samples; ++run) {
      auto scene = idle_scene(64, true, detail, true);
      auto &universe = *scene.universe;
      universe.submit(StepWarp{4});
      if (const auto result = universe.step(StepRequest::service); result.blocked)
        throw std::runtime_error(result.blocked->detail);
      bool impact = false;
      double time_us{};
      for (int i = 0; i < intervals; ++i) {
        const auto begin = Clock::now();
        const auto result = UniverseTickAccess::tick(universe, NOMINAL_STEP_SEC * 20 / intervals);
        time_us += std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
        if (result.blocked) throw std::runtime_error(result.blocked->detail);
        impact |= std::ranges::any_of(result.facts, [](const TickFact &fact) {
          return std::holds_alternative<PartCollision>(fact);
        });
      }
      if (!impact) throw std::runtime_error("The population encounter missed contact");
      population_wall.push_back(time_us);
    }
    std::ranges::sort(population_wall);
    const auto mean =
        std::accumulate(population_wall.begin(), population_wall.end(), 0.0) / samples;
    std::cout << "distributed-64," << (detail ? "detailed" : "compound") << ",,,,,,," << mean << ','
              << population_wall[(95 * samples + 99) / 100 - 1] << '\n';
  }
}


// Known limitation (audit f95efb7, finding 3). Elapsed real time until the
// first contact includes a different number of intervals at each approach
// speed. Cross-speed timing comparisons are deferred until event stepping
// determines the cost profile.
void measure_instant_rapid_passes() {
  using namespace flop::world;
  constexpr int samples = 24;
  std::cout << "speed_mps,warp,response,normal_impulse_ns,relative_vx_mps,diagnostics,"
               "mean_encounter_us,p95_encounter_us\n";
  for (const double speed : {100.0, 250.0, flop::physics::INSTANT_FULL_SPEED_M_PER_S, 1000.0}) {
    for (const int warp_steps : {0, 4, 5}) {
      std::vector<double> wall;
      std::string response = "none";
      double impulse = 0;
      double relative_vx = 0;
      int diagnostics = 0;
      for (int run = 0; run < samples; ++run) {
        auto scene = idle_scene(64, true, false, true, speed);
        auto &universe = *scene.universe;
        universe.submit(StepWarp{warp_steps});
        if (const auto result = universe.step(StepRequest::service); result.blocked)
          throw std::runtime_error(result.blocked->detail);
        double time_us = 0;
        bool impact = false;
        for (int i = 0; i < 40 && !impact; ++i) {
          const auto begin = Clock::now();
          const auto result = universe.step();
          time_us += std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
          if (result.blocked) throw std::runtime_error(result.blocked->detail);
          for (const auto &fact : result.facts) {
            if (const auto *contact = std::get_if<PartCollision>(&fact)) {
              if (!impact) {
                response = contact->response == CollisionResponse::instant ? "instant" : "ordinary";
                impulse += contact->normal_impulse_newton_sec;
              }
              impact = true;
            }
            if (std::holds_alternative<InstantCollisionDiagnostic>(fact)) ++diagnostics;
          }
        }
        if (!impact) throw std::runtime_error("The rapid pass missed contact");
        const auto ids = universe.craft_ids();
        relative_vx = universe.sample_live_craft(ids[1])->state.velocity.x -
                      universe.sample_live_craft(ids[0])->state.velocity.x;
        wall.push_back(time_us);
      }
      std::ranges::sort(wall);
      const auto mean = std::accumulate(wall.begin(), wall.end(), 0.0) / samples;
      std::cout << speed << ',' << (warp_steps == 0 ? 1 : warp_steps == 4 ? 20 : 50) << ','
                << response << ',' << impulse / samples << ',' << relative_vx << ','
                << static_cast<double>(diagnostics) / samples << ',' << mean << ','
                << wall[(95 * samples + 99) / 100 - 1] << '\n';
    }
  }
}

void measure_detailed_collisions() {
  using world::test::CollisionFixture;
  constexpr int repeats = 24;
  std::cout
      << "fixture,warp,expected_pairs,missed_pairs,peak_committed_depth_m,"
         "peak_gain_j,world_steps,mean_encounter_us,peak_outer_us,inconclusive_casts,"
         "invalid_motion_queries,unresolved_advances,budget_enlargements,maximum_enlargement\n";
  for (const int warp : {1, 20}) {
    for (const auto kind : CollisionFixture::kinds) {
      double total_time = 0;
      double peak_outer = 0;
      double worst_depth = 0;
      double worst_gain = 0;
      int most_steps = 0;
      world::ContactRefinementStats peak_stats;
      std::size_t misses = 0;
      using Kind = CollisionFixture::Kind;
      const int expected =
          kind == Kind::clear                                                        ? 0
          : kind == Kind::three || kind == Kind::stress || kind == Kind::fast_stress ? 2
                                                                                     : 1;
      for (int run = 0; run < repeats; ++run) {
        CollisionFixture scene(kind, warp);
        auto &universe = scene.universe;
        (void)universe.step(world::StepRequest::service);
        int steps = 0;
        CollisionFixture::Measurements measured;
        world::ContactRefinementStats stats;
        for (int outer = 0; outer < (warp == 1 ? 20 : 8); ++outer) {
          const auto start = Clock::now();
          const auto tick = UniverseTickAccess::tick(universe, scene.outer_duration);
          const double wall =
              std::chrono::duration<double, std::micro>(Clock::now() - start).count();
          if (tick.blocked) throw std::runtime_error(tick.blocked->detail);
          total_time += wall;
          peak_outer = std::max(peak_outer, wall);
          scene.measure_committed(tick.facts, measured);
          if (const auto *local =
                  UniversePhysicsAccess::neighborhood(universe, scene.ids.front())) {
            steps += local->last_world_steps();
            const auto outer_stats = local->contact_refinement_stats();
            stats.inconclusive_casts += outer_stats.inconclusive_casts;
            stats.invalid_motion_queries += outer_stats.invalid_motion_queries;
            stats.unresolved_advances += outer_stats.unresolved_advances;
            stats.budget_enlargements += outer_stats.budget_enlargements;
            stats.maximum_enlargement =
                std::max(stats.maximum_enlargement, outer_stats.maximum_enlargement);
          }
        }
        most_steps = std::max(most_steps, steps);
        const auto pairs =
            expected ? scene.expected_contacts() : decltype(scene.expected_contacts()){};
        std::vector<std::pair<world::CraftId, world::CraftId>> missed;
        std::ranges::set_difference(pairs, measured.contacts, std::back_inserter(missed));
        misses = std::max(misses, missed.size());
        if (!std::ranges::includes(pairs, measured.contacts))
          throw std::runtime_error("Unexpected collision in detailed fixture");
        worst_depth = std::max(worst_depth, measured.max_depth);
        worst_gain = std::max(worst_gain, measured.max_energy - scene.initial_energy);
        peak_stats.inconclusive_casts =
            std::max(peak_stats.inconclusive_casts, stats.inconclusive_casts);
        peak_stats.invalid_motion_queries =
            std::max(peak_stats.invalid_motion_queries, stats.invalid_motion_queries);
        peak_stats.unresolved_advances =
            std::max(peak_stats.unresolved_advances, stats.unresolved_advances);
        peak_stats.budget_enlargements =
            std::max(peak_stats.budget_enlargements, stats.budget_enlargements);
        peak_stats.maximum_enlargement =
            std::max(peak_stats.maximum_enlargement, stats.maximum_enlargement);
      }
      std::cout << CollisionFixture::names[static_cast<std::size_t>(kind)] << ',' << warp << ','
                << expected << ',' << misses << ',' << worst_depth << ',' << worst_gain << ','
                << most_steps << ',' << total_time / repeats << ',' << peak_outer << ','
                << peak_stats.inconclusive_casts << ',' << peak_stats.invalid_motion_queries << ','
                << peak_stats.unresolved_advances << ',' << peak_stats.budget_enlargements << ','
                << peak_stats.maximum_enlargement << '\n';
    }
  }
}

void measure_collision_index() {
  struct Shape {
    std::size_t id;
    b2AABB bounds;
  };
  std::vector<Shape> fixture;
  // Two 2 m boxes closing at 300 m/s for 1/24 s per row, separated
  // from the next encounter by 3 m. Include the production search pad.
  constexpr float half = 1.02f;
  constexpr float travel = 300.0f / 24.0f;
  constexpr std::size_t pairs = 128;
  for (std::size_t index = 0; index < pairs; ++index) {
    const float y = 3.0f * static_cast<float>(index);
    fixture.push_back({2 * index, {{-half, y - half}, {half, y + half}}});
    fixture.push_back({2 * index + 1, {{-half, y - half}, {travel + half, y + half}}});
  }

  using Pair = std::pair<std::size_t, std::size_t>;
  std::vector<Pair> indexed;
  std::vector<Pair> brute;
  auto working = fixture;
  const auto sweep = [&] {
    indexed.clear();
    physics::visit_swept_overlaps(std::span(working), [&](const Shape &a, const Shape &b) {
      indexed.emplace_back(std::min(a.id, b.id), std::max(a.id, b.id));
    });
  };
  const auto reference = [&] {
    brute.clear();
    for (auto a = fixture.begin(); a != fixture.end(); ++a)
      for (auto b = a + 1; b != fixture.end(); ++b)
        if (physics::swept_bounds_overlap(a->bounds, b->bounds)) brute.emplace_back(a->id, b->id);
  };
  sweep();
  reference();
  std::ranges::sort(indexed);
  if (indexed != brute || brute.size() != pairs)
    throw std::runtime_error("Collision index differs from reference");

  constexpr int samples = 4000;
  const auto indexed_time = time_samples(samples, [&](int) {
    std::ranges::copy(fixture, working.begin());
    sweep();
  });
  const auto brute_time = time_samples(samples, [&](int) { reference(); });
  std::cout << "search,shapes,pairs,mean_us,p95_us\n"
            << "indexed," << fixture.size() << ',' << pairs << ',' << indexed_time.mean_us << ','
            << indexed_time.p95_us << '\n'
            << "brute," << fixture.size() << ',' << pairs << ',' << brute_time.mean_us << ','
            << brute_time.p95_us << '\n';
}
} // namespace

int main(int argc, char **argv) try {
  if (argc == 2 && std::string_view(argv[1]) == "--idle-neighborhoods") {
    measure_idle_neighborhoods();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--distributed-neighborhoods") {
    measure_distributed_neighborhoods(true);
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--distributed-rails") {
    measure_distributed_neighborhoods(false);
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--compare-quiet-contacts") {
    compare_quiet_contacts();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--compare-encounter-representations") {
    compare_encounter_representations();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--instant-rapid-passes") {
    measure_instant_rapid_passes();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--detailed-collisions") {
    measure_detailed_collisions();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--collision-index") {
    measure_collision_index();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--controlled-residency") {
    compare_controlled_residency();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--detailed-contact-rebuild") {
    measure_detailed_contact_rebuild();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--repeated-wake") {
    measure_repeated_wake();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--wake-divergence") {
    measure_wake_divergence();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--controlled-wake-step") {
    measure_controlled_wake_step();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--reconstruction-by-parts") {
    measure_reconstruction_by_parts();
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--world-lifecycle") {
    measure_world_lifecycle();
    return 0;
  }
  if (argc > 2 || (argc == 2 && std::string_view(argv[1]) == "--help")) {
    std::cerr << "Usage: flop_physics_benchmark [scenario.yaml | --idle-neighborhoods | "
                 "--distributed-neighborhoods | --distributed-rails | --world-lifecycle |\n"
                 "--controlled-residency | --controlled-wake-step | --reconstruction-by-parts |\n"
                 "--wake-divergence | --detailed-contact-rebuild | --repeated-wake |\n"
                 "--detailed-collisions | --compare-encounter-representations | "
                 "--compare-quiet-contacts | --collision-index | --instant-rapid-passes]\n";
    return argc > 2 ? 2 : 0;
  }
  auto scenario = load_scenario(FLOP_BENCHMARK_SCENARIO);
  if (argc == 2) scenario = load_scenario(std::filesystem::absolute(argv[1]), std::move(scenario));
  std::cout << "weld,step_mode,warp,base_tick_hz,ticks,total_tick_ms,mean_frame_ms,p95_frame_ms,"
               "peak_weld_mm,peak_weld_deg,settled_after_sec,final_velocity_error_m_per_s,"
               "spin_after_pulse_rad_per_s,outer_step_ms,final_position_error_m,"
               "heading_error_at_cutoff_deg,final_heading_error_deg\n";
  bool failed = false;
  for (const auto &profile : scenario.welds) {
    const auto reference = measure(scenario, profile, StepMode::fixed, 1);
    for (const int warp : scenario.warps) {
      for (const auto mode : {StepMode::fixed, StepMode::scaled}) {
        const char *label = mode == StepMode::fixed ? "fixed" : "scaled";
        try {
          const auto result = mode == StepMode::fixed && warp == 1
                                  ? reference
                                  : measure(scenario, profile, mode, warp);
          const auto count = result.frame_ms.size();
          const auto p95 = result.frame_ms.at((95 * count + 99) / 100 - 1);
          std::cout << std::quoted(profile.name) << ',' << label << ',' << warp << ','
                    << scenario.tick_hz << ',' << result.ticks << ',' << result.wall_ms << ','
                    << result.wall_ms / count << ',' << p95 << ','
                    << result.peak.linear_meters * 1000 << ','
                    << result.peak.angular_rad * RAD_TO_DEG << ',';
          if (result.settled) std::cout << result.settle_sec;
          std::cout << ',' << (result.state.velocity - reference.state.velocity).length() << ','
                    << result.spin_after_pulse_rad_per_s << ',' << result.tick_sec * 1000 << ','
                    << (result.state.position - reference.state.position).length() << ',';
          if (result.heading_error_at_cutoff_deg) std::cout << *result.heading_error_at_cutoff_deg;
          std::cout << ',';
          if (result.final_heading_error_deg) std::cout << *result.final_heading_error_deg;
          std::cout << '\n';
        } catch (const std::exception &error) {
          std::cerr << profile.name << ' ' << label << ' ' << warp << "x: " << error.what() << '\n';
          failed = true;
        }
      }
    }
  }
  return failed ? 1 : 0;
} catch (const std::exception &error) {
  std::cerr << "flop_physics_benchmark: " << error.what() << '\n';
  return 1;
}
