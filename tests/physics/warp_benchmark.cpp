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
#include "flop/world/comoving_frame.hpp"
#include "flop/world/control_session.hpp"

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

IdleScene idle_scene(int count, bool distributed, bool controlled = true) {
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
  const auto add_idle = [&](const char *body, double radius, double angle, int index) {
    auto craft = flop::test::powered_stack("idle-" + std::to_string(index) + "-");
    const auto origin = universe->origin_id(body);
    const auto mu = universe->orbital_origins().origin(origin).gravitational_parameter;
    craft.orbit = flop::craft::CraftOrbitState{
        body,
        {Vec2d{radius, 0}.rotate(angle), Vec2d{0, std::sqrt(mu / radius)}.rotate(angle)},
        0,
    };
    const auto id = universe->add_craft(std::move(craft), flop::test::stack_types());
    if (controlled) (void)universe->open_control(id).value();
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
  if (argc == 2 && std::string_view(argv[1]) == "--world-lifecycle") {
    measure_world_lifecycle();
    return 0;
  }
  if (argc > 2 || (argc == 2 && std::string_view(argv[1]) == "--help")) {
    std::cerr << "Usage: flop_physics_benchmark [scenario.yaml | --idle-neighborhoods | "
                 "--distributed-neighborhoods | --distributed-rails | --world-lifecycle]\n";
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
