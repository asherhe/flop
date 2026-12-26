// Opt-in Windows benchmark. Build with the tests preset and target
// flop_orbit_performance. Run from the checkout root.
// Timing medians and requested heap bytes are diagnostics, with no pass threshold.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <new>
#include <string_view>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include "flop/app/game_scene.hpp"
#include "flop/app/tick_scheduler.hpp"
#include "flop/orbit/origin.hpp"
#include "flop/orbit/prediction/encounter.hpp"
#include "flop/orbit/prediction/patched_conics.hpp"
#include "flop/view/map_scene.hpp"
#include "flop/view/trajectory_path.hpp"
#include "flop/world/universe.hpp"

// Count requested bytes for ordinary C++ heap allocations during a single call.
// The live and peak measurements include allocations made by the result vectors.
namespace heap {
struct Stats {
  std::size_t calls{};
  std::size_t active{};
  std::size_t peak{};
};
struct Allocation {
  void *pointer;
  std::size_t size;
};
constexpr std::size_t slot_count = 16384;
std::array<Allocation, slot_count> allocations;
Stats stats;
bool enabled{};
bool overflow{};

Allocation *find(void *pointer) {
  const auto hash = reinterpret_cast<std::uintptr_t>(pointer) >> 4;
  for (std::size_t i = 0; i < slot_count; ++i) {
    auto &slot = allocations[(hash + i) % slot_count];
    if (!slot.pointer || slot.pointer == pointer) {
      return &slot;
    }
  }
  overflow = true;
  return nullptr;
}
void reset() {
  allocations.fill({});
  stats = {};
  overflow = false;
}
void *allocate(std::size_t bytes) {
  void *pointer = std::malloc(std::max(bytes, std::size_t{1}));
  if (!pointer) throw std::bad_alloc();
  if (enabled) {
    if (auto *slot = find(pointer)) {
      *slot = {pointer, bytes};
      ++stats.calls;
      stats.active += bytes;
      stats.peak = std::max(stats.peak, stats.active);
    }
  }
  return pointer;
}
void release(void *pointer) noexcept {
  if (enabled && pointer) {
    if (auto *slot = find(pointer); slot && slot->pointer == pointer) {
      stats.active -= slot->size;
      // Keep the key until reset so lookups past this slot remain valid.
      slot->size = 0;
    }
  }
  std::free(pointer);
}
} // namespace heap

void *operator new(std::size_t bytes) {
  return heap::allocate(bytes);
}
void *operator new[](std::size_t bytes) {
  return heap::allocate(bytes);
}
void operator delete(void *pointer) noexcept {
  heap::release(pointer);
}
void operator delete[](void *pointer) noexcept {
  heap::release(pointer);
}
void operator delete(void *pointer, std::size_t) noexcept {
  heap::release(pointer);
}
void operator delete[](void *pointer, std::size_t) noexcept {
  heap::release(pointer);
}

namespace {
using namespace flop;
using namespace flop::orbit;
using Clock = std::chrono::steady_clock;

constexpr OriginId ROOT{1};
constexpr double MU = 1e8;
constexpr OrbitState MOON{0, {{10000, 0}, {0, 100}}, ROOT};
constexpr OrbitState FLYBY{0, {{10075, -600}, {0, 140}}, ROOT};
volatile double sink{};

struct Outcome {
  double through;
  std::size_t events;
};

template <class Operation> void run(std::string_view label, int repetitions, Operation operation) {
  sink = operation().through;
  std::array<double, 7> times;
  for (auto &elapsed : times) {
    const auto start = Clock::now();
    for (int i = 0; i < repetitions; ++i) {
      const auto sample = operation();
      sink = sample.through + static_cast<double>(sample.events);
    }
    const auto stop = Clock::now();
    elapsed = std::chrono::duration<double, std::micro>(stop - start).count() / repetitions;
  }
  std::ranges::sort(times);

  heap::reset();
  heap::enabled = true;
  const Outcome outcome = operation();
  heap::enabled = false;
  if (heap::overflow) std::abort();
  std::cout << label << ',' << times[3] << ',' << times.back() << ',' << heap::stats.calls << ','
            << heap::stats.peak << ',' << heap::stats.active << ',' << outcome.through << ','
            << outcome.events << '\n';
}

Outcome soi(SOISearchResult result) {
  return {result.searched_through, result.crossing_ut.has_value()};
}

OrbitState circular(double radius, double phase = 0) {
  const double speed = std::sqrt(MU / radius);
  return {0, {Vec2d{radius, 0}.rotate(phase), Vec2d{0, speed}.rotate(phase)}, ROOT};
}

OriginHierarchy one_body(double mu, OrbitState center, double radius) {
  return OriginHierarchy({{"root", mu, {}, {}, 0}, {"moon", 5e4, "root", center, radius}});
}

OriginHierarchy siblings(bool early_first) {
  std::vector<OriginDefinition> definitions{{"root", MU, {}, {}, 0}};
  for (int i = 0; i < 8; ++i) {
    const bool early = early_first ? i == 0 : i == 7;
    const double phase = early ? 0.13 : 2.3 + i * 0.12;
    definitions.push_back({"moon_" + std::to_string(i), 5e4, "root", circular(10000, phase), 1500});
  }
  return OriginHierarchy(std::move(definitions));
}

void core_cases(bool full) {
  {
    constexpr double mu = 8.82e13;
    constexpr double radius = 3e6;
    const OriginHierarchy system({{"root", mu, {}, {}, 0}});
    const auto root = system.origin_id("root");
    const OrbitState near_radial{0, {{radius, 0}, {-1000, 1}}, root};
    const OrbitState target{0, {{0, radius * 2}, {-std::sqrt(mu / (radius * 2)), 0}}, root};
    const double end = geometry(mu, near_radial).period;
    const OrbitPatchSegments coverage{{{near_radial, 0, end}}, end};
    run("near-radial-sampling", 30, [&] {
      const auto result = view::sample_trajectory_paths(coverage, system, 0, end);
      return Outcome{end, result.paths.empty() ? 0 : result.paths.front().samples.size()};
    });
    run("near-radial-encounter", 30, [&] {
      const auto result = closest_approaches(system, near_radial, target, 0, end);
      return Outcome{result.searched_through, result.encounters.size()};
    });
    const OrbitState radial{0, {{radius, 0}, {-1000, 0}}, root};
    run("radial-encounter", 30, [&] {
      const auto result = closest_approaches(system, radial, target, 0, end);
      return Outcome{result.searched_through, result.encounters.size()};
    });
  }
  const auto flyby = one_body(MU, MOON, 150);
  const auto moon = flyby.origin_id("moon");
  const auto wide_orbit = circular(9000, -0.2);
  const auto same = OrbitState{0, {{0, 10000}, {-100, 0}}, ROOT};
  run("radial-prune", 10000, [&] { return soi(first_soi_entry(flyby, wide_orbit, moon, 0, 800)); });
  run("typical-entry", 400, [&] { return soi(first_soi_entry(flyby, FLYBY, moon, 0, 25)); });
  run("three-patch-flyby", 200, [&] {
    const auto result = build_patches(flyby, FLYBY, 0, 60);
    return Outcome{result.searched_through, result.patches.size() - 1};
  });
  run("one-conjunction", 80, [&] {
    const auto result = closest_approaches(flyby, wide_orbit, MOON, 0, 220);
    return Outcome{result.searched_through, result.encounters.size()};
  });
  run("constant-separation", 20, [&] {
    const auto result = closest_approaches(flyby, same, MOON, 0, 628.3185307179587);
    return Outcome{result.searched_through, result.encounters.size()};
  });
  const OrbitState grazing{0, {{-1, 0}, {0, -0.5}}, ROOT};
  const OrbitState subject{0, {{1, 0}, {0, 1.49999}}, ROOT};
  const auto narrow = one_body(1, grazing, 2 - 1e-10);
  const auto narrow_target = narrow.origin_id("moon");
  run("missed-graze-audit", 50, [&] {
    return soi(first_soi_entry(narrow, subject, narrow_target, -0.002, 0.02));
  });
  run("bracketed-graze-audit", 50, [&] {
    return soi(first_soi_entry(narrow, subject, narrow_target, -0.002, 0.008));
  });
  for (bool early_first : {true, false}) {
    const auto system = siblings(early_first);
    const auto craft = circular(9000);
    run(early_first ? "8-siblings-hit-first" : "8-siblings-hit-last", 8, [&] {
      const auto result = next_soi_transition(system, craft, 0, 800);
      return Outcome{result.searched_through, result.transition.has_value()};
    });
  }
  const auto outside = circular(10150 + 1e-11, 1.57);
  run("entry-budget-1024", 30, [&] {
    return soi(first_soi_entry(flyby, outside, moon, 0, 1e8, 1024));
  });
  if (full) {
    run("entry-budget-250000", 1, [&] {
      return soi(first_soi_entry(flyby, outside, moon, 0, 2e6));
    });
  }
}

void flight_scene() {
  auto scene = app::load_game_scene(config::AssetResolver(FLOP_FIXTURES "/flight-v1"));
  auto &world = *scene.universe;
  const auto id = scene.craft.front();
  const auto &origins = world.orbital_origins();
  const auto seed = world.craft(id).orbit_state();
  const double begin = world.ut_sec();
  const double mu = origins.origin(seed.origin_id).gravitational_parameter;
  const double period = geometry(mu, seed).period;
  const auto forecast = [&](double duration, std::size_t budget) {
    const auto result = build_patches(origins, seed, begin, begin + duration, budget);
    return Outcome{result.searched_through, result.patches.size() - 1};
  };
  constexpr double tick_sec = app::TickScheduler::REAL_TIME_STEP_SEC;
  run("flight-v1-patch-one-tick", 10000, [&] {
    return forecast(tick_sec, DEFAULT_ENCOUNTER_STEP_LIMIT);
  });
  run("flight-v1-patch-max-warp", 10000, [&] {
    return forecast(tick_sec * world::Universe::warp_ladder().back(), DEFAULT_ENCOUNTER_STEP_LIMIT);
  });
  run("flight-v1-patch-one-orbit", 10000, [&] { return forecast(period, 1024); });
  const auto target = origins.origin_id("Mozza");
  const auto &body = origins.origin(target).orbit_about_parent.value();
  run("flight-v1-one-orbit-vs-mozza", 150, [&] {
    const auto result = closest_approaches(origins, seed, body, begin, begin + period, 1024);
    return Outcome{result.searched_through, result.encounters.size()};
  });

  run("flight-v1-map-cold", 75, [&] {
    view::MapTrajectory map;
    auto paths = map.update(world, id);
    const auto events = map.encounters(world, view::Focus{std::string("Mozza")});
    sink = static_cast<double>(paths.size());
    return Outcome{map.coverage().encounter_through, events.size()};
  });
  view::MapTrajectory map;
  (void)map.update(world, id);
  const view::Focus focus{std::string("Mozza")};
  (void)map.encounters(world, focus);
  run("flight-v1-map-cached", 10000, [&] {
    const auto paths = map.update(world, id);
    const auto events = map.encounters(world, focus);
    sink = static_cast<double>(paths.size());
    return Outcome{map.coverage().encounter_through, events.size()};
  });
}

void map_cases() {
  world::Universe world(
      {.bodies = {
           {"Root", 1, 1, 86400, {}},
           {"Target", 0.01, 0.01, 86400, world::BodyOrbitConfig{"Root", 1, 0, 0, 0, 0}},
       }}
  );
  const auto root = world.origin_id("Root");
  const OrbitState subject{0, {{100, 0}, {0, 0.1}}, root};
  const view::Focus target{std::string("Target")};
  const auto path_at = [&](double horizon) {
    return view::TrajectoryPath{
        root, {{0, {100, 0}}, {horizon, {100, 0}}}, false, {}, 0, 0, subject
    };
  };
  const auto update = [&](auto &forecast, const auto &path) {
    const auto events = forecast.update(
        world, world::CraftId::invalid, target, {&path, 1}, path.samples.back().ut_sec
    );
    return Outcome{forecast.searched_through(), events.size()};
  };
  const auto short_path = path_at(20);
  run("map-short-first-update", 50, [&] {
    view::MapEncounterForecast cache;
    return update(cache, short_path);
  });
  const auto long_path = path_at(6283.185307179588);
  run("map-dense-first-update", 30, [&] {
    view::MapEncounterForecast cache;
    return update(cache, long_path);
  });
  const auto partial = path_at(200);
  view::MapEncounterForecast cache;
  update(cache, partial);
  const auto before = cache.searched_through();
  run("map-resume-one-slice", 25, [&] {
    auto copy = cache;
    return update(copy, partial);
  });
  std::cout << "# resume starts at UT " << before << '\n';
  view::MapEncounterForecast full;
  for (int i = 0; i < 100; ++i)
    update(full, long_path);
  const auto result = update(full, long_path);
  std::cout << "# dense cached markers " << result.events << ", logical bytes "
            << result.events * sizeof(view::MapEncounter) << '\n';
  run("map-dense-cache-hit", 5000, [&] { return update(full, long_path); });
  // Persist the output vector to measure the total retained heap after a complete
  // dense forecast as well as the transient allocation peak.
  view::MapEncounterForecast persistent;
  heap::reset();
  heap::enabled = true;
  Outcome finished{};
  const auto start = Clock::now();
  for (int i = 0; i < 100; ++i)
    finished = update(persistent, long_path);
  const auto elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  heap::enabled = false;
  if (heap::overflow) std::abort();
  std::cout << "map-dense-100-updates," << elapsed << ',' << elapsed << ',' << heap::stats.calls
            << ',' << heap::stats.peak << ',' << heap::stats.active << ',' << finished.through
            << ',' << finished.events << '\n';
}
} // namespace

int main(int argc, char **argv) {
  const bool full = argc == 1 || std::string_view(argv[1]) != "--short";
  DWORD_PTR process_mask{};
  DWORD_PTR system_mask{};
  if (GetProcessAffinityMask(GetCurrentProcess(), &process_mask, &system_mask)) {
    const DWORD_PTR first_cpu = process_mask & (~process_mask + 1);
    (void)SetThreadAffinityMask(GetCurrentThread(), first_cpu);
  }
  std::cout << std::fixed << std::setprecision(3)
            << "case,median_us,max_batch_us,allocations,peak_heap_B,live_heap_B,through,events\n";
  std::cout << std::unitbuf;
  flight_scene();
  core_cases(full);
  map_cases();
}
