#pragma once

#include <map>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "flop/app/tick_scheduler.hpp"
#include "flop/config/asset_path.hpp"
#include "flop/config/body_visual_config.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/pilot_sample.hpp"
#include "flop/world/universe.hpp"

namespace flop::app {

// the loaded first flight scene: a populated Universe plus the per-body visual
// configs the renderer reads. Universe is non-movable and holds craft back-pointers,
// so it is owned here behind a unique_ptr and handed out by reference.
struct GameScene {
  std::unique_ptr<world::Universe> universe;
  std::vector<config::BodyVisualConfig> body_visuals;
  std::vector<world::CraftId> craft;
  std::optional<world::CraftId> physics_preview_craft;
  // inbound crossing already announced for each pair, independent of forecast revisions
  std::map<std::pair<world::CraftId, world::CraftId>, double> warned_entries;
};

// the save loaded at startup. a later menu can choose among saves; for now the
// first scene always loads the orbital test save.
[[nodiscard]] inline config::AssetPath scene_save_path() {
  return config::AssetPath("assets/saves/orbital_test.yaml");
}

// Discover bodies and load resources, then load the save with its referenced
// part types and add every craft to the Universe.
[[nodiscard]] GameScene load_game_scene(
    const config::AssetResolver &resolver, bool local_physics_preview = false
);

// restore pilot control and the full solver at the committed stop time
void finish_warp_stop(GameScene &scene, TickScheduler &scheduler, TickSchedule &schedule);

// Apply frame commands and select the motion regime at the committed UT.
[[nodiscard]] TickSchedule schedule_scene_ticks(
    GameScene &scene,
    TickScheduler &scheduler,
    SchedulerActions actions,
    double real_dt,
    std::span<const world::PilotSample> samples = {},
    std::vector<world::CommandRouter::Result> *results = nullptr
);

} // namespace flop::app
