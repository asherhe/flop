#include "support/orbital_scene.hpp"

#include <numbers>

#include "flop/app/orbital_test_physics.hpp"

namespace flop::test {
world::UniverseConfig orbital_system() {
  return {
      .bodies =
          {{"Sun", 6e8, 286, 614 * 3600, {}},
           {"Hamswell", 3e6, 9.8, 86400, world::BodyOrbitConfig{"Sun", 9.2e10, 0.015, 0, 0, 0}}},
      .resources = {
          {"Hydrazine", "Fuel", 1, craft::ResourceFlow::stage},
          {"NTO", "Oxidizer", 1, craft::ResourceFlow::stage}
      }
  };
}

std::vector<craft::PartTypeConfig> stack_types() {
  using namespace craft;
  const std::vector<AttachmentNodeConfig> nodes{{"top", {0, 1}}, {"bottom", {0, -1}}};
  return {
      {"Pod", "Pod", 800, true, nodes, {}, {{{{-0.95, -1}, {0.95, -1}, {0.55, 1}, {-0.55, 1}}}}},
      {"Tank", "Tank", 600, true, nodes, {}, {{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}},
      {"Engine",
       "Engine",
       1200,
       true,
       {{"top", {0, 0.75}}, {"bottom", {0, -0.75}}},
       {},
       {{{{-0.75, 0.1}, {0.75, 0.1}, {0.75, 0.75}, {-0.75, 0.75}},
         {{-1, -0.75}, {1, -0.75}, {0.4, 0.1}, {-0.4, 0.1}}}}}
  };
}

craft::CraftConfig powered_stack(std::string prefix) {
  using namespace craft::plugin;
  const auto sprite = [&](std::string id, double height) {
    return PartPluginConfig{
        "SpritePlugin", true, SpriteConfig{{"material:craft/lit_sprite"}, {2, height}}, prefix + id
    };
  };
  const LightConfig lamp{{0, -0.25}, {1, 0.5, 0.2, 1}, 2, 0, 4, 0.7, 1, 1.5};
  auto exhaust = lamp;
  exhaust.strength = 0;
  ParticleConfig plume;
  plume.lifetime_sec = {0.3, 0.5};
  plume.rate_per_sec = {200, 300};
  plume.start_size_meters = {0.2, 0.4};
  plume.start_speed_m_per_s = {12, 20};
  plume.spin_rad_per_s = {-3, 3};
  plume.color = KeyCurve<Color>({{0, {1, 1, 1, 1}}, {1, {1, 0, 0, 1}}});
  plume.alpha = KeyCurve<double>({{0, 1}, {1, 0}});
  plume.intensity = KeyCurve<double>({{0, 2}, {1, 1}});
  plume.size = KeyCurve<double, SmoothInterpolation>({{0, 1}, {1, 0}});
  EngineConfig motor{
      1000,
      100000,
      {0, 1},
      {{"NTO", 1.5}, {"Hydrazine", 1}},
      12,
      0.7,
      1.9,
      {prefix + "core", prefix + "trail"},
      {0, -0.75},
      std::numbers::pi,
      8,
      12
  };
  ResourceConfig fuel{
      {{"NTO", 3600}, {"Hydrazine", 2400}},
      {{"NTO", 1800}, {"Hydrazine", 1200}},
      {{"NTO", 0}, {"Hydrazine", 0}},
      {"NTO", "Hydrazine"}
  };
  return {
      .name = "Probe",
      .orbit =
          craft::CraftOrbitState{
              "Hamswell",
              {{-1775017.642566629, 2763005.5625398336}, {-4632.602307965213, -2535.239056863811}},
              0
          },
      .initial_attitude = {2.7, -1000},
      .parts =
          {{"Pod",
            prefix + "pod",
            "Pod",
            {},
            0,
            {{"bottom", prefix + "tank", "top"}},
            {sprite("pod-image", 2),
             {"CommandPlugin", true, CommandConfig{true}, prefix + "pilot"},
             {"ReactionWheelPlugin", true, ReactionWheelConfig{5000}, prefix + "wheel"},
             {"LightPlugin", true, lamp, prefix + "lamp"}}},
           {"Tank",
            prefix + "tank",
            "Tank",
            {0, -2},
            0,
            {{"top", prefix + "pod", "bottom"}, {"bottom", prefix + "engine", "top"}},
            {sprite("tank-image", 2), {"ResourceContainerPlugin", true, fuel, prefix + "fuel"}}},
           {"Engine",
            prefix + "engine",
            "Engine",
            {0, -3.75},
            0,
            {{"top", prefix + "tank", "bottom"}},
            {sprite("engine-image", 1.5),
             {"EnginePlugin", true, motor, prefix + "motor"},
             {"LightPlugin", true, exhaust, prefix + "exhaust"},
             {"ParticlePlugin", true, plume, prefix + "core"},
             {"ParticlePlugin", true, plume, prefix + "trail"}}}},
      .plugins_resolved = true,
      .persistent_instance = true
  };
}

app::GameScene orbital_scene(bool preview) {
  app::GameScene scene;
  auto config = orbital_system();
  for (const auto &body : config.bodies)
    scene.body_visuals.push_back({body.name, body.orbit ? "#438ace" : "#f9b627", {}, {}, {}});
  scene.universe = std::make_unique<world::Universe>(std::move(config));
  auto &world = *scene.universe;
  const auto id = world.add_craft(powered_stack(), stack_types());
  scene.craft.push_back(id);
  if (preview) {
    scene.physics_preview_craft = id;
    world.enable_local_physics(
        id,
        id,
        world.craft(id).part_colliders(),
        app::ORBITAL_TEST_PREVIEW_WELD,
        {100, 10},
        app::ORBITAL_TEST_SUBSTEPS,
        world::LocalPhysicsPolicy::event_driven
    );
  }
  return scene;
}
} // namespace flop::test
