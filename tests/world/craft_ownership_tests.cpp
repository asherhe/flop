// Universe craft ownership: stable ids, stable addresses across growth, and
// clean failure for stale ids. These exercise the boundary added for the SDL
// application build, not the simulation stepping (covered elsewhere).

#include <algorithm>
#include <cmath>
#include <concepts>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <stdexcept>
#include <utility>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "flop/craft/config.hpp"
#include "flop/craft/craft.hpp"
#include "flop/craft/ids.hpp"
#include "flop/craft/plugins/plugins.hpp"
#include "flop/craft/resource_type_config.hpp"
#include "flop/world/craft_id.hpp"
#include "flop/world/universe.hpp"

#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

namespace {

using flop::craft::CraftConfig;
using flop::craft::PartTypeConfig;
using flop::craft::ResourceFlow;
using flop::craft::ResourceTypeConfig;
using flop::world::BodyConfig;
using flop::world::CraftId;
using flop::world::Universe;

// a single infinite-SOI root body the craft can orbit
BodyConfig root_body() {
  return {"Hamswell", 1.5e6, 4 * 9.8, 86400, {}};
}

std::vector<ResourceTypeConfig> resource_types() {
  return {{"NTO", "N2O4", 1.0, ResourceFlow::stage}};
}

PartTypeConfig pod_type() {
  return {"Pod", "Pod", 800, true, {{"bottom", {0, -1}}}};
}

// a minimal one-part craft orbiting the root body
CraftConfig craft_config(const char *name) {
  CraftConfig config{
      name,
      flop::craft::CraftOrbitState{"Hamswell", {{3.0e6, 0}, {0, 5000}}, 0},
      {0.0, 0.0},
      {{"Pod", "pod_1", "Pod", {0, 0}, 0, {}, {}}},
  };
  config.plugins_resolved = true;
  return config;
}

} // namespace

TEST_CASE("Universe starts empty and assigns increasing craft ids") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  CHECK(universe.craft_count() == 0);
  CHECK(universe.craft_ids().empty());

  const CraftId first = universe.add_craft(craft_config("First"), {pod_type()});
  const CraftId second = universe.add_craft(craft_config("Second"), {pod_type()});

  CHECK(static_cast<std::uint64_t>(first) == 1);
  CHECK(static_cast<std::uint64_t>(second) == 2);
  CHECK(first != second);
  CHECK(universe.craft_count() == 2);
  CHECK(universe.craft_ids() == std::vector<CraftId>{first, second});
  CHECK(universe.craft(first).name() == "First");
  CHECK(universe.craft(second).name() == "Second");
}

TEST_CASE("Craft keep their address and id as storage grows") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId first = universe.add_craft(craft_config("First"), {pod_type()});
  const flop::craft::Craft *first_address = &universe.craft(first);

  // add enough craft to force any contiguous container to reallocate
  for (int index = 0; index < 64; ++index) {
    universe.add_craft(craft_config("Filler"), {pod_type()});
  }

  // the originally returned id still resolves to the same craft object
  CHECK(&universe.craft(first) == first_address);
  CHECK(universe.craft(first).name() == "First");
  CHECK(universe.craft_count() == 65);
}

TEST_CASE("Universe craft views yield live references in insertion order") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  CHECK(universe.crafts().empty());

  const auto first = universe.add_craft(craft_config("First"), {pod_type()});
  const auto second = universe.add_craft(craft_config("Second"), {pod_type()});

  auto editable = universe.crafts();
  auto observed = std::as_const(universe).crafts();
  static_assert(
      std::same_as<std::ranges::range_reference_t<decltype(editable)>, flop::craft::Craft &>
  );
  static_assert(
      std::same_as<std::ranges::range_reference_t<decltype(observed)>, const flop::craft::Craft &>
  );

  REQUIRE(observed.size() == 2);
  auto entry = observed.begin();
  CHECK(&*entry++ == &universe.craft(first));
  CHECK(&*entry == &universe.craft(second));

  for (auto &craft : editable) {
    craft.control().set_throttle(0.25);
  }
  CHECK(universe.craft(first).control().throttle() == 0.25);
  CHECK(universe.craft(second).control().throttle() == 0.25);
}

TEST_CASE("Universe rejects stale and never-assigned craft ids") {
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const CraftId valid = universe.add_craft(craft_config("Only"), {pod_type()});

  CHECK(universe.find_craft(valid) != nullptr);
  // an id past the high-water mark was never assigned
  const auto future = static_cast<CraftId>(static_cast<std::uint64_t>(valid) + 1000);
  CHECK(universe.find_craft(future) == nullptr);
  CHECK(universe.find_craft(CraftId::invalid) == nullptr);
  CHECK_FALSE(universe.sample_live_craft(future));
  CHECK_FALSE(universe.sample_live_craft(CraftId::invalid, universe.origin_id("Hamswell")));
  CHECK_FALSE(universe.sample_live_craft(valid, flop::orbit::OriginId{}));
  CHECK_THROWS_AS(universe.craft(future), std::out_of_range);
  CHECK_THROWS_AS(universe.craft(CraftId::invalid), std::out_of_range);
}

namespace {

using namespace flop;
using namespace flop::craft;
using namespace flop::craft::plugin;
using namespace flop::world;

struct StagingStack {
  CraftConfig config;
  std::vector<PartTypeConfig> types;
};

StagingStack staging_stack(bool command_on_booster, bool redundant_link, bool radial = false) {
  auto config = craft_config("Staging stack");
  config.initial_attitude = {radial ? 0.0 : -std::numbers::pi / 2, 0.0};
  auto &upper = config.parts.front();
  const Vec2d axis = radial ? Vec2d{1, 0} : Vec2d{0, -1};
  upper.attachments = {{"release", "booster", "attach"}};
  upper.plugins = {
      {.name = "DecouplerPlugin",
       .values = DecouplerConfig{"release", 240.0, -axis},
       .id = "release"}
  };
  PartTypeConfig upper_type{
      "Pod", "Pod", 800, true, {{"release", axis}}, {}, {{{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}
  };
  PartTypeConfig booster_type = upper_type;
  booster_type.type_id = "Booster";
  booster_type.attachment_nodes = {{"attach", -axis}};
  const EngineConfig engine{
      .isp_sec = 250,
      .thrust_newtons = 500,
      .propellant_ratio = {{"NTO", 1.0}},
      // nozzle oriented so the thrust direction is -axis
      .nozzle_angle_rad = radial ? -std::numbers::pi / 2 : std::numbers::pi
  };
  PartConfig booster{
      "Booster",
      "booster",
      "Booster",
      2.0 * axis,
      0,
      {{"attach", "pod_1", "release"}},
      {{.name = "EnginePlugin", .enabled = false, .values = engine, .id = "booster_engine"},
       {.name = "ResourceContainerPlugin",
        .values = ResourceConfig{.max_amount_units = {{"NTO", 100}}, .amount_units = {{"NTO", 50}}},
        .id = "booster_fuel"}}
  };
  if (redundant_link) {
    upper_type.attachment_nodes.push_back({"second", axis});
    booster_type.attachment_nodes.push_back({"second", -axis});
    upper.attachments.push_back({"second", "booster", "second"});
    booster.attachments.push_back({"second", "pod_1", "second"});
    upper.plugins.push_back(
        {.name = "DecouplerPlugin",
         .values = DecouplerConfig{"second", 120.0, -axis},
         .id = "second"}
    );
  }
  (command_on_booster ? booster : upper)
      .plugins.push_back(
          {.name = "CommandPlugin",
           .values = CommandConfig{.auto_steerable = true},
           .id = "command"}
      );
  (command_on_booster ? booster : upper)
      .plugins.push_back(
          {.name = "ReactionWheelPlugin", .values = ReactionWheelConfig{1000}, .id = "wheel"}
      );
  config.parts.push_back(std::move(booster));
  config.stages = {{"release", "booster_engine"}};
  return {std::move(config), {std::move(upper_type), std::move(booster_type)}};
}

} // namespace

TEST_CASE(
    "A stage splits at the committed epoch and the session follows the command pod", "[staging]"
) {
  using namespace flop::craft::plugin;
  using namespace flop::world;
  const bool command_on_booster = GENERATE(false, true);
  const bool radial = GENERATE(false, true);
  auto [config, types] = staging_stack(command_on_booster, false, radial);
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(SetThrottle{0.5});
  session.submit(ToggleAutoSteer{});
  session.submit(SelectAutoSteerHold{flop::craft::AutoSteerMode::prograde, 0});
  const auto before = universe.sample_live_craft(id).value();
  const auto mass_before_kg = universe.craft(id).mass_properties().total_mass_kg;
  session.submit(ActivateStage{});
  const auto result = universe.step(StepRequest::service);
  REQUIRE(result.commands.size() == 4);
  CHECK(result.commands.back().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  CHECK(session.craft() == id);
  CHECK(universe.ut_sec() == 0);
  REQUIRE(universe.craft(id).find_auto_steer_command());
  CHECK(universe.craft(id).find_auto_steer_command()->auto_steer_enabled());
  CHECK(
      universe.craft(id).find_auto_steer_command()->auto_steer_mode() ==
      flop::craft::AutoSteerMode::prograde
  );
  CHECK(universe.craft(id).parts().front().id == (command_on_booster ? "booster" : "pod_1"));
  const auto child = universe.craft_ids().back();
  // The uncommanded fragment now accepts a control session for full-detail attention, while its
  // retained throttle keeps burning. Pilot-command refusal is covered by a dedicated test.
  CHECK(universe.open_control(child));
  CHECK_FALSE(universe.craft(child).has_command_plugin());
  CHECK(universe.craft(child).control().throttle() == 0.5);
  const auto booster_id = command_on_booster ? id : child;
  const auto upper_id = command_on_booster ? child : id;
  const auto &booster = universe.craft(booster_id);
  CHECK(booster.control().throttle() == 0.5);
  REQUIRE(booster.parts().front().get_plugin<EnginePlugin>());
  CHECK(booster.parts().front().get_plugin<EnginePlugin>()->enabled());
  CHECK(universe.craft(upper_id).parts().front().get_plugin<DecouplerPlugin>()->consumed());
  REQUIRE(booster.parts().front().attachments.empty());
  const auto upper_sample = universe.sample_live_craft(upper_id).value();
  const auto booster_sample = universe.sample_live_craft(booster_id).value();
  const auto upper_mass_kg = universe.craft(upper_id).mass_properties().total_mass_kg;
  const auto booster_mass_kg = booster.mass_properties().total_mass_kg;
  const auto momentum_error_kg_m_per_s =
      ((upper_sample.state.velocity - before.state.velocity) * upper_mass_kg +
       (booster_sample.state.velocity - before.state.velocity) * booster_mass_kg)
          .length();
  const auto center_error_meters =
      ((upper_sample.state.position - before.state.position) * upper_mass_kg +
       (booster_sample.state.position - before.state.position) * booster_mass_kg)
          .length() /
      mass_before_kg;
  CAPTURE(radial, command_on_booster, momentum_error_kg_m_per_s, center_error_meters);
  CHECK(momentum_error_kg_m_per_s < 0.01);
  CHECK(center_error_meters < 1e-5);
  CHECK(
      (upper_sample.state.position - booster_sample.state.position).length() ==
      Catch::Approx(2.0).margin(1e-5)
  );
  const auto fuel_before_units = booster.resources().read(booster, 0, "NTO");
  (void)universe.step(StepRequest::due);
  CHECK(
      universe.craft(booster_id).resources().read(universe.craft(booster_id), 0, "NTO") <
      fuel_before_units
  );
}

TEST_CASE("Two attachment releases use the same graph for one or successive stages", "[staging]") {
  using namespace flop::world;
  const bool same_stage = GENERATE(false, true);
  auto [config, types] = staging_stack(false, true);
  config.stages = same_stage ? std::vector<std::vector<std::string>>{{"release", "second"}}
                             : std::vector<std::vector<std::string>>{{"release"}, {"second"}};
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  if (!same_stage) {
    REQUIRE(universe.craft_count() == 1);
    CHECK(universe.craft(id).parts().front().attachments.size() == 1);
    session.submit(ActivateStage{});
    (void)universe.step(StepRequest::service);
  }
  CHECK(universe.craft_count() == 2);
  session.submit(ActivateStage{});
  const auto exhausted = universe.step(StepRequest::service);
  REQUIRE(exhausted.commands.size() == 1);
  CHECK(exhausted.commands.front().status == CommandRouter::Status::unsupported);
}

TEST_CASE(
    "Disjoint template parts spawn separately and an empty detach node consumes once", "[staging]"
) {
  using namespace flop::craft::plugin;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  for (auto &part : config.parts)
    part.attachments.clear();
  config.instantiate_ids = true;
  config.stages = {{"booster_engine", "release"}};
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(std::move(config), types);
  REQUIRE(universe.craft_count() == 2);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  const auto before = universe.sample_live_craft(id)->state;
  session.submit(ActivateStage{});
  const auto result = universe.step(StepRequest::service);
  REQUIRE(result.commands.size() == 1);
  CHECK(result.commands.front().status == CommandRouter::Status::applied);
  CHECK(universe.craft(id).parts().front().get_plugin<DecouplerPlugin>()->consumed());
  CHECK(universe.sample_live_craft(id)->state.velocity == before.velocity);
  CHECK(universe.craft_count() == 2);
}

TEST_CASE("A grounded stage returns support to the lower fragment", "[staging]") {
  using namespace flop;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  config.stages = {{"release"}};
  const auto body_config = root_body();
  const TerrainProfile terrain("Hamswell", 1.5e6);
  const Vec2d position_meters{terrain.radius_m() + terrain.elevation(0) + 2.1, 0};
  Universe universe(
      {.bodies = {body_config}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto &body = universe.body("Hamswell");
  config.orbit->state = {
      position_meters, position_meters.perpendicular() * body.rotation().rate_rad_per_s()
  };
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  for (int step = 0; step < 600 && !universe.landed_state(id); ++step) {
    const auto tick = universe.step(StepRequest::due);
    REQUIRE_FALSE(tick.blocked);
  }
  REQUIRE(universe.landed_state(id));
  universe.control(*session_id)->submit(ActivateStage{});
  const auto release = universe.step(StepRequest::service);
  REQUIRE(release.commands.size() == 1);
  REQUIRE(release.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  const auto booster = universe.craft_ids().back();
  CHECK_FALSE(universe.landed_state(id));
  CHECK_FALSE(universe.landed_state(booster));
  const auto *solver = flop::world::test::UniversePhysicsAccess::neighborhood(universe, id);
  REQUIRE(solver);
  CHECK(solver == flop::world::test::UniversePhysicsAccess::neighborhood(universe, booster));
  for (int step = 0; step < 360 && !universe.craft_has_sustained_support(booster); ++step) {
    const auto tick = universe.step(StepRequest::due);
    REQUIRE_FALSE(tick.blocked);
  }
  CHECK(universe.craft_has_sustained_support(booster));
}

TEST_CASE(
    "An inward separation produces ordinary collision response on the first tick", "[staging]"
) {
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  auto &decoupler =
      std::get<flop::craft::plugin::DecouplerConfig>(config.parts[0].plugins[0].values);
  decoupler.direction = -decoupler.direction;
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(SetThrottle{1.0});
  session.submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.craft_count() == 2);
  const auto booster = universe.craft_ids().back();
  const auto tick = universe.step(StepRequest::due);
  REQUIRE_FALSE(tick.blocked);
  CHECK(std::ranges::any_of(tick.facts, [=](const TickFact &fact) {
    const auto *collision = std::get_if<PartCollision>(&fact);
    return collision &&
           std::minmax(collision->first.craft, collision->second.craft) ==
               std::minmax(id, booster) &&
           collision->response == CollisionResponse::ordinary &&
           collision->normal_impulse_newton_sec > 0;
  }));
}

TEST_CASE("Staging in rails warp consumes the press without advancing the sequence", "[staging]") {
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);

  universe.submit(WorldCommand{StepWarp{100}});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.warp().rails_only);
  CHECK(static_cast<CraftAccess &>(universe).activate_stage(id) == StageResult::pilot_locked);
  CHECK(universe.craft_count() == 1);
  CHECK_FALSE(universe.craft(id).parts().front().get_plugin<DecouplerPlugin>()->consumed());
  session.submit(ActivateStage{});
  const auto locked = universe.step(StepRequest::paused);
  REQUIRE(locked.commands.size() == 1);
  CHECK(locked.commands.front().status == CommandRouter::Status::pilot_locked);
  universe.submit(WorldCommand{CancelWarp{}});
  (void)universe.step(StepRequest::service);
  REQUIRE_FALSE(universe.warp().rails_only);
  CHECK(universe.craft_count() == 1);

  session.submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  CHECK(universe.craft_count() == 2);
}

TEST_CASE(
    "A failed action consumes the tail of its stage after a successful release", "[staging]"
) {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, true);
  auto &actions = config.stages.front();
  actions = {"release", "release", "second", "booster_engine"};
  config.stages.push_back({"second"});
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(ActivateStage{});
  const auto partial = universe.step(StepRequest::service);
  REQUIRE(partial.commands.size() == 1);
  CHECK(partial.commands.front().status == CommandRouter::Status::unsupported);
  REQUIRE(universe.craft_count() == 1);
  const auto &craft = universe.craft(id);
  CHECK(craft.parts().front().attachments.size() == 1);
  CHECK_FALSE(craft.parts()[1].find_plugin(PluginId("booster_engine"))->enabled());
  session.submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  CHECK(universe.craft_count() == 2);
}

TEST_CASE(
    "A rotating release preserves each installed part pose and velocity at the stage time",
    "[staging]"
) {
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  std::get<flop::craft::plugin::DecouplerConfig>(config.parts[0].plugins[0].values)
      .impulse_kg_m_per_s = 0;
  config.initial_attitude.angular_momentum_kg_m2_per_s = 540;
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  const auto seed = universe.sample_live_craft(id).value();
  const CoordFrameSnapshot frame{{universe.ut_sec(), seed.state, seed.output_origin_id}};
  const auto before = universe.sample_craft_parts(id, frame);
  REQUIRE(before.size() == 2);
  universe.control(*session_id)->submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.craft_count() == 2);
  for (std::size_t index = 0; index < before.size(); ++index) {
    const auto after = universe.sample_craft_parts(universe.craft_ids()[index], frame);
    REQUIRE(after.size() == 1);
    const auto pose_error_meters =
        (after[0].pose.position_meters - before[index].pose.position_meters).length();
    const auto velocity_error_m_per_s =
        (after[0].velocity_m_per_s - before[index].velocity_m_per_s).length();
    CAPTURE(index, pose_error_meters, velocity_error_m_per_s);
    CHECK(pose_error_meters < 1e-5);
    CHECK(
        std::abs(
            std::remainder(
                after[0].pose.angle_rad - before[index].pose.angle_rad, 2 * std::numbers::pi
            )
        ) < 1e-6
    );
    CHECK(velocity_error_m_per_s < 1e-5);
    CHECK(
        after[0].angular_velocity_rad_per_s ==
        Catch::Approx(before[index].angular_velocity_rad_per_s).margin(1e-6)
    );
  }
}

TEST_CASE(
    "A burning booster keeps consuming while the upper engine ignites at separation", "[staging]"
) {
  using namespace flop::craft;
  using namespace flop::craft::plugin;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  auto &upper = config.parts[0];
  auto &booster = config.parts[1];
  booster.plugins[0].enabled = true;
  auto upper_engine = booster.plugins[0];
  upper_engine.id = "upper_engine";
  upper_engine.enabled = false;
  upper.plugins.push_back(std::move(upper_engine));
  auto upper_fuel = booster.plugins[1];
  upper_fuel.id = "upper_fuel";
  upper.plugins.push_back(std::move(upper_fuel));
  config.stages = {{"upper_engine", "release"}};
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(SetThrottle{0.5});
  REQUIRE_FALSE(universe.step(StepRequest::due).blocked);
  const auto &stack = universe.craft(id);
  const auto installed_fuel_units = [&](std::size_t part_index) {
    const auto &part = stack.parts()[part_index];
    return stack.resources().part_mass_kg(part) - part.dry_mass_kg;
  };
  const auto booster_fuel_units = installed_fuel_units(1);
  const auto upper_fuel_units = installed_fuel_units(0);
  REQUIRE(booster_fuel_units < 50.0);
  const auto release_ut_sec = universe.ut_sec();
  session.submit(ActivateStage{});
  const auto release = universe.step(StepRequest::service);
  REQUIRE(release.commands.size() == 1);
  REQUIRE(release.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  CHECK(universe.ut_sec() == release_ut_sec);
  const auto child = universe.craft_ids().back();
  CHECK(universe.craft(child).control().throttle() == 0.5);
  // The uncommanded booster accepts a session for full-detail attention; its retained throttle
  // keeps the engine burning.
  CHECK(universe.open_control(child));
  CHECK_FALSE(universe.craft(child).has_command_plugin());
  const auto fuel_units = [&](CraftId id) {
    const auto &fragment = universe.craft(id);
    return fragment.resources().read(fragment, 0, "NTO");
  };
  CHECK(fuel_units(child) == Catch::Approx(booster_fuel_units));
  CHECK(fuel_units(id) == Catch::Approx(upper_fuel_units));
  REQUIRE_FALSE(universe.step(StepRequest::due).blocked);
  CHECK(fuel_units(id) < upper_fuel_units);
  CHECK(fuel_units(child) < booster_fuel_units);
}

TEST_CASE("Runtime fragments each retain their own actions in a mixed stage", "[staging]") {
  const bool booster_action_first = GENERATE(false, true);
  const bool booster_configured_first = GENERATE(false, true);
  auto [config, types] = staging_stack(false, false);
  auto upper_engine = config.parts[1].plugins.front();
  upper_engine.id = "upper_engine";
  config.parts[0].plugins.push_back(std::move(upper_engine));
  config.parts[1].plugins.push_back(
      {.name = "CommandPlugin", .values = CommandConfig{}, .id = "booster_command"}
  );
  if (booster_configured_first) std::swap(config.parts[0], config.parts[1]);
  config.stages = {
      {"release"},
      booster_action_first ? std::vector<std::string>{"booster_engine", "upper_engine"}
                           : std::vector<std::string>{"upper_engine", "booster_engine"}
  };
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(std::move(config), types);
  const auto session = universe.open_control(id);
  REQUIRE(session);
  universe.control(*session)->submit(ActivateStage{});
  const auto release = universe.step(StepRequest::service);
  REQUIRE(release.commands.size() == 1);
  REQUIRE(release.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  const auto child = universe.craft_ids().back();
  CHECK(universe.control(*session)->craft() == id);
  CHECK(universe.craft(id).parts().front().id == (booster_configured_first ? "booster" : "pod_1"));

  const auto child_session = universe.open_control(child);
  REQUIRE(child_session);
  for (const auto controller : {*session, *child_session})
    universe.control(controller)->submit(ActivateStage{});
  const auto ignition = universe.step(StepRequest::service);
  REQUIRE(ignition.commands.size() == 2);
  for (const auto &command : ignition.commands)
    CHECK(command.status == CommandRouter::Status::applied);
  for (const auto fragment : {id, child}) {
    const auto *engine = universe.craft(fragment).parts().front().get_plugin<EnginePlugin>();
    REQUIRE(engine);
    CHECK(engine->enabled());
  }
}

TEST_CASE("Off-axis separation conserves momentum even at the solver limit", "[staging]") {
  const auto requested_kg_m_per_s = GENERATE(240.0, 1e7, 1e40, 1e308);
  const bool has_colliders = GENERATE(false, true);
  auto [config, types] = staging_stack(false, false, true);
  auto &decoupler = std::get<DecouplerConfig>(config.parts[0].plugins[0].values);
  decoupler.direction = {-1, 1};
  decoupler.impulse_kg_m_per_s = requested_kg_m_per_s;
  if (!has_colliders)
    for (auto &type : types)
      type.colliders = {};
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto before = universe.sample_live_craft(id).value();
  const CoordFrameSnapshot frame{{universe.ut_sec(), before.state, before.output_origin_id}};
  const auto session = universe.open_control(id);
  REQUIRE(session);
  universe.control(*session)->submit(ActivateStage{});
  const auto stage = universe.step(StepRequest::service);
  REQUIRE(stage.commands.size() == 1);
  REQUIRE(stage.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  CHECK(universe.ut_sec() == before.ut_sec);
  CHECK(universe.craft(universe.craft_ids().back())
            .parts()
            .front()
            .get_plugin<EnginePlugin>()
            ->enabled());

  Vec2d net_momentum_kg_m_per_s;
  double net_angular_momentum_kg_m2_per_s = 0;
  for (const auto fragment_id : universe.craft_ids()) {
    const auto &fragment = universe.craft(fragment_id);
    const auto mass = fragment.mass_properties();
    const auto part = universe.sample_craft_parts(fragment_id, frame).front();
    const auto momentum_kg_m_per_s = part.velocity_m_per_s * mass.total_mass_kg;
    const double spin_momentum_kg_m2_per_s = fragment.newtonian().angular_momentum_kg_m2_per_s();
    const double expected_kg_m_per_s =
        std::min(requested_kg_m_per_s, 800 * physics::NEIGHBORHOOD_MAXIMUM_LINEAR_SPEED_M_PER_S);
    CHECK(momentum_kg_m_per_s.length() == Catch::Approx(expected_kg_m_per_s).epsilon(2e-7));
    CHECK(
        std::abs(spin_momentum_kg_m2_per_s) ==
        Catch::Approx(expected_kg_m_per_s / std::sqrt(2)).epsilon(2e-7)
    );
    net_momentum_kg_m_per_s += momentum_kg_m_per_s;
    net_angular_momentum_kg_m2_per_s +=
        spin_momentum_kg_m2_per_s + part.pose.position_meters.cross(momentum_kg_m_per_s);
  }
  const double tolerance = requested_kg_m_per_s == 240 ? 0.001 : 0.5;
  CHECK(net_momentum_kg_m_per_s.length() < tolerance);
  CHECK(std::abs(net_angular_momentum_kg_m2_per_s) < tolerance);
}

TEST_CASE("Solver capacity rejects staging without consuming its actions", "[staging]") {
  auto [config, types] = staging_stack(false, false);
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(std::move(config), types);
  const auto session = universe.open_control(id);
  REQUIRE(session);
  const auto seed = universe.sample_live_craft(id).value();
  const CoordFrameSnapshot frame{{universe.ut_sec(), seed.state, seed.output_origin_id}};
  std::vector<std::unique_ptr<physics::PhysicsNeighborhood>> occupied;
  while (!physics::PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(
        std::make_unique<physics::PhysicsNeighborhood>(universe.orbital_origins(), frame)
    );

  universe.control(*session)->submit(ActivateStage{});
  const auto blocked = universe.step(StepRequest::service);
  REQUIRE(blocked.commands.size() == 1);
  CHECK(blocked.commands.front().status == CommandRouter::Status::stage_admission_failed);
  REQUIRE(universe.craft_count() == 1);
  CHECK_FALSE(universe.craft(id).parts()[0].get_plugin<DecouplerPlugin>()->consumed());
  CHECK_FALSE(universe.craft(id).parts()[1].get_plugin<EnginePlugin>()->enabled());
  CHECK(universe.craft(id).parts()[0].attachments.size() == 1);
  CHECK(universe.sample_live_craft(id)->state.velocity == seed.state.velocity);
  CHECK(universe.ut_sec() == seed.ut_sec);

  occupied.clear();
  universe.control(*session)->submit(ActivateStage{});
  const auto retry = universe.step(StepRequest::service);
  REQUIRE(retry.commands.size() == 1);
  CHECK(retry.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  CHECK(universe.craft(id).parts().front().get_plugin<DecouplerPlugin>()->consumed());
  CHECK(universe.craft(universe.craft_ids().back())
            .parts()
            .front()
            .get_plugin<EnginePlugin>()
            ->enabled());
}

TEST_CASE("A numeric failure in a replacement assembly rolls back the whole stage", "[staging]") {
  auto [config, types] = staging_stack(false, false);
  auto tail = config.parts[1];
  tail.id = "tail";
  tail.position_meters = {0, -4};
  tail.attachments = {{"attach", "booster", "tail"}};
  tail.plugins.clear();
  config.parts[1].attachments.push_back({"tail", "tail", "attach"});
  types[1].attachment_nodes.push_back({"tail", {0, -1}});
  config.parts.push_back(std::move(tail));
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session = universe.open_control(id);
  REQUIRE(session);
  const auto seed = universe.sample_live_craft(id).value();
  const CoordFrameSnapshot frame{{universe.ut_sec(), seed.state, seed.output_origin_id}};
  auto &access = static_cast<CraftAccess &>(universe);
  auto *original = access.mutable_craft(id);
  flop::world::test::UniversePhysicsAccess::enable(
      universe, id, id, original->part_colliders(), {5, 4, 0.6f, 0.6f}, {100, 10}, 4
  );
  const auto before = universe.sample_craft_parts(id, frame);
  auto &node = original->part("booster").attachment_nodes.back();
  const auto valid_meters = node.position_meters;
  // make the retained weld unrepresentable when the second fragment enters the solver
  node.position_meters = {1e40, 0};
  universe.control(*session)->submit(ActivateStage{});
  const auto blocked = universe.step(StepRequest::service);
  REQUIRE(blocked.commands.size() == 1);
  CHECK(blocked.commands.front().status == CommandRouter::Status::stage_admission_failed);
  REQUIRE(universe.craft_count() == 1);
  REQUIRE(access.mutable_craft(id) == original);
  REQUIRE(original->parts().size() == 3);
  CHECK(original->parts()[0].attachments.size() == 1);
  CHECK(original->parts()[1].attachments.size() == 2);
  CHECK(original->parts()[2].attachments.size() == 1);
  CHECK_FALSE(original->parts()[0].get_plugin<DecouplerPlugin>()->consumed());
  CHECK_FALSE(original->parts()[1].get_plugin<EnginePlugin>()->enabled());
  CHECK(original->parts()[1].get_plugin<EnginePlugin>()->part_index() == 1);
  CHECK(universe.control(*session)->craft() == id);
  CHECK(universe.ut_sec() == seed.ut_sec);
  const auto after = universe.sample_craft_parts(id, frame);
  REQUIRE(after.size() == before.size());
  for (std::size_t index = 0; index < before.size(); ++index) {
    CHECK(after[index].pose.position_meters == before[index].pose.position_meters);
    CHECK(after[index].velocity_m_per_s == before[index].velocity_m_per_s);
    CHECK(after[index].angular_velocity_rad_per_s == before[index].angular_velocity_rad_per_s);
  }

  original->part("booster").attachment_nodes.back().position_meters = valid_meters;
  universe.control(*session)->submit(ActivateStage{});
  const auto retry = universe.step(StepRequest::service);
  REQUIRE(retry.commands.size() == 1);
  CHECK(retry.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  CHECK(universe.craft_ids().back() == static_cast<CraftId>(static_cast<std::uint64_t>(id) + 1));
  CHECK(universe.craft(universe.craft_ids().back()).parts().size() == 2);
}

TEST_CASE("Staging between blocked tick attempts reevaluates the identity fragment", "[staging]") {
  auto [config, types] = staging_stack(false, false);
  auto engine = config.parts[1].plugins[0];
  auto tank = config.parts[1].plugins[1];
  config.parts[1].plugins[0].enabled = true;
  engine.id = "upper_engine";
  tank.id = "upper_fuel";
  const auto engine_config = std::get<EngineConfig>(engine.values);
  config.parts[0].plugins.push_back(std::move(engine));
  config.parts[0].plugins.push_back(std::move(tank));
  config.stages = {{"release", "upper_engine"}};
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session = universe.open_control(id);
  REQUIRE(session);
  auto &craft = *static_cast<CraftAccess &>(universe).mutable_craft(id);
  flop::world::test::UniversePhysicsAccess::enable(
      universe, id, id, craft.part_colliders(), {5, 4, 0.6f, 0.6f}, {100, 10}, 4
  );
  universe.control(*session)->submit(SetThrottle{1.0});
  (void)universe.step(StepRequest::service);
  const auto body = root_body();
  const TerrainProfile terrain(body.name, body.radius_meters);
  auto falling = craft_config("Ground impactor");
  falling.orbit->state = {{body.radius_meters + terrain.elevation(0) + 0.5, 0}, {-1200, 0}};
  const auto impactor = universe.add_craft(std::move(falling), {types.front()});
  const auto seed = universe.sample_live_craft(id).value();
  const CoordFrameSnapshot frame{{universe.ut_sec(), seed.state, seed.output_origin_id}};
  std::vector<std::unique_ptr<physics::PhysicsNeighborhood>> occupied;
  while (!physics::PhysicsNeighborhood::at_world_capacity())
    occupied.push_back(
        std::make_unique<physics::PhysicsNeighborhood>(universe.orbital_origins(), frame)
    );

  constexpr double dt_sec = 0.02;
  const auto blocked = flop::world::test::UniverseTickAccess::tick(universe, dt_sec);
  INFO((blocked.blocked ? blocked.blocked->detail : ""));
  REQUIRE(blocked.blocked);
  CHECK(blocked.blocked->craft_id == impactor);
  CHECK(blocked.blocked->reason == TickBlockReason::terrain_unresolved);
  REQUIRE(universe.ut_sec() == 0);
  REQUIRE_FALSE(craft.newtonian().pending_part_loads().empty());
  for (const auto &part : craft.parts())
    CHECK(craft.resources().part_mass_kg(part) - part.dry_mass_kg == 50);

  universe.control(*session)->submit(ActivateStage{});
  const auto stage = universe.step(StepRequest::service);
  REQUIRE(stage.commands.size() == 1);
  REQUIRE(stage.commands.front().status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 3);
  const auto &upper = universe.craft(id);
  REQUIRE(upper.resources().read(upper, 0, "NTO") == 50);
  occupied.clear();
  const auto retry = flop::world::test::UniverseTickAccess::tick(universe, dt_sec);
  INFO((retry.blocked ? retry.blocked->detail : ""));
  REQUIRE_FALSE(retry.blocked);
  CHECK(universe.ut_sec() == dt_sec);
  CHECK(
      upper.resources().read(upper, 0, "NTO") ==
      Catch::Approx(50 - dt_sec * engine_config.thrust_newtons / (engine_config.isp_sec * 9.8))
          .margin(1e-10)
  );
}

TEST_CASE(
    "An uncommanded fragment takes a session and refuses pilot commands without disturbing its "
    "retained throttle",
    "[staging][control]"
) {
  using namespace flop::craft::plugin;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  Universe universe({.bodies = {root_body()}, .resources = resource_types()});
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  // Burn under a standing throttle, then separate the booster.
  session.submit(SetThrottle{0.75});
  session.submit(ActivateStage{});
  const auto release = universe.step(StepRequest::service);
  REQUIRE(release.commands.size() == 2);
  for (const auto &command : release.commands)
    CHECK(command.status == CommandRouter::Status::applied);
  REQUIRE(universe.craft_count() == 2);
  // Identity and the original session follow the command-pod fragment.
  CHECK(session.craft() == id);
  CHECK(universe.craft(id).has_command_plugin());

  const auto booster = universe.craft_ids().back();
  REQUIRE_FALSE(universe.craft(booster).has_command_plugin());
  // The separated booster keeps burning on its retained throttle.
  CHECK(universe.craft(booster).control().throttle() == 0.75);
  CHECK(universe.craft(booster).parts().front().get_plugin<EnginePlugin>()->enabled());

  // A control session can be created for the uncommanded fragment: watching it at full detail
  // does not require a command plugin.
  const auto booster_session = universe.open_control(booster);
  REQUIRE(booster_session);
  CHECK(universe.session_for_craft(booster) == *booster_session);

  // Every pilot command that routes through a command plugin is refused, and the retained
  // throttle is left untouched.
  auto &watch = *universe.control(*booster_session);
  watch.submit(SetThrottle{0.0});
  watch.submit(ToggleAutoSteer{});
  watch.submit(ActivateStage{});
  const auto refused = universe.step(StepRequest::service);
  REQUIRE(refused.commands.size() == 3);
  CHECK(refused.commands[0].status == CommandRouter::Status::unsupported); // SetThrottle
  CHECK(refused.commands[1].status == CommandRouter::Status::unsupported); // ToggleAutoSteer
  CHECK(refused.commands[2].status == CommandRouter::Status::unsupported); // ActivateStage
  CHECK(universe.craft(booster).control().throttle() == 0.75);

  // Held pilot axes applied over an advancing step are also refused: an absolute throttle cut
  // and a steering deflection leave the retained throttle and steering undisturbed.
  watch.hold({0.0, -1.0, 1.0});
  const auto advanced = universe.step(StepRequest::due);
  REQUIRE_FALSE(advanced.blocked);
  CHECK(universe.craft(booster).control().throttle() == 0.75);
  CHECK(universe.craft(booster).control().steering() == 0.0);

  // The commanded fragment still accepts pilot throttle: the command applies rather than being
  // refused. (Actuation reconciliation is a separate concern and unchanged by this work.)
  session.submit(SetThrottle{0.25});
  const auto commanded = universe.step(StepRequest::service);
  REQUIRE(commanded.commands.size() == 1);
  CHECK(commanded.commands.front().status == CommandRouter::Status::applied);
  // Refusing the booster's input did not move its retained throttle.
  CHECK(universe.craft(booster).control().throttle() == 0.75);
}

TEST_CASE(
    "Full-detail simulation attention follows a session onto an uncommanded fragment",
    "[staging][control]"
) {
  using namespace flop::craft::plugin;
  using namespace flop::world;
  auto [config, types] = staging_stack(false, false);
  Universe universe(
      {.bodies = {root_body()}, .resources = resource_types(), .physics = {.enabled = true}}
  );
  const auto id = universe.add_craft(std::move(config), types);
  const auto session_id = universe.open_control(id);
  REQUIRE(session_id);
  auto &session = *universe.control(*session_id);
  session.submit(SetThrottle{0.5});
  session.submit(ActivateStage{});
  (void)universe.step(StepRequest::service);
  REQUIRE(universe.craft_count() == 2);
  const auto booster = universe.craft_ids().back();
  REQUIRE_FALSE(universe.craft(booster).has_command_plugin());

  // With only the piloted fragment holding a session, step the world so residency settles.
  (void)universe.step(StepRequest::due);

  // Opening a session on the uncommanded booster brings it to full detail: it gains a physics
  // neighborhood that attention follows, independent of any command plugin.
  const auto booster_session = universe.open_control(booster);
  REQUIRE(booster_session);
  (void)universe.step(StepRequest::due);
  CHECK(flop::world::test::UniversePhysicsAccess::neighborhood(universe, booster) != nullptr);

  // Closing the session releases that attention once nothing else requires detail.
  universe.close_control(*booster_session);
  CHECK(universe.session_for_craft(booster) == ControlSessionId::invalid);
}

