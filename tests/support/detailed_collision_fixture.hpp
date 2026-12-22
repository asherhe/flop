#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <ranges>
#include <set>
#include <string_view>

#include "flop/world/universe.hpp"

namespace flop::world::test {

// Frozen variants of experiment/dynamic-collision-contact at 0f40792.
// The production fixtures place first overlap near the middle of an outer interval.
struct CollisionFixture {
  enum class Kind {
    centered,
    thin,
    braking,
    graze,
    edge,
    corner,
    rotating,
    welded,
    three,
    stress,
    fast_stress,
    clear
  };
  static constexpr std::array kinds{
      Kind::centered,
      Kind::thin,
      Kind::braking,
      Kind::graze,
      Kind::edge,
      Kind::corner,
      Kind::rotating,
      Kind::welded,
      Kind::three,
      Kind::stress,
      Kind::fast_stress,
      Kind::clear
  };
  static constexpr std::array<std::string_view, kinds.size()> names{
      "centered",
      "thin",
      "braking",
      "graze",
      "edge",
      "corner",
      "rotating",
      "welded",
      "three",
      "three-100-to-1",
      "fast-three-100-to-1",
      "clear"
  };

  Universe universe;
  std::vector<CraftId> ids;
  double outer_duration;
  double initial_energy;

  struct Measurements {
    std::set<std::pair<CraftId, CraftId>> contacts;
    double max_depth{};
    double max_energy{};
  };

  CollisionFixture(
      Kind kind,
      int warp,
      double recenter_speed = 10,
      bool controlled = true,
      double surface_gravity_m_per_s2 = 4 * 9.8
  ) :
      universe(
          {.bodies = {{"Root", 1.5e6, surface_gravity_m_per_s2, 86400, {}}},
           .physics = {.enabled = true, .recenter = {100, recenter_speed}}}
      ),
      outer_duration(NOMINAL_STEP_SEC * (warp == 20 ? 2.5 : 1.0)) {
    const auto thin = kind == Kind::thin || kind == Kind::braking ? 0.075 : 1.0;
    const auto angle = kind == Kind::corner ? std::numbers::pi / 4 : 0.0;
    const auto y = kind == Kind::graze   ? 1.99
                   : kind == Kind::edge  ? 1.4
                   : kind == Kind::clear ? 2.05
                                         : 0.0;
    const auto speed = kind == Kind::fast_stress                     ? 1000.0
                       : kind == Kind::stress || kind == Kind::three ? 100.0
                       : kind == Kind::thin                          ? 600.0
                       : kind == Kind::braking                       ? 96.0
                                                                     : 300.0;
    const auto width = angle != 0 ? std::sqrt(2.0) : thin;
    // At 20x the old one-chord approximation predicts zero displacement
    // despite the striker crossing the original 0.85 m clearance.
    const auto x = thin + width + (kind == Kind::braking ? 0.85 : 0.5 * outer_duration * speed);
    const auto mass = kind == Kind::stress || kind == Kind::fast_stress ? 1000.0 : 10.0;
    add("target", {0, 0}, {}, 10, thin);
    add("striker",
        {x, y},
        {-speed, 0},
        mass,
        thin,
        angle,
        kind == Kind::rotating ? 8.0 : 0.0,
        kind == Kind::welded);
    if (kind == Kind::three || kind == Kind::stress || kind == Kind::fast_stress)
      add("left striker", {-x, 0}, {speed, 0}, mass, thin);
    if (kind == Kind::braking) {
      auto &striker = *std::ranges::next(universe.crafts().begin());
      striker.newtonian().apply_force_at_part(0, {}, {mass * 2304.0, 0});
    }
    if (controlled) (void)universe.open_control(ids.front()).value();
    if (warp == 20) universe.submit(StepWarp{4});
    initial_energy = internal_energy();
  }

  void add(
      std::string_view name,
      Vec2d position,
      Vec2d velocity,
      double mass,
      double half_width,
      double angle = 0,
      double spin = 0,
      bool welded = false
  ) {
    const physics::PartColliders collision_box{
        .polygons = {{{-half_width, -1}, {half_width, -1}, {half_width, 1}, {-half_width, 1}}}
    };
    const craft::PartTypeConfig type{
        "Pod", "Pod", mass, true, {{"left", {-1.1, 0}}, {"right", {1.1, 0}}}, {}, collision_box
    };
    craft::CraftConfig craft{
        std::string(name),
        craft::CraftOrbitState{"Root", {Vec2d{3e6, 0} + position, Vec2d{0, 5000} + velocity}, 0},
        {angle, spin * mass * (half_width * half_width + 1) / 3},
        {{"Pod",
          "pod",
          "Pod",
          welded ? Vec2d{-1.1, 0} : Vec2d{},
          0,
          {},
          {{"CommandPlugin", true, craft::plugin::CommandConfig{}}}}},
    };
    if (welded) {
      craft.parts.front().attachments = {{"right", "rear", "left"}};
      craft.parts.push_back({"Pod", "rear", "Rear", {1.1, 0}, 0, {{"left", "pod", "right"}}, {}});
    }
    craft.plugins_resolved = true;
    craft.orbit->epoch_sec = universe.ut_sec();
    ids.push_back(universe.add_craft(std::move(craft), {type}));
  }

  [[nodiscard]] std::set<std::pair<CraftId, CraftId>> expected_contacts() const {
    std::set<std::pair<CraftId, CraftId>> expected;
    for (std::size_t i = 1; i < ids.size(); ++i)
      expected.emplace(ids.front(), ids[i]);
    return expected;
  }

  void measure_committed(std::span<const TickFact> facts, Measurements &measurements) const {
    measurements.max_depth = std::max(measurements.max_depth, penetration());
    measurements.max_energy = std::max(measurements.max_energy, internal_energy());
    for (const auto &fact : facts) {
      if (const auto *contact = std::get_if<PartCollision>(&fact))
        measurements.contacts.emplace(contact->first.craft, contact->second.craft);
    }
  }

  [[nodiscard]] CoordFrameSnapshot sample_frame() const {
    const auto anchor = universe.sample_live_craft(ids.front()).value();
    return {{anchor.ut_sec, anchor.state, anchor.output_origin_id}};
  }

  [[nodiscard]] double internal_energy() const {
    const auto frame = sample_frame();
    struct KineticSample {
      double mass;
      double inertia;
      CoordState state;
    };
    std::vector<KineticSample> samples;
    Vec2d momentum;
    double total_mass = 0;
    for (const auto id : ids) {
      const auto &craft = universe.craft(id);
      const auto states = universe.sample_craft_parts(id, frame);
      for (std::size_t part = 0; part < states.size(); ++part) {
        const double mass = craft.resources().part_mass_kg(craft.parts()[part]);
        samples.push_back({mass, mass * craft.part_specific_inertias_m2()[part], states[part]});
        momentum += mass * states[part].velocity_m_per_s;
        total_mass += mass;
      }
    }
    const auto com_velocity = momentum / total_mass;
    double energy = 0;
    for (const auto &[mass, inertia, state] : samples) {
      const auto relative = state.velocity_m_per_s - com_velocity;
      const double spin = state.angular_velocity_rad_per_s;
      energy += 0.5 * (mass * relative.dot(relative) + inertia * spin * spin);
    }
    return energy;
  }

  [[nodiscard]] double penetration() const {
    const auto frame = sample_frame();
    std::vector<std::pair<CraftId, std::vector<Vec2d>>> polygons;
    for (const auto id : ids) {
      const auto parts = universe.craft(id).parts();
      const auto states = universe.sample_craft_parts(id, frame);
      for (std::size_t part = 0; part < parts.size(); ++part) {
        const auto &pose = states[part].pose;
        for (const auto &polygon : parts[part].colliders.polygons) {
          auto &points = polygons.emplace_back(id, std::vector<Vec2d>{}).second;
          for (const auto point : polygon)
            points.push_back(pose.position_meters + point.rotate(pose.angle_rad));
        }
      }
    }
    double result = 0;
    for (auto a = polygons.begin(); a != polygons.end(); ++a) {
      for (auto b = a + 1; b != polygons.end(); ++b) {
        if (a->first == b->first) continue;
        double overlap = std::numeric_limits<double>::infinity();
        for (const auto *polygon : {&a->second, &b->second}) {
          for (std::size_t i = 0; i < polygon->size(); ++i) {
            const auto edge = (*polygon)[(i + 1) % polygon->size()] - (*polygon)[i];
            const Vec2d axis = Vec2d{-edge.y, edge.x} / edge.length();
            const auto project = [&](Vec2d point) { return axis.dot(point); };
            const auto [amin, amax] =
                std::ranges::minmax(a->second | std::views::transform(project));
            const auto [bmin, bmax] =
                std::ranges::minmax(b->second | std::views::transform(project));
            overlap = std::min({overlap, amax - bmin, bmax - amin});
          }
        }
        result = std::max(result, overlap);
      }
    }
    return result;
  }
};

} // namespace flop::world::test
