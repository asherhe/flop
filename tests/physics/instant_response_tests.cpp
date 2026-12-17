#include <cmath>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/physics/instant_response.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::physics::cast_instant_contact;
using flop::physics::InstantCastState;
using flop::physics::instant_impulse;
using flop::physics::InstantCraftState;

InstantCraftState box(Vec2d center, Vec2d velocity, double half_width = 1) {
  InstantCraftState craft;
  craft.center_meters = center;
  craft.velocity_m_per_s = velocity;
  craft.mass_kg = 10;
  craft.inertia_kg_m2 = 10 * (half_width * half_width + 1) / 3;
  craft.interaction_radius_meters = std::sqrt(half_width * half_width + 1);
  craft.parts.push_back(
      {flop::craft::PartId{"pod"},
       {},
       0,
       {{{-half_width, -1}, {half_width, -1}, {half_width, 1}, {-half_width, 1}}}}
  );
  return craft;
}

double kinetic_energy(const InstantCraftState &craft, Vec2d delta_velocity, double delta_spin) {
  const auto velocity = craft.velocity_m_per_s + delta_velocity;
  const double spin = craft.spin_rad_per_s + delta_spin;
  return 0.5 * (craft.mass_kg * velocity.dot(velocity) + craft.inertia_kg_m2 * spin * spin);
}

} // namespace

TEST_CASE("A frozen-attitude cast localizes first polygon contact before closest approach") {
  const auto first = box({}, {});
  const auto second = box({0, 0}, {-600, 0});
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  // Faces touch when the centers are 2 m apart, 2/600 s before the centers meet.
  CHECK(cast.contact.offset_sec == Approx(-2.0 / 600).margin(2e-5));
  CHECK(cast.contact.normal.x == Approx(1).margin(1e-5));
  CHECK(cast.contact.normal.y == Approx(0).margin(1e-5));
  CHECK(cast.contact.first_part == flop::craft::PartId{"pod"});
  CHECK(cast.contact.second_part == flop::craft::PartId{"pod"});
  const auto head_on = instant_impulse(first, second, cast.contact);
  CHECK(head_on.first_delta_spin_rad_per_s == Approx(0).margin(1e-9));
  CHECK(head_on.second_delta_spin_rad_per_s == Approx(0).margin(1e-9));

  SECTION("a polygon miss inside the interaction circles stays clear") {
    const auto miss = box({0, 2.05}, {-600, 0});
    const auto clear = cast_instant_contact(first, miss);
    CHECK(clear.state == InstantCastState::clear);
    CHECK(clear.clear_margin_meters == Approx(0.05).margin(1e-5));
  }
  SECTION("a thin part is still localized") {
    const auto thin = box({0, 0}, {-1000, 0}, 0.075);
    const auto hit = cast_instant_contact(first, thin);
    REQUIRE(hit.state == InstantCastState::hit);
    CHECK(hit.contact.offset_sec == Approx(-1.075 / 1000).margin(2e-5));
  }
}

TEST_CASE("The instant impulse conserves momentum and separates without adding energy") {
  const auto first = box({}, {});
  const auto second = box({0, 1.4}, {-600, 120});
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  const auto impulse = instant_impulse(first, second, cast.contact);
  REQUIRE(impulse.normal_impulse_newton_sec > 0);
  const auto momentum_change = first.mass_kg * impulse.first_delta_velocity_m_per_s +
                               second.mass_kg * impulse.second_delta_velocity_m_per_s;
  CHECK(momentum_change.length() == Approx(0).margin(1e-9));
  // The contact point separates, and the centers separate at the
  // provisional floor: the larger of 1 m/s and 1% of the closing speed.
  const auto point_velocity = [](const InstantCraftState &craft,
                                 Vec2d delta_velocity,
                                 double delta_spin,
                                 Vec2d lever) {
    return craft.velocity_m_per_s + delta_velocity +
           (craft.spin_rad_per_s + delta_spin) * lever.perpendicular();
  };
  const auto relative_after =
      point_velocity(
          second,
          impulse.second_delta_velocity_m_per_s,
          impulse.second_delta_spin_rad_per_s,
          cast.contact.second_lever_meters
      ) -
      point_velocity(
          first,
          impulse.first_delta_velocity_m_per_s,
          impulse.first_delta_spin_rad_per_s,
          cast.contact.first_lever_meters
      );
  CHECK(relative_after.dot(cast.contact.normal) > 0);
  const auto center_relative_after =
      (second.velocity_m_per_s + impulse.second_delta_velocity_m_per_s) -
      (first.velocity_m_per_s + impulse.first_delta_velocity_m_per_s);
  CHECK(center_relative_after.dot(cast.contact.normal) == Approx(6).margin(1e-6));
  const double before = kinetic_energy(first, {}, 0) + kinetic_energy(second, {}, 0);
  const double after =
      kinetic_energy(
          first, impulse.first_delta_velocity_m_per_s, impulse.first_delta_spin_rad_per_s
      ) +
      kinetic_energy(
          second, impulse.second_delta_velocity_m_per_s, impulse.second_delta_spin_rad_per_s
      );
  CHECK(after < before);
  // Off-center contact spins both craft; tangential center motion is kept.
  CHECK(impulse.first_delta_spin_rad_per_s != 0);
  CHECK(impulse.second_delta_spin_rad_per_s != 0);
  CHECK(
      (second.velocity_m_per_s + impulse.second_delta_velocity_m_per_s).y ==
      Approx(120).margin(1e-9)
  );
}

TEST_CASE("Rotating clearance adds both craft tip travels") {
  auto first = box({}, {});
  first.spin_rad_per_s = 1;
  auto second = box({0, 2.05}, {-600, 0});
  second.spin_rad_per_s = 2;
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::clear);
  // Each box tip radius is sqrt(2) m and the pass window is
  // 2 * (2 * sqrt(2)) / 600 s, so combined travel is
  // (1 + 2) * sqrt(2) * window.
  const double window = 4 * std::sqrt(2.0) / 600;
  CHECK(cast.rotating_tip_travel_meters == Approx(3 * std::sqrt(2.0) * window).margin(1e-9));
}

TEST_CASE("An initially overlapping closing pass reports contact at the window start") {
  // Interaction radii understated below the box extent, so the polygons
  // already overlap when the cast window opens.
  auto first = box({}, {});
  first.interaction_radius_meters = 0.5;
  auto second = box({0, 0}, {-600, 0});
  second.interaction_radius_meters = 0.5;
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  CHECK(cast.contact.offset_sec == Approx(-1.0 / 600).margin(1e-9));
  CHECK(cast.contact.normal.x == Approx(1).margin(1e-5));
  CHECK(cast.contact.normal.y == Approx(0).margin(1e-5));
  const auto impulse = instant_impulse(first, second, cast.contact);
  CHECK(impulse.normal_impulse_newton_sec > 0);
  CHECK(-impulse.incoming_normal_m_per_s == Approx(600).margin(1e-6));
  CHECK(impulse.first_delta_spin_rad_per_s == Approx(0).margin(1e-9));
  CHECK(impulse.second_delta_spin_rad_per_s == Approx(0).margin(1e-9));

  SECTION("a grazing touch at the window start is also contact") {
    first.interaction_radius_meters = 1;
    second.interaction_radius_meters = 1;
    const auto touch = cast_instant_contact(first, second);
    REQUIRE(touch.state == InstantCastState::hit);
    CHECK(touch.contact.offset_sec == Approx(-2.0 / 600).margin(1e-9));
  }
  SECTION("an overlap that is already separating does not report contact") {
    auto separating = box({2, 0}, {600, 0});
    separating.interaction_radius_meters = 0.5;
    const auto clear = cast_instant_contact(first, separating);
    CHECK(clear.state == InstantCastState::clear);
  }
  SECTION("a separating overlap does not preempt a later hit from another part") {
    auto striker = box({2, 0}, {600, 0});
    striker.interaction_radius_meters = 0.5;
    striker.parts.push_back(
        {flop::craft::PartId{"trailing"},
         {-3.5, 0},
         0,
         {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}}}
    );
    const auto hit = cast_instant_contact(first, striker);
    REQUIRE(hit.state == InstantCastState::hit);
    CHECK(hit.contact.second_part == flop::craft::PartId{"trailing"});
    CHECK(hit.contact.offset_sec > -1.0 / 600);
  }
}
