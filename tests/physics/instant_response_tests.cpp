#include <algorithm>
#include <cmath>
#include <limits>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flop/physics/instant_response.hpp"

namespace {

using Catch::Approx;
using flop::Vec2d;
using flop::physics::cast_instant_contact;
using flop::physics::INSTANT_FULL_SPEED_M_PER_S;
using flop::physics::instant_impulse;
using flop::physics::INSTANT_SEPARATION_FLOOR_M_PER_S;
using flop::physics::INSTANT_SEPARATION_FRACTION;
using flop::physics::INSTANT_TOUCHING_CLOSING_M_PER_S;
using flop::physics::InstantCastState;
using flop::physics::InstantCraftState;
using flop::physics::InstantImpulseStatus;

constexpr double RAPID_SPEED = 1.2 * INSTANT_FULL_SPEED_M_PER_S;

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

TEST_CASE("An instant cast localizes first polygon contact before closest approach") {
  const auto first = box({}, {});
  const auto second = box({0, 0}, {-RAPID_SPEED, 0});
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  // Faces touch when the centers are 2 m apart.
  CHECK(cast.contact.offset_sec == Approx(-2.0 / RAPID_SPEED).margin(2e-5));
  CHECK(cast.contact.normal.x == Approx(1).margin(1e-5));
  CHECK(cast.contact.normal.y == Approx(0).margin(1e-5));
  CHECK(cast.contact.first_part == flop::craft::PartId{"pod"});
  CHECK(cast.contact.second_part == flop::craft::PartId{"pod"});
  const auto head_on = instant_impulse(first, second, cast.contact);
  CHECK(head_on.first_delta_spin_rad_per_s == Approx(0).margin(1e-9));
  CHECK(head_on.second_delta_spin_rad_per_s == Approx(0).margin(1e-9));

  SECTION("a polygon miss inside the interaction circles stays clear") {
    const auto miss = box({0, 2.05}, {-RAPID_SPEED, 0});
    const auto clear = cast_instant_contact(first, miss);
    CHECK(clear.state == InstantCastState::clear);
    const auto grazing = box({0, 1.95}, {-RAPID_SPEED, 0});
    CHECK(cast_instant_contact(first, grazing).state == InstantCastState::hit);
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
  const auto second = box({0, 1.4}, {-RAPID_SPEED, 120});
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  const auto impulse = instant_impulse(first, second, cast.contact);
  REQUIRE(impulse.normal_impulse_newton_sec > 0);
  const auto momentum_change = first.mass_kg * impulse.first_delta_velocity_m_per_s +
                               second.mass_kg * impulse.second_delta_velocity_m_per_s;
  CHECK(momentum_change.length() == Approx(0).margin(1e-9));
  // The contact point separates, and the centers separate at the
  // provisional floor: the larger of 1 m/s and 1% of the closing speed.
  const auto point_velocity =
      [](const InstantCraftState &craft, Vec2d delta_velocity, double delta_spin, Vec2d lever) {
        return craft.velocity_m_per_s + delta_velocity +
               (craft.spin_rad_per_s + delta_spin) * lever.perpendicular();
      };
  const auto relative_after = point_velocity(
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
  CHECK(
      center_relative_after.dot(cast.contact.normal) ==
      Approx(std::max(INSTANT_SEPARATION_FLOOR_M_PER_S, RAPID_SPEED * INSTANT_SEPARATION_FRACTION))
          .margin(1e-6)
  );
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

TEST_CASE("The deepest entry points determine the sign of the spin impulse") {
  const auto first = box({}, {});
  auto second = box({}, {-RAPID_SPEED, 0});
  second.parts.front().angle_rad = 0.2;
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  CHECK(cast.contact.point_from_first_meters.y > 0.7);
  CHECK(instant_impulse(first, second, cast.contact).first_delta_spin_rad_per_s > 0);
}

TEST_CASE("An instant cast covers offset polygons beyond the center approach") {
  const auto first = box({}, {});
  auto second = box({0, 2.05}, {-RAPID_SPEED, 0});
  second.parts.front().position_meters.x = 20;
  CHECK(cast_instant_contact(first, second).state == InstantCastState::clear);

  second.center_meters.y = 1.95;
  const auto hit = cast_instant_contact(first, second);
  REQUIRE(hit.state == InstantCastState::hit);
  CHECK(hit.contact.offset_sec > 0);
}

TEST_CASE("A rapid instant cast handles the sub-slop gap at the start") {
  const auto first = box({}, {});
  auto second = box({2.003, 0}, {-RAPID_SPEED, 0});
  SECTION("a closing gap resolves at the sample") {
    const auto cast = cast_instant_contact(first, second, true);
    REQUIRE(cast.state == InstantCastState::hit);
    CHECK(cast.contact.offset_sec == 0);
    CHECK(instant_impulse(first, second, cast.contact).normal_impulse_newton_sec > 0);
  }
  SECTION("a separating gap stays clear") {
    second.velocity_m_per_s.x *= -1;
    CHECK(cast_instant_contact(first, second, true).state == InstantCastState::clear);
  }
  SECTION("a touching pair closing at the ordinary threshold goes to ordinary physics") {
    second.center_meters.x = 2;
    second.velocity_m_per_s = {-INSTANT_TOUCHING_CLOSING_M_PER_S, RAPID_SPEED};
    CHECK(cast_instant_contact(first, second, true).state == InstantCastState::ordinary_contact);
  }
  SECTION("a later strike from another part wins over a separating overlap") {
    second.center_meters.x = 1.99;
    second.velocity_m_per_s.x *= -1;
    auto trailing = second.parts.front();
    trailing.part = flop::craft::PartId{"trailing"};
    trailing.position_meters.x = -4.5;
    second.parts.push_back(trailing);
    const auto cast = cast_instant_contact(first, second, true);
    REQUIRE(cast.state == InstantCastState::hit);
    CHECK(cast.contact.offset_sec > 0);
    CHECK(cast.contact.second_part == trailing.part);
  }
}

TEST_CASE("A rotating rapid cast localizes contact during the sweep") {
  const auto first = box({}, {});
  auto second = box({}, {-RAPID_SPEED, 0});
  second.spin_rad_per_s = 40;
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  CHECK(cast.contact.offset_sec < -2 / RAPID_SPEED);
}

TEST_CASE("Rotating time of impact clears a long parallel pass with a lateral gap") {
  const auto first = box({}, {}, 10);
  auto second = box({0, 2.05}, {-RAPID_SPEED, 0}, 10);
  second.spin_rad_per_s = 1e-4;

  CHECK(cast_instant_contact(first, second).state == InstantCastState::clear);
}

TEST_CASE("The instant response combines simultaneous contacts into one rigid increment") {
  auto first = box({}, {});
  auto second = box({}, {-RAPID_SPEED, 0});
  for (auto *craft : {&first, &second}) {
    craft->parts.front().position_meters.y = 3;
    auto lower = craft->parts.front();
    lower.part = flop::craft::PartId{"lower"};
    lower.position_meters.y = -3;
    craft->parts.push_back(lower);
    craft->inertia_kg_m2 += craft->mass_kg * 9;
  }
  const auto cast = cast_instant_contact(first, second);
  REQUIRE(cast.state == InstantCastState::hit);
  REQUIRE(cast.contact.simultaneous.size() == 1);
  const auto response = instant_impulse(first, second, cast.contact);
  REQUIRE(response.status == InstantImpulseStatus::applied);
  const auto point_delta = [&](const auto &point) {
    const auto first_after =
        first.velocity_m_per_s + response.first_delta_velocity_m_per_s +
        response.first_delta_spin_rad_per_s * point.first_lever_meters.perpendicular();
    const auto second_after =
        second.velocity_m_per_s + response.second_delta_velocity_m_per_s +
        response.second_delta_spin_rad_per_s * point.second_lever_meters.perpendicular();
    return (second_after - first_after).dot(point.normal);
  };
  CHECK(point_delta(cast.contact) > 0);
  CHECK(point_delta(cast.contact.simultaneous.front()) > 0);
  CHECK(response.first_delta_spin_rad_per_s == Approx(0).margin(1e-6));
  CHECK(response.second_delta_spin_rad_per_s == Approx(0).margin(1e-6));
}

TEST_CASE("The instant impulse exposes a center separation floor outside its energy budget") {
  const auto first = box({}, {});
  const auto second = box({}, {-RAPID_SPEED, 0});
  flop::physics::InstantContact contact;
  contact.normal = {1, 0};
  contact.first_lever_meters = {0, 3};
  contact.second_lever_meters = {0, 3};
  const auto impulse = instant_impulse(first, second, contact);
  CHECK(impulse.status == InstantImpulseStatus::unreachable_separation);
}

TEST_CASE("An invalid instant cast reports an inconclusive result") {
  auto first = box({}, {});
  first.spin_rad_per_s = std::numeric_limits<double>::quiet_NaN();
  const auto second = box({}, {-RAPID_SPEED, 0});
  CHECK(cast_instant_contact(first, second).state == InstantCastState::inconclusive);
}


TEST_CASE("Opposing instant normals can transfer spin with no translational impulse") {
  auto first = box({}, {});
  auto second = box({}, {0, RAPID_SPEED});
  first.spin_rad_per_s = -100;
  second.spin_rad_per_s = 100;

  flop::physics::InstantContact contact;
  contact.normal = {1, 0};
  contact.first_lever_meters = contact.second_lever_meters = {0, 1};
  flop::physics::InstantContactPoint opposite;
  opposite.normal = {-1, 0};
  opposite.first_lever_meters = opposite.second_lever_meters = {0, -1};
  contact.simultaneous.push_back(opposite);

  const auto impulse = instant_impulse(first, second, contact);
  REQUIRE(impulse.status == InstantImpulseStatus::applied);
  CHECK(impulse.normal_impulse_newton_sec > 0);
  CHECK(impulse.first_delta_velocity_m_per_s.length() < 1e-7);
  CHECK(impulse.second_delta_velocity_m_per_s.length() < 1e-7);
  CHECK(first.spin_rad_per_s + impulse.first_delta_spin_rad_per_s > 0);
  CHECK(second.spin_rad_per_s + impulse.second_delta_spin_rad_per_s < 0);
}
