#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <stdexcept>

#include "flop/world/local_physics.hpp"

namespace flop::world {
namespace {

struct Collision {
  CraftId neighbor;
  double ut_sec;
  Vec2d point_from_anchor_meters;
  Vec2d normal;
};

struct Pass {
  const orbit::OriginHierarchy &origins;
  physics::RigidProxy first;
  physics::RigidProxy second;
  double radius_meters;
  double begin_ut_sec;
  double end_ut_sec;

  orbit::StateVectors relative_at(double ut) const {
    const auto a = first.craft.forecast().segments.sample_at(ut, origins);
    const auto b = second.craft.forecast().segments.sample_at(ut, origins);
    if (!a || !b) throw std::domain_error("Missing warped encounter coverage");
    const auto shift = origins.offset(b->native_origin_id, a->native_origin_id, ut);
    return {
        b->state.position + shift.position - a->state.position,
        b->state.velocity + shift.velocity - a->state.velocity
    };
  }

  // bracket the inbound radius crossing near this minimum, even on a multi-orbit tick
  double entry_ut(double inside) const {
    const double speed = relative_at(inside).velocity.length();
    double width = speed > 0 ? 2 * radius_meters / speed : inside - begin_ut_sec;
    double outside = std::max(begin_ut_sec, inside - width);
    while (relative_at(outside).position.length() <= radius_meters) {
      if (outside == begin_ut_sec) return begin_ut_sec;
      width *= 2;
      outside = std::max(begin_ut_sec, inside - width);
    }
    for (;;) {
      const double mid = std::midpoint(outside, inside);
      if (mid == outside || mid == inside) return outside;
      if (relative_at(mid).position.length() > radius_meters) outside = mid;
      else inside = mid;
    }
  }

  std::optional<Collision> sweep(CraftId neighbor, double entry) const {
    const auto relative = relative_at(entry);
    const double speed = relative.velocity.length();
    if (speed == 0) return {};
    // freeze attitude and linearize relative motion for just the local flyby
    const double duration = std::min(end_ut_sec - entry, 2 * radius_meters / speed);
    const auto hit =
        physics::cast_rigid_craft(first, second, relative, entry - begin_ut_sec, duration);
    if (!hit) return {};
    return Collision{
        neighbor,
        std::min(end_ut_sec, entry + hit->time_sec),
        hit->point_from_first_meters,
        hit->normal
    };
  }
};

// a single frictionless, inelastic normal impulse at the contact point
Vec2d collision_impulse(
    const craft::Craft &first,
    const craft::Craft &second,
    const orbit::StateVectors &relative,
    Vec2d point,
    Vec2d normal
) {
  const auto a = first.mass_properties();
  const auto b = second.mass_properties();
  const double arm_a = point.cross(normal);
  const double arm_b = (point - relative.position).cross(normal);
  const double closing = -relative.velocity.dot(normal) +
                         arm_a * first.newtonian().angular_velocity_rad_per_s() -
                         arm_b * second.newtonian().angular_velocity_rad_per_s();
  if (closing <= 1e-7) return {};
  const double inverse_mass = 1 / a.total_mass_kg + 1 / b.total_mass_kg +
                              arm_a * arm_a / a.moment_of_inertia_kg_m2 +
                              arm_b * arm_b / b.moment_of_inertia_kg_m2;
  return normal * (closing / inverse_mass);
}

} // namespace

TickResult Universe::tick_warp(double end_ut_sec) {
  const auto anchor = warp_physics_->anchor_id;
  const physics::RigidProxy first{craft(anchor), warp_physics_->colliders.at(anchor)};
  TickResult result;
  // suppress repeated impulses from the same overlapping pass, not later encounters
  std::map<CraftId, double> resolved;
  while (ut_sec_ < end_ut_sec) {
    std::optional<Collision> earliest;
    const double anchor_radius = interaction_radius_meters(first.craft, first.colliders);
    for (const auto &[id, geometry] : warp_physics_->colliders) {
      if (id == anchor) continue;
      const double radius = anchor_radius + interaction_radius_meters(craft(id), geometry);
      const double end = earliest ? earliest->ut_sec : end_ut_sec;
      if (end == ut_sec_) break;
      try {
        const auto pair = predict_craft_interaction(anchor, id, radius, end);
        if (!pair.complete) {
          result.blocked = BlockedTick{
              id,
              end,
              pair.searched_through_ut_sec,
              TickBlockReason::incomplete_coverage,
              "Incomplete warped encounter search"
          };
          return result;
        }
        if (pair.distance_meters > radius && !pair.encounter) continue;
        const Pass pass{origins_, first, {craft(id), geometry}, radius, ut_sec_, end};
        std::optional<double> last_entry;
        const auto check = [&](double entry) {
          if (last_entry == entry) return false;
          last_entry = entry;
          if (const auto it = resolved.find(id); it != resolved.end() && entry <= it->second)
            return false;
          const auto event = pass.sweep(id, entry);
          if (!event || (earliest && event->ut_sec >= earliest->ut_sec)) return false;
          earliest = event;
          return true;
        };
        if (pair.distance_meters <= radius && check(ut_sec_)) continue;
        if (!pair.encounter) continue;
        // an earlier overlap of bounding circles may have been a polygon miss
        const auto &cache = encounters_.at(std::minmax(anchor, id));
        for (const auto &item : cache.approaches) {
          if (item.ut_sec > end) break;
          if (item.distance_meters <= radius && check(pass.entry_ut(item.ut_sec))) break;
        }
        if (pass.relative_at(end).position.length() <= radius) check(pass.entry_ut(end));
      } catch (const std::domain_error &error) {
        result.blocked =
            BlockedTick{id, end, {}, TickBlockReason::invalid_trajectory, error.what()};
        return result;
      }
    }

    const double until = earliest ? earliest->ut_sec : end_ut_sec;
    if (until > ut_sec_) {
      auto interval = tick_interval(until - ut_sec_);
      result.facts.insert(result.facts.end(), interval.facts.begin(), interval.facts.end());
      if (interval.blocked) {
        result.blocked = std::move(interval.blocked);
        return result;
      }
    }
    if (!earliest) break;
    const auto id = earliest->neighbor;
    resolved[id] = ut_sec_;
    const auto a = sample_live_craft(anchor).value();
    const auto b = sample_live_craft(id, a.output_origin_id).value();
    const orbit::StateVectors relative{
        b.state.position - a.state.position, b.state.velocity - a.state.velocity
    };
    const auto point = earliest->point_from_anchor_meters;
    const auto impulse =
        collision_impulse(craft(anchor), craft(id), relative, point, earliest->normal);
    if (impulse == Vec2d{}) continue;
    const auto apply = [&](CraftId target, Vec2d arm, Vec2d kick) {
      auto &body = *craft_.at(target).craft;
      const auto mass = body.mass_properties();
      auto state = body.state_at(ut_sec_);
      state.velocity += kick / mass.total_mass_kg;
      body.install_orbit_seed({ut_sec_, state, body.origin_id()});
      auto &motion = body.newtonian();
      const double momentum = motion.angular_momentum_kg_m2_per_s() + arm.cross(kick);
      motion.set_solved_attitude(
          motion.angle_rad(), momentum / mass.moment_of_inertia_kg_m2, momentum
      );
    };
    apply(anchor, point, -impulse);
    apply(id, point - relative.position, impulse);
    publish_tick(ut_sec_);
    result.facts.emplace_back(AppliedCraftCollision{anchor, id, ut_sec_, impulse});
  }
  return result;
}

} // namespace flop::world
