#include "flop/view/maneuver_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <ranges>
#include <utility>

#include "flop/view/map_scene.hpp"
#include "flop/view/map_viewport.hpp"
#include "flop/world/universe.hpp"

namespace flop::view {
namespace {

// Match the sRGB colors in directions.png (manual, prograde, and radial).
const Color node_color = Color{222 / 255.0f, 72 / 255.0f, 85 / 255.0f}.srgb_to_linear();
const Color prograde_color = Color{118 / 255.0f, 213 / 255.0f, 53 / 255.0f}.srgb_to_linear();
const Color radial_color = Color{99 / 255.0f, 155 / 255.0f, 1.0f}.srgb_to_linear();
constexpr double handle_length_pixels = 40;
// Half the diagonal of a fixed 1920x1080 reference, in input pixels.
constexpr double reference_drag_pixels = 1101.4535850411492;
// The map overlay rasterizes each UI texel into two drawable pixels.
constexpr double handle_stroke_pixels = 2 * 2;
constexpr int handle_end_pixels = 6 * 2;
constexpr double direction_length_pixels = 40;
constexpr unsigned time_axis = 0;
constexpr unsigned prograde_axis = 1;
constexpr unsigned radial_axis = 2;

struct ArcPick {
  double ut;
  Vec2d target;
  orbit::FrameId frame;
  orbit::FrameId attachment;
  double distance;
  Color color;
  std::optional<double> periodic_epoch;
};

double next_pass_ut(double ut, double now, double period) {
  const double ahead = ut - now;
  if (ahead > 0 && ahead <= period) return ut;
  const double remainder = std::fmod(ahead, period);
  return std::max(
      std::nextafter(now, now + period), now + (remainder > 0 ? remainder : remainder + period)
  );
}

std::optional<app::ManeuverSite> pick_site(
    world::Universe &universe,
    world::CraftId craft_id,
    double ut,
    orbit::FrameId frame,
    std::optional<double> periodic_epoch
) {
  if (periodic_epoch) {
    // The displayed lap can start before now. Verify the wrapped time on the same conic.
    const auto *forecast = app::request_maneuver_coverage(universe, craft_id, ut);
    const auto *patch = forecast ? forecast->segments.patch_at(ut) : nullptr;
    if (!patch || patch->orbit.frame_id != frame || patch->orbit.epoch != *periodic_epoch)
      return {};
  }
  return app::verified_maneuver_site(universe, craft_id, ut);
}

std::vector<ArcPick> arc_candidates(
    std::span<const MapArcPick> arcs,
    Vec2d point,
    double earliest,
    double tolerance,
    std::optional<orbit::FrameId> primary = {},
    std::optional<orbit::FrameId> attachment = {},
    std::optional<double> near_ut = {},
    std::optional<double> epoch = {}
) {
  std::vector<ArcPick> candidates;
  for (const auto &arc : arcs) {
    if ((primary && arc.frame != *primary) || (attachment && arc.attachment != *attachment) ||
        (epoch && arc.epoch != *epoch))
      continue;
    std::optional<ArcPick> best;
    for (std::size_t i = 1; i < arc.points.size(); ++i) {
      const auto &first = arc.points[i - 1];
      const auto &last = arc.points[i];
      if (last.ut <= first.ut || (!arc.period && last.ut < earliest)) continue;
      const auto segment = last.target - first.target;
      const double length_squared = segment.dot(segment);
      if (!(length_squared > 0)) continue;
      const double first_fraction =
          arc.period ? 0.0 : std::max(0.0, (earliest - first.ut) / (last.ut - first.ut));
      const double fraction =
          std::clamp((point - first.target).dot(segment) / length_squared, first_fraction, 1.0);
      const auto target = first.target + fraction * segment;
      const auto distance = (point - target).length();
      const double raw_ut = std::lerp(first.ut, last.ut, fraction);
      const double ut = arc.period ? next_pass_ut(raw_ut, earliest, *arc.period) : raw_ut;
      if (distance <= tolerance && (!best || distance + 1e-5 < best->distance ||
                                    (near_ut && std::abs(distance - best->distance) <= 1e-5 &&
                                     std::abs(ut - *near_ut) < std::abs(best->ut - *near_ut))))
        best = ArcPick{
            ut,
            target,
            arc.frame,
            arc.attachment,
            distance,
            arc.color,
            arc.period ? std::optional{arc.epoch} : std::nullopt
        };
    }
    if (best && std::ranges::none_of(candidates, [&](const ArcPick &other) {
          return other.frame == best->frame && std::abs(other.ut - best->ut) < 1e-5;
        }))
      candidates.push_back(*best);
  }
  std::ranges::stable_sort(candidates, {}, &ArcPick::distance);
  return candidates;
}

const MapManeuverGrip *grip_at(const PresentedMap &map, Vec2d pointer) {
  const Vec2d at = map.to_drawable(pointer);
  for (auto it = map.maneuver.grips.rbegin(); it != map.maneuver.grips.rend(); ++it) {
    const Vec2d delta = at - it->drawable;
    if (std::max(std::abs(delta.x), std::abs(delta.y)) <= it->radius) return &*it;
  }
  return nullptr;
}

std::vector<ArcPick> nearby_arcs(
    const MapViewport &viewport, std::span<const MapArcPick> arcs, Vec2d point, double ut
) {
  const double pick_radius = 18.0 * viewport.source.width / viewport.destination.width;
  return arc_candidates(arcs, point, ut, pick_radius);
}

double preview_horizon(const orbit::RefFrameManager &frames, const orbit::OrbitState &seed) {
  const auto mu = frames.frame(seed.frame_id).gravitational_parameter;
  const auto period = orbit::geometry(mu, seed).period;
  return std::isfinite(period) ? seed.epoch + period
                               : open_orbit_end(frames, seed, seed.state, seed.epoch);
}

Vec2d screen_direction(Vec2d direction, const OrthographicProjection &projection) {
  auto result = direction.rotate(-projection.orientation_rad);
  result.y = -result.y;
  return result / result.length();
}

} // namespace

bool ManeuverMap::route(
    const platform::InputEvent &event,
    const PresentedMap *map,
    std::optional<Vec2d> pointer,
    bool map_accessible,
    app::ManeuverPlanner &planner,
    world::Universe &universe,
    bool editor_available
) {
  using namespace platform;
  const auto craft = universe.controls().active_craft_id();
  if (focus_) {
    const auto *node = planner.find(*focus_);
    if (!node || node->craft != craft) {
      focus_.reset();
      drag_.reset();
    }
  }
  editor_.select(focus_);
  if (!map) {
    editor_.cancel_input();
    drag_.reset();
    pointer_.reset();
    return false;
  }
  if (editor_available && !drag_ && editor_.route(event, *map, planner, universe)) {
    if (focus_ && !planner.find(*focus_)) focus_.reset();
    return true;
  }
  if (!pointer_ || !pointer || (*pointer - *pointer_).length() > 2) candidate_index_ = 0;
  pointer_ = map_accessible ? pointer : std::nullopt;
  const auto target = pointer_ ? map->viewport.to_target(*pointer_, map->logical) : std::nullopt;
  const auto *key = std::get_if<KeyInput>(&event);
  if (key && key->pressed && !key->repeat) {
    if (key->key == InputKey::escape && drag_) {
      drag_.reset();
      return true;
    }
    if (key->key == InputKey::tab && target && !focus_) {
      const auto picks = nearby_arcs(map->viewport, map->maneuver.arcs, *target, universe.ut_sec());
      if (picks.size() > 1) {
        candidate_index_ = (candidate_index_ + 1) % picks.size();
        return true;
      }
    }
    if (key->key == InputKey::n && map_accessible) {
      if (focus_) {
        focus_.reset();
        editor_.select({});
        drag_.reset();
        return true;
      }
      if (target) {
        if (const auto *grip = grip_at(*map, *pointer_); grip && planner.find(grip->node)) {
          focus_ = grip->node;
          return true;
        }
        if (const auto id = map->label_at(*pointer_)) {
          const auto marker = std::ranges::find(map->maneuver.labels, *id, &MapManeuverLabel::id);
          if (marker != map->maneuver.labels.end()) {
            auto site = app::verified_maneuver_site(universe, craft, marker->ut);
            if (const auto *orbit_marker = std::get_if<OrbitMarkerId>(&marker->id);
                marker->period && orbit_marker) {
              const double ut = next_pass_ut(marker->ut, universe.ut_sec(), *marker->period);
              site = pick_site(universe, craft, ut, orbit_marker->frame, orbit_marker->epoch);
            }
            if (site) focus_ = planner.add(craft, *site);
            return true;
          }
        }
        const auto picks =
            nearby_arcs(map->viewport, map->maneuver.arcs, *target, universe.ut_sec());
        if (!picks.empty()) {
          const auto &pick = picks[candidate_index_ % picks.size()];
          if (const auto site =
                  pick_site(universe, craft, pick.ut, pick.frame, pick.periodic_epoch)) {
            focus_ = planner.add(craft, *site);
            return true;
          }
        }
      }
      if (const auto *node = planner.earliest(craft)) focus_ = node->id;
      return true;
    }
  }
  const auto *edge = std::get_if<PointerEdge>(&event);
  if (edge && edge->button == PointerButton::left && edge->pressed && target) {
    if (const auto *grip = grip_at(*map, edge->pixels)) {
      if (const auto *node = planner.find(grip->node)) {
        auto draft = *node;
        focus_ = node->id;
        editor_.select(focus_);
        editor_.cancel_input();
        editor_.clear_time_request();
        drag_ = Drag{
            draft,
            grip->attachment,
            edge->pixels,
            grip->direction,
            grip->axis,
            grip->epoch,
            grip->arm_sign
        };
        return true;
      }
    }
  }
  if (!drag_) return false;
  const auto *motion = std::get_if<PointerMotion>(&event);
  const bool release = edge && edge->button == PointerButton::left && !edge->pressed;
  if (!motion && !release) return false;
  const auto pixels = motion ? motion->pixels : edge->pixels;
  if (is_finite(pixels) && drag_->axis != time_axis) {
    drag_->displacement = (pixels - drag_->start).dot(drag_->direction);
  } else if (is_finite(pixels) && (pixels - drag_->start).length() >= 2) {
    const auto clamped = map->clamp_to_map(pixels);
    if (const auto position = map->viewport.to_target(clamped, map->logical)) {
      const auto picks = arc_candidates(
          map->maneuver.arcs,
          *position,
          universe.ut_sec(),
          std::numeric_limits<double>::infinity(),
          drag_->draft.site.frame,
          drag_->attachment,
          drag_->draft.site.ut_sec,
          drag_->epoch
      );
      if (!picks.empty()) {
        const auto &pick = picks.front();
        if (const auto site = pick_site(universe, craft, pick.ut, pick.frame, pick.periodic_epoch))
          (void)drag_->draft.move_to(*site);
      }
    }
  } else if (is_finite(pixels)) {
    if (const auto *node = planner.find(drag_->draft.id)) drag_->draft = *node;
  }
  if (release) {
    if (auto *node = planner.find(drag_->draft.id)) *node = drag_->draft;
    drag_.reset();
  }
  return true;
}

void ManeuverMap::advance_drag(double real_dt_sec) {
  if (!drag_ || drag_->displacement == 0 || !(real_dt_sec > 0)) return;
  auto value = drag_->draft.components();
  const double rate =
      2000 * std::expm1(std::abs(drag_->displacement) / reference_drag_pixels) / std::expm1(1.0);
  const double change = std::copysign(rate, drag_->displacement) * real_dt_sec;
  if (drag_->axis == prograde_axis) value.x += change;
  else value.y += change;
  (void)drag_->draft.set_components(value);
}

std::span<const TrajectoryPath> ManeuverMap::update_preview(
    app::ManeuverPlanner &planner, world::Universe &universe
) {
  const auto craft = universe.controls().active_craft_id();
  const auto *focused = focus_ ? planner.find(*focus_) : nullptr;
  editor_.select(focused && focused->craft == craft ? focus_ : std::nullopt);
  editor_.update(planner, universe);

  std::vector<app::ManeuverNode *> nodes;
  for (const auto &node : planner.nodes()) {
    if (node.craft != craft) continue;
    nodes.push_back(drag_ && drag_->draft.id == node.id ? &drag_->draft : planner.find(node.id));
  }
  std::ranges::sort(nodes, {}, [](const auto *node) {
    return std::pair{node->site.ut_sec, node->id};
  });

  constexpr std::size_t search_steps = 1024;
  const auto &frames = universe.reference_frames();
  bool changed = false;
  std::size_t resolved = 0;
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    auto &node = *nodes[i];
    if (i == 0) {
      if (node.site.ut_sec > universe.ut_sec()) {
        const auto site = app::verified_maneuver_site(universe, craft, node.site.ut_sec);
        if (!site) break;
        node.site = *site;
      }
    } else {
      const auto &incoming = previews_[i - 1].coverage;
      const auto *patch = incoming.patch_at(node.site.ut_sec);
      if (!patch) break;
      const auto sample = incoming.sample_at(node.site.ut_sec, patch->orbit.frame_id, frames);
      if (!sample) break;
      node.site = {node.site.ut_sec, sample->native_frame_id, sample->state};
    }

    auto state = node.site.state;
    state.velocity += node.remaining_delta_v();
    if (!is_finite(state.velocity)) break;
    const orbit::OrbitState seed{node.site.ut_sec, state, node.site.frame};
    const auto cutoff =
        i + 1 < nodes.size() ? std::optional{nodes[i + 1]->site.ut_sec} : std::nullopt;

    const bool replace = i >= previews_.size() || previews_[i].source.node != node.id ||
                         previews_[i].seed != seed || previews_[i].cutoff != cutoff;
    if (replace) {
      const auto end = cutoff ? *cutoff : preview_horizon(frames, seed);
      if (!std::isfinite(end) || end < seed.epoch) break;
      if (i < previews_.size()) previews_.resize(i);
      previews_.push_back(
          {{node.id, 0},
           seed,
           orbit::build_patches(frames, seed, seed.epoch, end, search_steps),
           end,
           cutoff,
           {}}
      );
    }
    auto &preview = previews_[i];
    ++resolved;
    if (!replace) {
      if (preview.complete) continue;
      if (!orbit::extend_patches(frames, preview.coverage, preview.end_ut, search_steps)) {
        preview.complete = true;
        continue;
      }
    }

    const auto &coverage = preview.coverage;
    if (!cutoff && coverage.endpoint_resolved && coverage.searched_through >= preview.end_ut &&
        std::exchange(preview.may_extend_arrival, false) && coverage.patches.size() > 1) {
      const auto arrival_end = preview_horizon(frames, coverage.patches.back().orbit);
      if (std::isfinite(arrival_end)) preview.end_ut = std::max(preview.end_ut, arrival_end);
    }
    preview.complete = !coverage.endpoint_resolved || coverage.searched_through >= preview.end_ut;
    preview.source.revision = ++next_preview_revision_;
    preview.paths = sample_trajectory_paths(coverage, frames, seed.epoch).paths;
    for (auto &path : preview.paths)
      path.maneuver_source = preview.source;
    changed = true;
  }
  if (previews_.size() != resolved) {
    previews_.resize(resolved);
    changed = true;
  }
  if (changed) {
    preview_paths_.clear();
    for (const auto &preview : previews_)
      preview_paths_.insert(preview_paths_.end(), preview.paths.begin(), preview.paths.end());
    preview_encounters_.invalidate();
  }
  return preview_paths_;
}

void ManeuverMap::draw(
    MapFrame &frame,
    const MapViewport &viewport,
    const CameraState &camera,
    const app::ManeuverPlanner &planner,
    const world::Universe &universe,
    const std::optional<Focus> &target,
    bool show_editor
) {
  const auto craft = universe.controls().active_craft_id();
  const auto &frames = universe.reference_frames();
  const auto anchor = std::ranges::find(frame.samples, camera.anchor(), &MapSample::id);
  if (anchor == frame.samples.end()) return;
  for (const auto &node : planner.nodes()) {
    if (node.craft != craft) continue;
    const auto &shown = drag_ && drag_->draft.id == node.id ? drag_->draft : node;
    const auto &site = shown.site;
    const bool focused = focus_ == node.id;
    if (focused && show_editor)
      frame.maneuver.editor = editor_.layout(shown, universe, viewport.drawable);
    struct Placement {
      orbit::FrameId attachment;
      std::optional<double> epoch;
    };
    std::vector<Placement> placements;
    for (const auto &path : frame.maneuver_placements) {
      if (path.frame != site.frame || site.ut_sec < path.interval.begin_ut ||
          site.ut_sec > path.interval.end_ut ||
          std::ranges::find(placements, path.attachment, &Placement::attachment) !=
              placements.end())
        continue;
      placements.push_back({path.attachment, path.epoch});
    }
    if (std::ranges::find(placements, site.frame, &Placement::attachment) == placements.end())
      placements.push_back({site.frame, std::nullopt});

    for (const auto &[attachment, epoch] : placements) {
      auto position = site.state.position;
      position += frames.offset(site.frame, attachment, site.ut_sec).position;
      const auto origin = frames.offset(attachment, anchor->frame, frame.ut_sec).position -
                          anchor->state.position - camera.position_meters;
      const auto center = viewport.to_drawable(
          frame.projection.project(origin + position),
          static_cast<int>(std::max(direction_length_pixels, 1.5 * handle_length_pixels) + 16)
      );
      if (!center) continue;
      const auto grip = [&](Vec2d pixels,
                            Vec2d direction,
                            unsigned axis,
                            Color color,
                            int size,
                            double arm_sign = 1) {
        frame.maneuver.grips.push_back(
            {node.id, attachment, pixels, direction, axis, size * 0.5 + 3.0, epoch, arm_sign}
        );
        frame.draw.maneuver_shapes.push_back({pixels, pixels, double(size), color});
      };
      if (!focused || attachment != site.frame) {
        grip(*center, {}, time_axis, node_color, focused ? 12 : 10);
        continue;
      }
      const auto basis =
          orbit::steering_basis(site.state.velocity, orbit::orbital_orientation(site.state));
      const auto handles = [&](std::optional<Vec2d> axis, Color color, unsigned kind) {
        if (!axis) return;
        const auto positive = screen_direction(*axis, frame.projection);
        for (const double sign : {-1.0, 1.0}) {
          const auto direction = sign * positive;
          double scale = 1;
          if (drag_ && drag_->draft.id == node.id && drag_->axis == kind && drag_->arm_sign == sign)
            scale += 0.5 * std::clamp(sign * drag_->displacement / handle_length_pixels, -1.0, 1.0);
          const auto end = *center + direction * (handle_length_pixels * scale);
          frame.draw.maneuver_shapes.push_back({*center, end, handle_stroke_pixels, color});
          grip(end, positive, kind, color, handle_end_pixels, sign);
        }
      };
      handles(basis.prograde, prograde_color, prograde_axis);
      handles(basis.radial_out, radial_color, radial_axis);
      if (shown.planned_delta_v.length() > 0) {
        const auto direction = screen_direction(shown.planned_delta_v, frame.projection);
        const auto tip = *center + direction * direction_length_pixels;
        frame.draw.maneuver_shapes.push_back({*center, tip, 2.0, node_color});
        for (const double sign : {-1.0, 1.0}) {
          const auto wing = tip - direction * 8 + direction.perpendicular() * (sign * 5);
          frame.draw.maneuver_shapes.push_back({wing, tip, 2.0, node_color});
        }
      }
      grip(*center, {}, time_axis, node_color, 12);
    }
  }

  if (!focus_ && pointer_) {
    if (const auto target = viewport.to_target(*pointer_, frame.maneuver.logical)) {
      const auto picks = nearby_arcs(viewport, frame.maneuver.arcs, *target, frame.ut_sec);
      if (!picks.empty()) {
        const auto &pick = picks[candidate_index_ % picks.size()];
        if (const auto position = viewport.to_drawable(pick.target))
          frame.draw.maneuver_shapes.push_back({*position, *position, 8, pick.color});
      }
    }
  }
}

std::span<const MapEncounter> ManeuverMap::preview_encounters(
    const world::Universe &universe, const std::optional<Focus> &target
) {
  return preview_encounters_.update(
      universe,
      target,
      preview_paths_,
      preview_paths_.empty() ? universe.ut_sec() : preview_paths_.back().samples.back().ut_sec
  );
}

} // namespace flop::view
