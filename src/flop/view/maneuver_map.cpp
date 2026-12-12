#include "flop/view/maneuver_map.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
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
constexpr double reference_delta_v_rate = 4000;
constexpr std::size_t forecast_search_steps = 1024;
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
  std::optional<ManeuverTrajectorySource> source;
};

const app::ManeuverNode *forecast_first(const app::ManeuverPlanner &planner, world::CraftId craft) {
  if (const auto *active = planner.executing(craft)) return active;
  const app::ManeuverNode *first = nullptr;
  for (const auto &node : planner.nodes()) {
    if (node.craft == craft && !planner.missed_at_handoff(node) &&
        (!first || std::pair{node.site.ut_sec, node.id} < std::pair{first->site.ut_sec, first->id}))
      first = &node;
  }
  return first;
}

bool can_add_to_route(
    const app::ManeuverPlanner &planner,
    world::CraftId craft,
    std::optional<ManeuverTrajectorySource> source,
    double ut
) {
  if (!source) {
    const auto *first = forecast_first(planner, craft);
    return !first || (!first->execution && ut < first->site.ut_sec);
  }
  const auto *producer = planner.find(source->node);
  if (!producer || producer->craft != craft || ut <= producer->site.ut_sec) return false;
  const auto producer_order = std::pair{producer->site.ut_sec, producer->id};
  return std::ranges::none_of(planner.nodes(), [&](const auto &node) {
    return node.craft == craft && !planner.missed_at_handoff(node) && node.site.ut_sec <= ut &&
           std::pair{node.site.ut_sec, node.id} > producer_order;
  });
}

double next_pass_ut(double ut, double now, double period) {
  const double ahead = ut - now;
  if (ahead > 0 && ahead <= period) return ut;
  const double remainder = std::fmod(ahead, period);
  return std::max(
      std::nextafter(now, now + period), now + (remainder > 0 ? remainder : remainder + period)
  );
}

std::optional<app::ManeuverSite> pick_live_site(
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

std::optional<app::ManeuverSite> sample_site(
    const orbit::OrbitPatchSegments &coverage, double ut, const orbit::RefFrameManager &frames
) {
  const auto *patch = coverage.patch_at(ut);
  if (!patch) return {};
  const auto sample = coverage.sample_at(ut, patch->orbit.frame_id, frames);
  if (!sample) return {};
  return app::ManeuverSite{ut, sample->native_frame_id, sample->state};
}

template <typename Eligible>
std::vector<ArcPick> arc_candidates(
    std::span<const MapArcPick> arcs,
    Vec2d point,
    double earliest,
    double tolerance,
    Eligible eligible,
    std::optional<orbit::FrameId> primary = {},
    std::optional<orbit::FrameId> attachment = {},
    std::optional<double> near_ut = {},
    std::optional<double> epoch = {},
    bool include_past = false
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
      if (last.ut <= first.ut || (!include_past && !arc.period && last.ut < earliest)) continue;
      const auto segment = last.target - first.target;
      const double length_squared = segment.dot(segment);
      if (!(length_squared > 0)) continue;
      const double first_fraction =
          (include_past || arc.period)
              ? 0.0
              : std::max(0.0, (earliest - first.ut) / (last.ut - first.ut));
      const double fraction =
          std::clamp((point - first.target).dot(segment) / length_squared, first_fraction, 1.0);
      const auto target = first.target + fraction * segment;
      const auto distance = (point - target).length();
      const double raw_ut = std::lerp(first.ut, last.ut, fraction);
      const double ut = arc.period ? next_pass_ut(raw_ut, earliest, *arc.period) : raw_ut;
      if (distance <= tolerance && eligible(arc, ut) &&
          (!best || distance + 1e-5 < best->distance ||
           (near_ut && std::abs(distance - best->distance) <= 1e-5 &&
            std::abs(ut - *near_ut) < std::abs(best->ut - *near_ut))))
        best = ArcPick{
            ut,
            target,
            arc.frame,
            arc.attachment,
            distance,
            arc.color,
            arc.period ? std::optional{arc.epoch} : std::nullopt,
            arc.maneuver_source
        };
    }
    if (best && std::ranges::none_of(candidates, [&](const ArcPick &other) {
          return other.frame == best->frame && other.source == best->source &&
                 std::abs(other.ut - best->ut) < 1e-5;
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
    const MapViewport &viewport,
    std::span<const MapArcPick> arcs,
    Vec2d point,
    double ut,
    const app::ManeuverPlanner &planner,
    world::CraftId craft
) {
  const double pick_radius = 18.0 * viewport.source.width / viewport.destination.width;
  return arc_candidates(arcs, point, ut, pick_radius, [&](const auto &arc, double candidate_ut) {
    return can_add_to_route(planner, craft, arc.maneuver_source, candidate_ut);
  });
}

std::optional<ManeuverPlacement> marker_placement(
    const PresentedMap &map, Vec2d pointer, world::CraftId craft, double now
) {
  const auto id = map.label_at(pointer);
  const auto *marker_id = id ? std::get_if<OrbitMarkerId>(&*id) : nullptr;
  if (!marker_id || marker_id->craft != craft) return {};
  const auto marker = std::ranges::find(map.maneuver.labels, *id, &MapManeuverLabel::id);
  if (marker == map.maneuver.labels.end()) return {};
  return ManeuverPlacement{
      craft,
      marker->period ? next_pass_ut(marker->ut, now, *marker->period) : marker->ut,
      marker_id->frame,
      marker->period ? std::optional{marker->periodic_epoch.value_or(marker_id->epoch)}
                     : std::nullopt,
      marker_id->maneuver_source
  };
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

std::optional<app::ManeuverSite> ManeuverMap::placement_site(
    const app::ManeuverPlanner &planner,
    world::Universe &universe,
    world::CraftId craft,
    double ut,
    orbit::FrameId frame,
    std::optional<double> periodic_epoch,
    std::optional<ManeuverTrajectorySource> source
) const {
  if (ut < universe.ut_sec() || !can_add_to_route(planner, craft, source, ut)) return {};
  if (!source) return pick_live_site(universe, craft, ut, frame, periodic_epoch);
  const auto forecast = std::ranges::find(previews_, *source, &PreviewForecast::source);
  if (forecast == previews_.end()) return {};
  return sample_site(forecast->coverage, ut, universe.reference_frames());
}

std::optional<orbit::OrbitState> ManeuverMap::source_orbit(
    const app::ManeuverNode &node, app::ManeuverNeighbors neighbors, const world::Universe &universe
) const {
  const orbit::OrbitPatchSegments *coverage = nullptr;
  if (neighbors.previous) {
    const auto producer = std::ranges::find_if(previews_, [&](const auto &preview) {
      return preview.source.node == neighbors.previous->id;
    });
    if (producer != previews_.end()) coverage = &producer->coverage;
  } else if (
      const auto *craft = universe.find_craft(node.craft);
      craft && craft->forecast().source_seed_revision == craft->seed_revision()
  ) {
    coverage = &craft->forecast().segments;
  }
  if (const auto *patch = coverage ? coverage->patch_at(node.site.ut_sec) : nullptr)
    return patch->orbit;
  return {};
}

std::optional<ManeuverContextPick> ManeuverMap::context_pick(
    const PresentedMap &map,
    Vec2d pointer,
    const app::ManeuverPlanner &planner,
    const world::Universe &universe
) const {
  if (drag_) return {};
  const auto target = map.viewport.to_target(pointer, map.logical);
  if (!target) return {};
  const auto craft = universe.controls().active_craft_id();
  if (const auto *grip = grip_at(map, pointer)) {
    if (const auto *node = planner.find(grip->node); node && node->craft == craft) {
      const auto drawable = map.viewport.drawable;
      const Vec2d center{
          grip->drawable.x * map.logical.width / drawable.width,
          grip->drawable.y * map.logical.height / drawable.height
      };
      return ManeuverContextPick{
          map.viewport.to_target(center, map.logical).value_or(*target), node->id
      };
    }
  }
  if (const auto label = map.label_at(pointer); label && std::holds_alternative<Focus>(*label))
    return {};
  const double now = universe.ut_sec();
  if (const auto placement = marker_placement(map, pointer, craft, now))
    return ManeuverContextPick{*target, *placement};

  const double radius = 18.0 * map.viewport.source.width / map.viewport.destination.width;
  const auto displayed = arc_candidates(
      map.maneuver.arcs,
      *target,
      now,
      radius,
      [](const auto &, double) { return true; },
      {},
      {},
      {},
      {},
      true
  );
  if (displayed.empty()) return {};
  const auto eligible = nearby_arcs(map.viewport, map.maneuver.arcs, *target, now, planner, craft);
  const auto index = pointer_ && (*pointer_ - pointer).length() <= 2 ? candidate_index_ : 0;
  // Preserve the highlighted choice on overlapping arcs. A nearer unavailable point
  // still gets its own disabled action instead of silently snapping to a different point.
  const bool use_eligible =
      !eligible.empty() &&
      (index != 0 || eligible.front().distance <= displayed.front().distance + 1e-5);
  const auto &picked = use_eligible ? eligible[index % eligible.size()] : displayed.front();
  return ManeuverContextPick{
      picked.target,
      ManeuverPlacement{craft, picked.ut, picked.frame, picked.periodic_epoch, picked.source}
  };
}

std::optional<std::variant<app::ManeuverId, app::ManeuverSite>> ManeuverMap::resolve_context_action(
    const ManeuverContextPick &pick, const app::ManeuverPlanner &planner, world::Universe &universe
) const {
  const auto craft = universe.controls().active_craft_id();
  if (const auto *id = std::get_if<app::ManeuverId>(&pick.action)) {
    if (const auto *node = planner.find(*id); node && node->craft == craft) return *id;
    return {};
  }
  const auto &placement = std::get<ManeuverPlacement>(pick.action);
  if (placement.craft != craft) return {};
  if (const auto site = placement_site(
          planner,
          universe,
          craft,
          placement.ut,
          placement.frame,
          placement.periodic_epoch,
          placement.source
      ))
    return *site;
  return {};
}

bool ManeuverMap::context_action_available(
    const ManeuverContextPick &pick, const app::ManeuverPlanner &planner, world::Universe &universe
) const {
  return resolve_context_action(pick, planner, universe).has_value();
}

bool ManeuverMap::invoke_context_action(
    const ManeuverContextPick &pick, app::ManeuverPlanner &planner, world::Universe &universe
) {
  const auto action = resolve_context_action(pick, planner, universe);
  if (!action) return false;
  if (const auto *id = std::get_if<app::ManeuverId>(&*action)) focus_ = *id;
  else
    focus_ =
        planner.add(universe.controls().active_craft_id(), std::get<app::ManeuverSite>(*action));
  drag_.reset();
  editor_.select(focus_);
  editor_.cancel_input();
  editor_.clear_time_request();
  return true;
}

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
  const auto *focused = focus_ ? planner.find(*focus_) : nullptr;
  if (editor_available && !drag_ && focused &&
      editor_.route(
          event,
          *map,
          planner,
          universe,
          source_orbit(*focused, planner.neighbors(*focused), universe)
      )) {
    if (!planner.find(*focus_)) focus_.reset();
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
      const auto picks = nearby_arcs(
          map->viewport, map->maneuver.arcs, *target, universe.ut_sec(), planner, craft
      );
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
        if (const auto point = marker_placement(*map, *pointer_, craft, universe.ut_sec())) {
          if (const auto site = placement_site(
                  planner,
                  universe,
                  craft,
                  point->ut,
                  point->frame,
                  point->periodic_epoch,
                  point->source
              )) {
            focus_ = planner.add(craft, *site);
            return true;
          }
        }
        const auto picks = nearby_arcs(
            map->viewport, map->maneuver.arcs, *target, universe.ut_sec(), planner, craft
        );
        if (!picks.empty()) {
          const auto &pick = picks[candidate_index_ % picks.size()];
          if (const auto site = placement_site(
                  planner, universe, craft, pick.ut, pick.frame, pick.periodic_epoch, pick.source
              )) {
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
        if (node->execution) return true;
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
      const auto *node = planner.find(drag_->draft.id);
      const auto neighbors = node ? planner.neighbors(*node) : app::ManeuverNeighbors{};
      const auto *edit = time_edit_ && time_edit_->node == drag_->draft.id ? &*time_edit_ : nullptr;
      const bool predicted = neighbors.previous;
      const bool has_edit_arcs =
          edit && std::ranges::any_of(map->maneuver.time_edit_arcs, [&](const auto &arc) {
            return arc.maneuver_source == edit->source && arc.attachment == drag_->attachment;
          });
      const auto &arcs = has_edit_arcs ? map->maneuver.time_edit_arcs : map->maneuver.arcs;
      const auto picks = arc_candidates(
          arcs,
          *position,
          universe.ut_sec(),
          std::numeric_limits<double>::infinity(),
          [&](const auto &arc, double ut) {
            if (!node || !neighbors.allows(ut)) return false;
            if (!predicted) return !arc.maneuver_source;
            return arc.maneuver_source && arc.maneuver_source->node == neighbors.previous->id &&
                   (!has_edit_arcs || arc.maneuver_source == edit->source);
          },
          predicted ? std::nullopt : std::optional{drag_->draft.site.frame},
          drag_->attachment,
          drag_->draft.site.ut_sec,
          predicted ? std::nullopt : drag_->epoch
      );
      if (!picks.empty()) {
        const auto &pick = picks.front();
        std::optional<app::ManeuverSite> site;
        if (!predicted) {
          site = pick_live_site(universe, craft, pick.ut, pick.frame, pick.periodic_epoch);
        } else if (has_edit_arcs) {
          site = sample_site(edit->coverage, pick.ut, universe.reference_frames());
        } else if (pick.source) {
          const auto forecast =
              std::ranges::find(previews_, *pick.source, &PreviewForecast::source);
          if (forecast != previews_.end())
            site = sample_site(forecast->coverage, pick.ut, universe.reference_frames());
        }
        if (site) (void)drag_->draft.move_to(*site);
      }
    }
  } else if (is_finite(pixels)) {
    if (const auto *node = planner.find(drag_->draft.id)) drag_->draft = *node;
  }
  if (release) {
    if (auto *node = planner.find(drag_->draft.id); node && !node->execution) {
      if (drag_->draft.site.ut_sec == node->site.ut_sec) {
        drag_->draft.delivered_delta_v = node->delivered_delta_v;
      }
      *node = drag_->draft;
    }
    drag_.reset();
  }
  return true;
}

void ManeuverMap::advance_drag(double real_dt_sec) {
  if (!drag_ || drag_->displacement == 0 || !(real_dt_sec > 0)) return;
  auto value = drag_->draft.components();
  const double rate = reference_delta_v_rate *
                      std::expm1(std::abs(drag_->displacement) / reference_drag_pixels) /
                      std::expm1(1.0);
  const double change = std::copysign(rate, drag_->displacement) * real_dt_sec;
  if (drag_->axis == prograde_axis) value.x += change;
  else value.y += change;
  (void)drag_->draft.set_components(value);
}

bool ManeuverMap::extend_time_edit(
    const app::ManeuverNode &node,
    app::ManeuverNeighbors neighbors,
    const PreviewForecast &incoming,
    const world::Universe &universe
) {
  const auto &frames = universe.reference_frames();
  if (!time_edit_ || time_edit_->node != node.id || time_edit_->seed != incoming.seed ||
      time_edit_->source.node != incoming.source.node) {
    time_edit_ = TimeEditForecast{
        node.id, {incoming.source.node, ++next_preview_revision_}, incoming.seed, incoming.coverage
    };
  }
  auto &edit = *time_edit_;
  const auto *patch = incoming.coverage.patch_at(node.site.ut_sec);
  const double period =
      patch ? orbit::geometry(
                  frames.frame(patch->orbit.frame_id).gravitational_parameter, patch->orbit
              )
                  .period
            : std::numeric_limits<double>::infinity();
  const double begin = std::max(
      incoming.seed.epoch,
      std::isfinite(period) ? node.site.ut_sec - period / 2 : incoming.seed.epoch
  );
  double end = std::isfinite(period)
                   ? std::max(begin + period, node.site.ut_sec + period / 2)
                   : preview_horizon(frames, {node.site.ut_sec, node.site.state, node.site.frame});
  const auto requested = editor_.requested_time();
  if (requested && neighbors.allows(*requested)) end = std::max(end, *requested);
  if (neighbors.next) end = std::min(end, neighbors.next->site.ut_sec);
  // Keep the visible forecast cut at the edited burn. Only this copy can look past it.
  bool advanced = false;
  try {
    advanced = std::isfinite(end) &&
               orbit::extend_patches(frames, edit.coverage, end, forecast_search_steps);
  } catch (const std::exception &) {
    // Leave the verified prefix available for dragging and for edits within its coverage.
  }
  if (advanced || !edit.sample_begin || *edit.sample_begin != begin) {
    edit.sample_begin = begin;
    edit.paths = sample_trajectory_paths(
                     edit.coverage, frames, begin, std::numeric_limits<double>::infinity(), false
    )
                     .paths;
    for (auto &path : edit.paths)
      path.maneuver_source = edit.source;
  }
  return advanced && edit.coverage.endpoint_resolved;
}

std::span<const TrajectoryPath> ManeuverMap::update_preview(
    app::ManeuverPlanner &planner, world::Universe &universe
) {
  const auto craft = universe.controls().active_craft_id();
  auto *focused = focus_ ? planner.find(*focus_) : nullptr;
  editor_.select(focused && focused->craft == craft ? focus_ : std::nullopt);
  if (drag_) {
    const auto *node = planner.find(drag_->draft.id);
    if (!node || node->execution) drag_.reset();
  }
  if (focused && focused->craft == craft && planner.missed_at_handoff(*focused))
    editor_.update(*focused, planner.neighbors(*focused), universe, nullptr, false);

  const auto *first = forecast_first(planner, craft);
  const auto *handoff = planner.last_burn(craft);

  std::vector<app::ManeuverNode *> nodes;
  for (const auto &node : planner.nodes()) {
    if (node.craft != craft || planner.missed_at_handoff(node) ||
        (first && std::pair{node.site.ut_sec, node.id} < std::pair{first->site.ut_sec, first->id}))
      continue;
    if (drag_ && drag_->draft.id == node.id) {
      if (drag_->draft.site.ut_sec == node.site.ut_sec) {
        drag_->draft.delivered_delta_v = node.delivered_delta_v;
      }
      nodes.push_back(&drag_->draft);
    } else {
      nodes.push_back(planner.find(node.id));
    }
  }
  std::ranges::sort(nodes, {}, [](const auto *node) {
    return std::pair{node->site.ut_sec, node->id};
  });

  const auto &frames = universe.reference_frames();
  bool changed = false;
  std::size_t resolved = 0;
  bool time_edit_used = false;
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    auto &node = *nodes[i];
    const auto *committed = focus_ == node.id ? planner.find(node.id) : nullptr;
    if (committed) {
      const auto neighbors = planner.neighbors(*committed);
      bool progress = false;
      if (i > 0) {
        progress = extend_time_edit(*committed, neighbors, previews_[i - 1], universe);
        time_edit_used = true;
      }
      if (!drag_)
        editor_.update(
            node, neighbors, universe, time_edit_used ? &time_edit_->coverage : nullptr, progress
        );
    }
    if (!node.execution && i == 0) {
      if (node.site.ut_sec >= universe.ut_sec()) {
        auto site = app::verified_maneuver_site(universe, craft, node.site.ut_sec);
        if (!site && handoff) {
          try {
            (void)app::request_maneuver_coverage(universe, craft, node.site.ut_sec);
            site = app::verified_maneuver_site(universe, craft, node.site.ut_sec);
          } catch (const std::exception &) {
            // Preserve the authored node when the actual trajectory cannot reach its UT.
          }
        }
        if (!site) break;
        node.site = *site;
      }
    } else if (!node.execution) {
      const auto &incoming = previews_[i - 1].coverage;
      auto site = sample_site(incoming, node.site.ut_sec, frames);
      if (!site && time_edit_used && time_edit_->node == node.id)
        site = sample_site(time_edit_->coverage, node.site.ut_sec, frames);
      if (!site) break;
      node.site = *site;
    }

    auto state = node.site.state;
    state.velocity += node.remaining_delta_v();
    if (!is_finite(state.velocity)) break;
    const orbit::OrbitState seed =
        node.execution ? node.execution->planned_exit
                       : orbit::OrbitState{node.site.ut_sec, state, node.site.frame};
    const auto cutoff =
        i + 1 < nodes.size() ? std::optional{nodes[i + 1]->site.ut_sec} : std::nullopt;

    const bool replace = i >= previews_.size() || previews_[i].source.node != node.id ||
                         previews_[i].seed != seed || previews_[i].cutoff != cutoff;
    if (replace) {
      const auto end = cutoff ? *cutoff : trajectory_forecast_end(frames, seed, seed.epoch);
      if (!std::isfinite(end) || end < seed.epoch) break;
      if (i < previews_.size()) previews_.resize(i);
      previews_.push_back(
          {{node.id, 0},
           seed,
           orbit::build_patches(frames, seed, seed.epoch, end, forecast_search_steps),
           end,
           cutoff,
           {}}
      );
    }
    auto &preview = previews_[i];
    ++resolved;
    if (preview.complete) continue;
    auto &coverage = preview.coverage;
    bool advanced = replace;
    for (std::size_t pass = 0; pass < map_forecast_horizon_passes; ++pass) {
      if (!cutoff)
        preview.end_ut = extend_arrival_horizon(frames, coverage, seed.epoch, preview.end_ut);
      if (coverage.searched_through >= preview.end_ut || !coverage.endpoint_resolved) break;
      if (!orbit::extend_patches(frames, coverage, preview.end_ut, forecast_search_steps)) break;
      advanced = true;
      // A step-limited prefix can be resumed on the next map update.
      if (coverage.searched_through < preview.end_ut) break;
    }
    if (!cutoff)
      preview.end_ut = extend_arrival_horizon(frames, coverage, seed.epoch, preview.end_ut);
    preview.complete = !coverage.endpoint_resolved || coverage.searched_through >= preview.end_ut;
    if (!advanced) continue;
    preview.source.revision = ++next_preview_revision_;
    double display_end = preview.end_ut;
    if (cutoff) {
      const double pass_end = trajectory_forecast_end(frames, seed, seed.epoch);
      display_end =
          std::min(*cutoff, extend_arrival_horizon(frames, coverage, seed.epoch, pass_end));
    }
    preview.paths = sample_trajectory_paths(
                        coverage, frames, seed.epoch, display_end, !cutoff || display_end < *cutoff
    )
                        .paths;
    for (auto &path : preview.paths)
      path.maneuver_source = preview.source;
    changed = true;
  }
  if (!time_edit_used) time_edit_.reset();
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
  const auto *first = forecast_first(planner, craft);
  for (const auto &node : planner.nodes()) {
    if (node.craft != craft) continue;
    const auto output = std::ranges::find_if(previews_, [&](const auto &preview) {
      return preview.source.node == node.id;
    });
    std::optional<ManeuverTrajectorySource> incoming;
    if (&node != first && output != previews_.begin() && output != previews_.end())
      incoming = std::prev(output)->source;
    const auto &shown = drag_ && drag_->draft.id == node.id ? drag_->draft : node;
    const auto &site = shown.site;
    const bool focused = focus_ == node.id;
    if (focused && show_editor) {
      const auto neighbors = planner.neighbors(node);
      std::string_view forecast_status;
      if (planner.missed_at_handoff(node)) forecast_status = "Missed at handoff";
      else if (output == previews_.end()) forecast_status = "Forecast unavailable";
      else if (node.authored_frame && *node.authored_frame != node.site.frame)
        forecast_status = "Primary changed";
      frame.maneuver.editor = editor_.layout(
          shown,
          neighbors,
          universe,
          viewport.drawable,
          source_orbit(shown, neighbors, universe),
          forecast_status
      );
    }
    struct Placement {
      orbit::FrameId attachment;
      std::optional<double> epoch;
    };
    std::vector<Placement> placements;
    for (const auto &path : frame.maneuver_placements) {
      if ((!incoming && &node != first) || path.maneuver_source != incoming ||
          path.frame != site.frame || site.ut_sec < path.interval.begin_ut ||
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
      if (!shown.execution) {
        handles(basis.prograde, prograde_color, prograde_axis);
        handles(basis.radial_out, radial_color, radial_axis);
      }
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
      const auto picks =
          nearby_arcs(viewport, frame.maneuver.arcs, *target, frame.ut_sec, planner, craft);
      if (!picks.empty()) {
        const auto &pick = picks[candidate_index_ % picks.size()];
        if (const auto position = viewport.to_drawable(pick.target))
          frame.draw.maneuver_shapes.push_back({*position, *position, 8, pick.color});
      }
    }
  }
}

std::span<const MapEncounter> ManeuverMap::preview_encounters(
    world::Universe &universe, const std::optional<Focus> &target
) {
  return preview_encounters_.update(
      universe,
      target,
      preview_paths_,
      preview_paths_.empty() ? universe.ut_sec() : preview_paths_.back().verified_end_ut
  );
}

} // namespace flop::view
