#include "flop/view/particle_scene.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/utils/color.hpp"

namespace flop::view {
namespace {

// TODO(particles): use a dedicated, recentered particle reference frame to avoid
// subtracting large root-frame positions when locating emitters relative to the focus
orbit::FrameId root_frame(const world::Universe &universe) {
  const auto frames = universe.reference_frames().frames();
  return std::ranges::find_if(frames, [](const auto &frame) { return !frame.parent; })->id;
}

Vec2d focus_position(const world::Universe &universe, const Focus &focus, orbit::FrameId root) {
  return std::visit(
      [&](const auto &id) -> Vec2d {
        using T = std::decay_t<decltype(id)>;
        if constexpr (std::is_same_v<T, std::string>) {
          return universe.sample_live_body(universe.body(id).id(), root).value().state.position;
        } else {
          const auto sample = universe.sample_live_craft(id, root);
          if (!sample) {
            throw std::out_of_range(
                "Unknown craft id: " + std::to_string(static_cast<std::uint64_t>(id))
            );
          }
          return sample->state.position;
        }
      },
      focus
  );
}

} // namespace

void ParticleScene::set_focus(const Focus &focus) {
  if (!focus_ || *focus_ != focus) {
    // a physical reference frame can preserve particles across focus changes later
    particles_.clear();
    emitters_.clear();
    focus_ = focus;
  }
}

void ParticleScene::begin_step(const world::Universe &universe, const Focus &focus) {
  set_focus(focus);
  origin_meters_ = focus_position(universe, focus, root_frame(universe));
}

void ParticleScene::end_step(const world::Universe &universe, const Focus &focus, double dt_sec) {
  set_focus(focus);
  const auto root = root_frame(universe);
  const auto focus_after = focus_position(universe, focus, root);
  particles_.advance(dt_sec, focus_after - origin_meters_);
  origin_meters_ = focus_after;
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto state = universe.sample_live_craft(id, root).value().state;
    const auto com = craft.mass_properties().center_of_mass_meters;
    const double angle = craft.newtonian().angle_rad();
    const double omega = craft.newtonian().angular_velocity_rad_per_s();
    for (const auto &part : craft.parts()) {
      for (const auto &plugin : part.installed_plugins()) {
        const auto *particle = dynamic_cast<const craft::plugin::ParticlePlugin *>(plugin.get());
        if (!particle || !particle->enabled() || !(particle->emission_strength() > 0.0)) continue;
        const world::PluginTarget target{id, part.part_id(), plugin->id()};
        auto entry = std::ranges::find(emitters_, target, &Entry::target);
        if (entry == emitters_.end()) {
          emitters_.push_back({target, {}});
          entry = std::prev(emitters_.end());
          entry->emitter.config = particle->emitter_config();
        }
        const auto &config = particle->config();
        const auto arm =
            (part.position_meters + config.line_position_meters.rotate(part.angle_rad) - com)
                .rotate(angle);
        entry->emitter.position_meters = state.position - focus_after + arm;
        entry->emitter.velocity_m_per_s = state.velocity + arm.perpendicular() * omega;
        entry->emitter.angle_rad = angle + part.angle_rad + config.line_angle_rad;
        entry->emitter.strength = particle->emission_strength();
        particles_.emit(entry->emitter, dt_sec);
      }
    }
  }
}

void ParticleScene::append_draw_data(
    FrameDrawData &frame, const OrthographicProjection &projection, Vec2d camera_position
) const {
  for (const auto &particle : particles_.particles()) {
    const auto &config = *particle.config;
    if (config.color.empty() || config.alpha.empty() || config.size.empty()) continue;
    const double t = std::clamp(particle.age_sec / particle.lifetime_sec, 0.0, 1.0);
    const double size = particle.start_size_meters * config.size.evaluate(t);
    const double alpha = config.alpha.evaluate(t);
    const double intensity = config.intensity.evaluate(t);
    const auto color = config.color.evaluate(t).srgb_to_linear().scale_rgb(intensity);
    const auto [x, y] = projection.project(particle.position_meters - camera_position);
    frame.particles.push_back(
        {{static_cast<float>(x), static_cast<float>(y)},
         static_cast<float>(size * projection.pixels_per_meter),
         {color.r, color.g, color.b, static_cast<float>(color.a * alpha)},
         static_cast<float>(particle.angle_rad - projection.orientation_rad),
         particle.config}
    );
  }
}

} // namespace flop::view
