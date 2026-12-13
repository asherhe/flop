#include "flop/view/particle_scene.hpp"

#include <algorithm>
#include <iterator>

#include "flop/craft/plugins/plugins.hpp"
#include "flop/utils/color.hpp"
#include "flop/world/universe.hpp"

namespace flop::view {

void ParticleScene::clear() {
  particles_.clear();
  frame_.reset();
  emitters_.clear();
}

void ParticleScene::step(
    const world::Universe &universe,
    const world::ComovingFrame &frame,
    const world::ComovingFrameStep &step
) {
  auto correction = step.ballistic_correction;
  // both changes are applied to the endpoint, before spawning into the new coordinates.
  if (step.rebase) {
    // comoving frames use parallel axes, so the transformed origin gives the shift and boost
    const auto rebase = step.rebase->transform_motion({});
    correction.position += rebase.position;
    correction.velocity += rebase.velocity;
  }
  particles_.advance(step.dt_sec, correction);
  frame_ = frame.snapshot();

  const auto &frames = universe.reference_frames();
  for (const auto &craft : universe.crafts()) {
    const auto id = static_cast<world::CraftId>(craft.runtime_id());
    const auto sample = universe.sample_live_craft(id).value();
    const auto state =
        frame_->to_local(frames, {sample.ut_sec, sample.state, sample.output_frame_id});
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
        entry->emitter.position_meters = state.position + arm;
        entry->emitter.velocity_m_per_s = state.velocity + arm.perpendicular() * omega;
        entry->emitter.angle_rad = angle + part.angle_rad + config.line_angle_rad;
        entry->emitter.strength = particle->emission_strength();
        particles_.emit(entry->emitter, step.dt_sec);
      }
    }
  }
}

void ParticleScene::append_draw_data(
    FrameDrawData &frame,
    const OrthographicProjection &projection,
    const orbit::RefFrameManager &frames,
    const orbit::OrbitState &focus,
    Vec2d camera_position
) const {
  if (!frame_ || particles_.particles().empty()) return;
  const auto camera_in_frame = frame_->to_local(frames, focus).position + camera_position;
  for (const auto &particle : particles_.particles()) {
    const auto &config = *particle.config;
    if (config.color.empty() || config.alpha.empty() || config.size.empty()) continue;
    const double t = std::clamp(particle.age_sec / particle.lifetime_sec, 0.0, 1.0);
    const double size = particle.start_size_meters * config.size.evaluate(t);
    const double alpha = config.alpha.evaluate(t);
    const double intensity = config.intensity.evaluate(t);
    const auto color = config.color.evaluate(t).srgb_to_linear().scale_rgb(intensity);
    const auto [x, y] = projection.project(particle.position_meters - camera_in_frame);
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
