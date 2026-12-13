#include "flop/view/particle_scene.hpp"

#include <algorithm>
#include <optional>
#include <vector>

#include "flop/utils/color.hpp"
#include "flop/world/particle_manager.hpp"

namespace flop::view {

void append_particle_draw_data(
    const world::ParticleManager &manager,
    FrameDrawData &frame,
    const OrthographicProjection &projection,
    const orbit::RefFrameManager &frames,
    const orbit::OrbitState &focus,
    Vec2d camera_position
) {
  const world::CoordFrameSnapshot focus_frame{focus};
  const auto camera = world::FixedFrame{{camera_position, 0}}.snapshot(focus_frame);
  std::vector<std::optional<world::CoordTransform>> transforms(manager.emitter_count());
  for (const auto &particle : manager.system().particles()) {
    auto source = manager.particle_frame(particle.emitter_index);
    if (!source || !frames.has_frame(source->origin.frame_id)) continue;
    // Retained poses are fixed in their last orbital frame after their owner disappears.
    source->origin.epoch = focus.epoch;
    auto &transform = transforms[particle.emitter_index];
    if (!transform) transform = world::CoordTransform::between(frames, *source, camera);
    const auto &config = *particle.config;
    if (config.color.empty() || config.alpha.empty() || config.size.empty()) continue;
    const double t = std::clamp(particle.age_sec / particle.lifetime_sec, 0.0, 1.0);
    const double size = particle.start_size_meters * config.size.evaluate(t);
    const double alpha = config.alpha.evaluate(t);
    const double intensity = config.intensity.evaluate(t);
    const auto color = config.color.evaluate(t).srgb_to_linear().scale_rgb(intensity);
    const auto [x, y] = projection.project(transform->transform_point(particle.position_meters));
    frame.particles.push_back(
        {{static_cast<float>(x), static_cast<float>(y)},
         static_cast<float>(size * projection.pixels_per_meter),
         {color.r, color.g, color.b, static_cast<float>(color.a * alpha)},
         static_cast<float>(
             transform->transform_pose({{}, particle.angle_rad}).angle_rad -
             projection.orientation_rad
         ),
         particle.config}
    );
  }
}

} // namespace flop::view
