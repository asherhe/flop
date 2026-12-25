#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "flop/config/material_config.hpp"
#include "flop/math/vec2.hpp"
#include "flop/utils/color.hpp"
#include "flop/utils/key_curve.hpp"

namespace flop::craft::plugin {

struct CommandConfig {
  bool auto_steerable{};
  // Retained for loading existing part definitions; the braking controller
  // no longer uses PID gains.
  double kp{3.54}, ki{0.12}, kd{3.12};
};

struct ReactionWheelConfig {
  double torque_newton_meters{};
};

struct DecouplerConfig {
  std::string detach_node;
  double impulse_kg_m_per_s{};
  Vec2d direction{};
  bool consumed{};
};

struct GimbalConfig {
  // maximum deflection from the default nozzle direction, in radians
  double max_angle_rad{};
  // maximum slew rate, in radians per second
  double max_rate_rad_per_s{};
  // time from zero to the maximum rate, in seconds (acceleration limit)
  double max_rate_time_sec{};
  // bound nozzle sprite instance id, resolved like a particle emitter binding
  std::string nozzle_sprite_id;
  // gimbal pivot in part axes, shared by the nozzle sprite and the thrust point
  Vec2d pivot_meters{};
};

struct EngineConfig {
  double isp_sec{};
  double thrust_newtons{};
  std::map<std::string, double> propellant_ratio;
  // present only when the engine has a gimbal
  std::optional<GimbalConfig> gimbal;
  double flicker_speed{};
  double flicker_min{1.0};
  double flicker_max{1.0};
  // bound light instance id for flicker, resolved like a particle emitter
  std::string flicker_light_id;
  // Fixed roles: index 0 is core, index 1 is trail; empty means unbound.
  std::array<std::string, 2> particle_emitters{};
  Vec2d nozzle_position_meters{};
  double nozzle_angle_rad{};
  double screen_shake_factor{1.0};
  double screen_shake_frequency_hz{12.0};
};

struct ResourceConfig {
  std::map<std::string, double> max_amount_units;
  std::map<std::string, double> amount_units;
  std::map<std::string, int> priority;
  std::vector<std::string> resource_order{};
};

struct MaterialPropertyConfig {
  std::string type;
  std::string value;
};

struct MaterialConfig {
  std::string path;
  std::map<std::string, MaterialPropertyConfig> properties;
};

// sprite-local quad geometry. the texture is scaled to fit the rect regardless
// of aspect. the centroid is both the position and the rotation pivot. z_layer
// orders sprites scene-wide: larger layers sit further behind (camera faces +z).
struct SpriteQuad {
  // centroid offset from the part origin, in part axes
  Vec2d center_meters{};
  // full width and height of the rect
  Vec2d size_meters{};
  // rotation about the centroid
  double angle_rad{};
  int z_layer{};
};

struct SpriteConfig {
  config::MaterialOverrideConfig material;
  SpriteQuad quad;
};

struct LightConfig {
  Vec2d light_position_meters{};
  // authored normalized srgb components
  Color color;
  double intensity{};
  double inner_radius_meters{};
  double outer_radius_meters{};
  double falloff{};
  double strength{1.0};
  // distance above the sprite plane used for normal-aware lighting
  double z_offset_meters{};
};

enum class ParticleBehaviourKind { linear_quad };

struct ParticleConfig {
  ParticleBehaviourKind behaviour{ParticleBehaviourKind::linear_quad};
  Vec2d line_position_meters{};
  double line_width_meters{};
  // line lies on local x; its normal and central emission direction are local +y
  double line_angle_rad{};
  double spread_angle_rad{};
  std::array<double, 2> lifetime_sec{};
  std::array<double, 2> rate_per_sec{};
  std::array<double, 2> start_size_meters{};
  std::array<double, 2> start_speed_m_per_s{};
  std::array<double, 2> spin_rad_per_s{};
  // as srgb
  KeyCurve<Color> color;
  KeyCurve<double> alpha;
  KeyCurve<double> intensity;
  KeyCurve<double, SmoothInterpolation> size;
  config::MaterialOverrideConfig material{"material:particle"};
};

using PluginValues = std::variant<
    CommandConfig,
    ReactionWheelConfig,
    EngineConfig,
    ResourceConfig,
    SpriteConfig,
    LightConfig,
    ParticleConfig,
    DecouplerConfig>;

struct PartPluginConfig {
  std::string name;
  bool enabled{true};
  PluginValues values;
  // Definition-local ID or persistent instance ID. An empty ID defaults to the
  // type name for configurations constructed directly in code. YAML requires it.
  std::string id;
};

// every reference one plugin config holds to another plugin on the same part,
// declared in one place beside the config types. instantiation remapping,
// installation validation, and unique-claim checks all consume this
// declaration, so a new reference field is handled by all three once it is
// declared here. an empty id means unbound
enum class PluginReferenceKind { particle_emitter, nozzle_sprite, flicker_light };

struct PluginReference {
  std::string *id;
  PluginReferenceKind kind;
};

inline std::vector<PluginReference> plugin_references(PluginValues &values) {
  std::vector<PluginReference> references;
  if (auto *engine = std::get_if<EngineConfig>(&values)) {
    for (auto &id : engine->particle_emitters)
      references.push_back({&id, PluginReferenceKind::particle_emitter});
    if (engine->gimbal)
      references.push_back(
          {&engine->gimbal->nozzle_sprite_id, PluginReferenceKind::nozzle_sprite}
      );
    references.push_back({&engine->flicker_light_id, PluginReferenceKind::flicker_light});
  }
  return references;
}

} // namespace flop::craft::plugin
