#pragma once

#include <array>
#include <map>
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

struct EngineConfig {
  double isp_sec{};
  double thrust_newtons{};
  Vec2d thrust_direction{};
  std::map<std::string, double> propellant_ratio;
  double flicker_speed{};
  double flicker_min{1.0};
  double flicker_max{1.0};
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

struct SpriteConfig {
  config::MaterialOverrideConfig material;
  Vec2d size_meters{};
  // normalized sprite pivot, from lower-left corner
  Vec2d pivot{0.5, 0.5};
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

} // namespace flop::craft::plugin
