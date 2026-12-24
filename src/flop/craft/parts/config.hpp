#pragma once

#include <string>
#include <vector>

#include "flop/craft/plugins/config.hpp"
#include "flop/math/vec2.hpp"
#include "flop/physics/part_colliders.hpp"

namespace flop::craft {

struct AttachmentNodeConfig {
  std::string name;
  Vec2d position_meters;
};

struct AeroConfig {
  Vec2d axis{0, 1};
  double axial_front_m2{};
  double axial_rear_m2{};
  double transverse_m2{};
  Vec2d application_point_meters;
  double angular_damping_m5_per_s{};
  bool operator==(const AeroConfig &) const = default;
};

struct PartTypeConfig {
  std::string type_id;
  std::string name;
  double mass_kg;
  bool crossfeed;
  std::vector<AttachmentNodeConfig> attachment_nodes;
  std::vector<plugin::PartPluginConfig> plugins;
  physics::PartColliders colliders{};
  AeroConfig aero{};
};

struct PartAttachmentConfig {
  std::string node_name;
  std::string attach_part_id;
  std::string attach_node_name;
};

// one installed part. the authored Unity transform is flattened at decode.
struct PartConfig {
  std::string type_id;
  std::string id;
  std::string name;
  Vec2d position_meters;
  double angle_rad;
  std::vector<PartAttachmentConfig> attachments;
  std::vector<plugin::PartPluginConfig> plugins;
};

} // namespace flop::craft
