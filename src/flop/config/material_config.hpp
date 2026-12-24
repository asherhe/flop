#pragma once

#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "flop/config/asset_reference.hpp"
#include "flop/render/material/blend_state.hpp"
#include "flop/utils/color.hpp"

namespace flop::config {

struct MaterialUniformConfig {
  // Reflection determines the numeric type when the material is resolved.
  std::variant<std::string, std::vector<std::string>> value;
  std::string source_address;
  std::string key_path;
  YAML::Mark mark;
};

struct MaterialTextureConfig {
  std::variant<AssetReference, Color> source;
  ColorSpace color_space;
};

struct MaterialResourcesConfig {
  std::map<std::string, std::map<std::string, MaterialUniformConfig>> cbuffers;
  std::map<std::string, MaterialTextureConfig> textures;
};

struct MaterialSettingsConfig {
  std::optional<render::material::BlendState> blend;
  MaterialResourcesConfig resources;
};

struct MaterialConfig {
  std::map<std::string, std::string, std::less<>> shaders;
  MaterialSettingsConfig settings;
};

struct MaterialOverrideConfig {
  std::string material_id;
  MaterialSettingsConfig settings;
};

} // namespace flop::config
