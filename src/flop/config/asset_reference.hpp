#pragma once

#include <string>
#include <yaml-cpp/mark.h>

#include "flop/config/asset_path.hpp"

namespace flop::config {

struct AssetReference {
  AssetPath path;
  std::string source_address;
  std::string key_path;
  YAML::Mark mark;
  [[nodiscard]] std::filesystem::path resolve(const AssetResolver &resolver) const;
};

} // namespace flop::config
