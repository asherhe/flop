#pragma once

#include "flop/config/load.hpp"
#include "flop/config/material_config.hpp"

namespace flop::config {

template <> struct ConfigDecoder<MaterialConfig> {
  [[nodiscard]] static MaterialConfig decode(const ConfigView &document);
};

template <> struct ConfigDecoder<MaterialOverrideConfig> {
  [[nodiscard]] static MaterialOverrideConfig decode(const ConfigView &value);
};

void apply_material_override(MaterialOverrideConfig &config, const ConfigView &value);

} // namespace flop::config
