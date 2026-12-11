#pragma once

#include "flop/config/load.hpp"
#include "flop/utils/color.hpp"

namespace flop::config {

// authored hex colors decode to normalized sRGB and linear alpha
template <> struct ConfigDecoder<Color> {
  [[nodiscard]] static Color decode(const ConfigView &field) {
    const auto color = parse_hex_color(field.nonempty_string());
    if (!color) field.fail(field.mark(), "Expected color in #rrggbb or #rrggbbaa format");
    return *color;
  }
};

} // namespace flop::config
