#pragma once

#include <charconv>
#include <cstddef>

#include "flop/config/load.hpp"
#include "flop/utils/color.hpp"

namespace flop::config {

// Authored hex colors decode to normalized sRGB and linear alpha.
template <> struct ConfigDecoder<Color> {
  [[nodiscard]] static Color decode(const ConfigView &field) {
    const auto value = field.nonempty_string();
    constexpr auto expected_color = "Expected color in #rrggbb or #rrggbbaa format";
    if ((value.size() != 7 && value.size() != 9) || value.front() != '#')
      field.fail(field.mark(), expected_color);
    float channels[4]{0.0f, 0.0f, 0.0f, 1.0f};
    const auto channel_count = (value.size() - 1) / 2;
    for (std::size_t i = 0; i < channel_count; ++i) {
      unsigned channel = 0;
      const char *begin = value.data() + 1 + 2 * i;
      const auto parsed = std::from_chars(begin, begin + 2, channel, 16);
      if (parsed.ec != std::errc{} || parsed.ptr != begin + 2)
        field.fail(field.mark(), expected_color);
      channels[i] = static_cast<float>(channel) / 255.0f;
    }
    return {channels[0], channels[1], channels[2], channels[3]};
  }
};

} // namespace flop::config
