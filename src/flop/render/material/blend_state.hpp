#pragma once

#include <compare>
#include <cstdint>

namespace flop::render::material {

enum class BlendFactor : std::uint8_t {
  zero,
  one,
  src_color,
  one_minus_src_color,
  dest_color,
  one_minus_dest_color,
  src_alpha,
  one_minus_src_alpha,
  dest_alpha,
  one_minus_dest_alpha,
  src_alpha_saturate,
};

enum class BlendOp : std::uint8_t { add, subtract, reverse_subtract, min, max };

struct BlendChannel {
  BlendFactor src{BlendFactor::one};
  BlendFactor dest{BlendFactor::zero};
  BlendOp op{BlendOp::add};
  auto operator<=>(const BlendChannel &) const = default;
};

struct BlendState {
  BlendChannel color{};
  BlendChannel alpha{};
  bool enabled{true};
  auto operator<=>(const BlendState &) const = default;
};

} // namespace flop::render::material
