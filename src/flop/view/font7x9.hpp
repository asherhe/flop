#pragma once

#include <algorithm>
#include <string_view>
#include <vector>

#include "flop/math/vec2.hpp"

namespace flop::view::font7x9 {

// Match Unity's font7x9.asset. The 7x12 cells include transparent space around the ink.
inline constexpr int atlas_width = 176, atlas_height = 84;
inline constexpr int glyph_width = 7, glyph_height = 12;
inline constexpr int advance = 8, line_height = 14;
inline constexpr int symbols_atlas_size = 128, symbol_width = 16;

// Private-use UTF-8 tokens for the shipped symbols atlas.
inline constexpr std::string_view meters_per_second = "\xee\x80\x80"; // U+E000
inline constexpr std::string_view delta_v = "\xee\x80\x81";           // U+E001

struct Glyph {
  Vec2d position;
  int atlas_x, atlas_y;
  bool from_symbols{};
};

struct Layout {
  std::vector<Glyph> glyphs;
  Vec2d extent{};
};

[[nodiscard]] inline Layout layout(std::string_view text) {
  Layout result;
  if (text.empty()) return result;

  Vec2d pen{};
  for (std::size_t i = 0; i < text.size(); ++i) {
    const auto byte = static_cast<unsigned char>(text[i]);
    if (byte == '\r') continue;
    if (byte == '\n') {
      pen.x = 0;
      pen.y += line_height;
      continue;
    }
    int glyph_advance = advance;
    const auto token = text.substr(i, meters_per_second.size());
    if (token == meters_per_second || token == delta_v) {
      // Unity's 16x12 symbol cells start 50 pixels above the bottom of the atlas.
      constexpr int symbol_y = symbols_atlas_size - 50 - glyph_height;
      result.glyphs.push_back({pen, token == meters_per_second ? symbol_width : 0, symbol_y, true});
      i += token.size() - 1;
      glyph_advance = symbol_width;
    } else if (byte != ' ') {
      // The atlas covers ASCII space through '}'. Consume the continuation bytes of each
      // unsupported UTF-8 character so the run emits one fallback glyph for it.
      if (byte >= 0xc2 && byte <= 0xf4) {
        int continuation = byte < 0xe0 ? 1 : byte < 0xf0 ? 2 : 3;
        while (continuation-- > 0 && i + 1 < text.size() &&
               (static_cast<unsigned char>(text[i + 1]) & 0xc0) == 0x80)
          ++i;
      }
      const int index = (byte >= '!' && byte <= '}' ? byte : '?') - ' ';
      result.glyphs.push_back({pen, 2 + (index % 16) * 11, 1 + (index / 16) * line_height});
    }
    pen.x += glyph_advance;
    result.extent.x = std::max(result.extent.x, pen.x);
  }
  result.extent.y = pen.y + line_height;
  return result;
}

} // namespace flop::view::font7x9
