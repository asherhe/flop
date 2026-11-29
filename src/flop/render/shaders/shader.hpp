#pragma once

#include <string_view>

namespace flop::render::shaders {

struct Shader {
  std::string_view id, stage, format, entrypoint;
  const unsigned char *code;
  std::size_t size;
  unsigned samplers, storage_textures, storage_buffers, uniform_buffers;
  std::string_view reflection_json;
};

} // namespace flop::render::shaders
