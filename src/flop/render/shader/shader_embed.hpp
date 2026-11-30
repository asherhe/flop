#pragma once

#include <span>
#include <string_view>

#include "flop/render/shader/reflection.hpp"

namespace flop::render::shader {

struct Entry {
  std::string_view id, stage, format, entrypoint;
  const unsigned char *code;
  std::size_t size;
  unsigned samplers, storage_textures, storage_buffers, uniform_buffers;
  std::string_view reflection_json;
  StageReflection reflection{};
};

// get manifest of embedded shaders
std::span<const Entry> embedded_manifest() noexcept;

} // namespace flop::render::shader
