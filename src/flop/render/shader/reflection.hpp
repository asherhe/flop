#pragma once

#include <cstdint>
#include <span>
#include <string_view>

namespace flop::render::shader {

enum class ScalarType : std::uint8_t { float32, int32, uint32 };

struct ReflectedTexture {
  std::string_view name;
  unsigned slot;
};

struct ReflectedUniformMember {
  std::string_view name;
  ScalarType type;
  unsigned components, offset, size;
};

struct ReflectedUniformBuffer {
  std::string_view name;
  unsigned slot, size;
  std::span<const ReflectedUniformMember> members;
};

struct StageReflection {
  std::span<const ReflectedTexture> textures;
  std::span<const ReflectedUniformBuffer> uniform_buffers;
};

} // namespace flop::render::shader
