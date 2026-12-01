#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "flop/render/shader/resource.hpp"

struct SDL_GPUCommandBuffer;
struct SDL_GPURenderPass;

namespace flop::render::shader {

struct TextureSlot {
  Stage stage;
  unsigned slot;
};

struct UniformBufferLayout {
  const ShaderStage &stage;
  const ReflectedUniformBuffer &buffer;
};

TextureSlot find_texture_slot(const Shader &shader, ShaderFormat format, std::string_view name);
UniformBufferLayout find_uniform_buffer(
    const Shader &shader, ShaderFormat format, std::string_view name
);

const ReflectedUniformMember &require_uniform_member(
    const UniformBufferLayout &layout, std::string_view name, ScalarType type, unsigned components
);

template <class Inputs> struct UniformSource {
  ScalarType type;
  unsigned components;
  UniformReader<Inputs> read;
};

namespace detail {
template <class T> std::span<const T, 1> uniform_elements(const T &value) {
  return std::span<const T, 1>{&value, 1};
}

template <class T, std::size_t N>
std::span<const T, N> uniform_elements(const std::array<T, N> &value) {
  return std::span{value};
}

template <class T> constexpr ScalarType uniform_scalar_type() {
  if constexpr (std::is_same_v<T, float>) {
    return ScalarType::float32;
  } else if constexpr (std::is_same_v<T, std::int32_t>) {
    return ScalarType::int32;
  } else {
    static_assert(std::is_same_v<T, std::uint32_t>, "Unsupported uniform scalar type");
    return ScalarType::uint32;
  }
}
} // namespace detail

template <class Inputs, auto Read> UniformSource<Inputs> uniform_source() {
  using Value = std::invoke_result_t<decltype(Read), const Inputs &>;
  using Elements = decltype(detail::uniform_elements(std::declval<Value>()));
  using Scalar = typename Elements::value_type;
  static_assert(std::is_lvalue_reference_v<Value>);
  static_assert(Elements::extent >= 1 && Elements::extent <= 4);
  static_assert(sizeof(Scalar) == sizeof(std::uint32_t));
  return {
      detail::uniform_scalar_type<Scalar>(),
      Elements::extent,
      [](const Inputs &inputs) -> const void * {
        return detail::uniform_elements(std::invoke(Read, inputs)).data();
      }
  };
}

template <class Inputs>
UniformBuffer<Inputs> prepare_uniform_buffer(
    const Shader &shader,
    ShaderFormat format,
    std::string_view name,
    std::initializer_list<std::pair<std::string_view, UniformSource<Inputs>>> fields
) {
  const auto layout = find_uniform_buffer(shader, format, name);
  UniformBuffer<Inputs> buffer{
      layout.stage.stage, layout.buffer.slot, std::vector<std::byte>(layout.buffer.size), {}
  };
  buffer.writes.reserve(fields.size());
  for (const auto &[field, source] : fields) {
    const auto &member = require_uniform_member(layout, field, source.type, source.components);
    buffer.writes.push_back({member.offset, member.size, source.read});
  }
  return buffer;
}

void push_uniform_data(
    SDL_GPUCommandBuffer *commands, Stage stage, unsigned slot, std::span<const std::byte> bytes
);

// route runtime uniforms through shared reflected buffers, using typed inputs or material
// UniformProviders
template <class Inputs>
void push_uniforms(
    SDL_GPUCommandBuffer *commands,
    const UniformBuffer<Inputs> &buffer,
    const Inputs &inputs,
    std::vector<std::byte> &scratch
) {
  std::span<const std::byte> bytes = buffer.bytes;
  if (!buffer.writes.empty()) {
    scratch.assign(buffer.bytes.begin(), buffer.bytes.end());
    for (const auto &write : buffer.writes)
      std::memcpy(scratch.data() + write.offset, write.read(inputs), write.size);
    bytes = scratch;
  }
  push_uniform_data(commands, buffer.stage, buffer.slot, bytes);
}

void bind_texture(
    SDL_GPURenderPass *pass, TextureSlot slot, SDL_GPUTexture *texture, SDL_GPUSampler *sampler
);

} // namespace flop::render::shader
