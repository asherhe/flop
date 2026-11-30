#include "flop/render/shader/binding.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include <SDL3/SDL_gpu.h>

namespace flop::render::shader {
namespace {

template <class Resource>
std::pair<const ShaderStage &, const Resource &> find_resource(
    const Shader &shader,
    ShaderFormat format,
    std::span<const Resource> StageReflection::*resources,
    std::string_view name
) {
  const auto &vertex = shader.stage(Stage::vertex, format);
  const auto &fragment = shader.stage(Stage::fragment, format);
  const ShaderStage *stage = nullptr;
  const Resource *resource = nullptr;
  for (const auto *candidate : {&vertex, &fragment}) {
    for (const auto &entry : candidate->reflection.*resources) {
      if (entry.name != name) continue;
      if (resource)
        throw std::runtime_error(
            std::string(vertex.id) + ": ambiguous shader binding for " + std::string(name)
        );
      stage = candidate;
      resource = &entry;
    }
  }
  if (!resource)
    throw std::runtime_error(
        std::string(vertex.id) + ": missing shader binding for " + std::string(name)
    );
  return {*stage, *resource};
}

} // namespace

TextureSlot find_texture_slot(const Shader &shader, ShaderFormat format, std::string_view name) {
  const auto [stage, texture] = find_resource(shader, format, &StageReflection::textures, name);
  if (texture.slot >= stage.samplers)
    throw std::runtime_error(
        std::string(stage.id) + ": invalid texture slot for " + std::string(name)
    );
  return {stage.stage, texture.slot};
}

UniformBufferLayout find_uniform_buffer(
    const Shader &shader, ShaderFormat format, std::string_view name
) {
  const auto [stage, buffer] =
      find_resource(shader, format, &StageReflection::uniform_buffers, name);
  if (buffer.slot >= stage.uniform_buffers || buffer.size == 0)
    throw std::runtime_error(
        std::string(stage.id) + ": invalid uniform buffer layout for " + std::string(name)
    );
  return {stage, buffer};
}

const ReflectedUniformMember &require_uniform_member(
    const UniformBufferLayout &layout, std::string_view name, ScalarType type, unsigned components
) {
  const auto &buffer = layout.buffer;
  const auto member = std::ranges::find(buffer.members, name, &ReflectedUniformMember::name);
  if (member == buffer.members.end() || member->type != type || member->components != components ||
      member->size != components * sizeof(std::uint32_t) || member->offset > buffer.size ||
      member->size > buffer.size - member->offset)
    throw std::runtime_error(
        std::string(layout.stage.id) + ": missing or incompatible uniform " +
        std::string(buffer.name) + "." + std::string(name)
    );
  return *member;
}

void push_uniform_data(
    SDL_GPUCommandBuffer *commands, Stage stage, unsigned slot, std::span<const std::byte> bytes
) {
  const auto push =
      stage == Stage::vertex ? SDL_PushGPUVertexUniformData : SDL_PushGPUFragmentUniformData;
  push(commands, slot, bytes.data(), static_cast<Uint32>(bytes.size()));
}

void bind_texture(
    SDL_GPURenderPass *pass, TextureSlot slot, SDL_GPUTexture *texture, SDL_GPUSampler *sampler
) {
  const SDL_GPUTextureSamplerBinding binding{texture, sampler};
  const auto bind =
      slot.stage == Stage::vertex ? SDL_BindGPUVertexSamplers : SDL_BindGPUFragmentSamplers;
  bind(pass, slot.slot, &binding, 1);
}

} // namespace flop::render::shader
