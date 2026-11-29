#include "flop/render/shaders/registry.hpp"

namespace flop::render::shaders {

ShaderRegistry::ShaderRegistry(std::span<Entry> entries) {
  for (const Entry &entry : entries) {
    ShaderKey key{entry.id, entry.stage, entry.format};
    shaders_[key] = {
        entry.id,
        entry.stage,
        entry.format,
        entry.entrypoint,
        entry.code,
        entry.size,
        entry.samplers,
        entry.storage_textures,
        entry.storage_buffers,
        entry.uniform_buffers,
        entry.reflection_json,
    };
  }
}

bool ShaderRegistry::contains(ShaderKey key) const {
  return shaders_.contains(key);
}

const Shader &ShaderRegistry::find(ShaderKey key) const {
  return shaders_.at(key);
}

} // namespace flop::render::shaders
