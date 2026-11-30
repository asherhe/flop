#include "flop/render/shader/registry.hpp"

#include <stdexcept>
#include <utility>

namespace flop::render::shader {

ShaderRegistry::ShaderRegistry(std::span<const Entry> entries) {
  std::map<std::string_view, Shader::Stages> grouped;
  for (const Entry &entry : entries) {
    Stage stage;
    if (entry.stage == "vertex") stage = Stage::vertex;
    else if (entry.stage == "fragment") stage = Stage::fragment;
    else throw std::invalid_argument("unknown shader stage");

    ShaderFormat format;
    if (entry.format == "spirv") format = ShaderFormat::spirv;
    else if (entry.format == "dxil") format = ShaderFormat::dxil;
    else throw std::invalid_argument("unknown shader format");

    grouped[entry.id].insert_or_assign(
        {stage, format},
        ShaderStage{
            entry.id,
            entry.entrypoint,
            stage,
            format,
            entry.code,
            entry.size,
            entry.samplers,
            entry.storage_textures,
            entry.storage_buffers,
            entry.uniform_buffers,
            entry.reflection_json,
            entry.reflection,
        }
    );
  }
  for (auto &[id, stages] : grouped)
    shaders_.emplace(id, Shader{std::move(stages)});
}

bool ShaderRegistry::contains(std::string_view id) const {
  return shaders_.contains(id);
}

const Shader &ShaderRegistry::find(std::string_view id) const {
  return shaders_.at(id);
}

} // namespace flop::render::shader
