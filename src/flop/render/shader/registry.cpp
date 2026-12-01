#include "flop/render/shader/registry.hpp"

#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace flop::render::shader {
namespace {

void validate_uniforms(const Entry &entry) {
  const std::string context = std::string(entry.id) + " " + std::string(entry.stage) + ": ";
  const auto buffers = entry.reflection.uniform_buffers;
  if (buffers.size() != entry.uniform_buffers)
    throw std::runtime_error(context + "Uniform buffer count does not match reflection");

  constexpr unsigned scalar_size = sizeof(std::uint32_t);
  std::set<unsigned> slots;
  for (const auto &buffer : buffers) {
    if (buffer.slot >= entry.uniform_buffers || !slots.insert(buffer.slot).second ||
        buffer.size == 0)
      throw std::runtime_error(
          context + "Invalid uniform buffer layout for " + std::string(buffer.name)
      );
    for (const auto &member : buffer.members) {
      if (member.components < 1 || member.components > 4 || member.offset > buffer.size ||
          member.size > buffer.size - member.offset ||
          member.size < member.components * scalar_size ||
          (member.type != ScalarType::float32 && member.type != ScalarType::int32 &&
           member.type != ScalarType::uint32))
        throw std::runtime_error(
            context + "Unsupported uniform layout for " + std::string(buffer.name) + "." +
            std::string(member.name)
        );
    }
  }
}

} // namespace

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

    validate_uniforms(entry);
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
