#include "flop/render/material/registry.hpp"

#include <stdexcept>
#include <utility>

#include "flop/config/decode/material.hpp"
#include "flop/render/shader/registry.hpp"

namespace flop::render::material {

struct MaterialRegistry::Definition {
  config::AssetPath path;
  config::MaterialConfig config;
  const shader::Shader &shader;
};

MaterialRegistry::MaterialRegistry(
    const config::AssetResolver &resolver,
    const shader::ShaderRegistry &shaders,
    shader::ShaderFormat format
) {
  constexpr std::string_view directory = "assets/materials";
  for (const auto &path : resolver.list_yaml(config::AssetPath(directory))) {
    auto name = path.address().substr(directory.size() + 1);
    name.resize(name.rfind('.'));
    const std::string id = "material:" + name;
    auto definition = config::load_config<config::MaterialConfig>(resolver, path);
    try {
      if (!shaders.contains(definition.shader_id))
        throw std::runtime_error("Unknown shader " + definition.shader_id);
      const auto &program = shaders.find(definition.shader_id);
      program.stage(shader::Stage::vertex, format);
      program.stage(shader::Stage::fragment, format);
      auto entry = std::make_unique<Definition>(Definition{path, std::move(definition), program});
      if (!definitions_.emplace(id, std::move(entry)).second)
        throw std::runtime_error("Duplicate material ID " + id);
    } catch (const std::exception &error) {
      throw std::runtime_error(path.address() + " [" + id + "]: " + error.what());
    }
  }
}

MaterialRegistry::~MaterialRegistry() = default;

bool MaterialRegistry::contains(std::string_view id) const {
  return definitions_.contains(id);
}

const config::MaterialConfig &MaterialRegistry::find(std::string_view id) const {
  const auto it = definitions_.find(id);
  if (it == definitions_.end()) throw std::runtime_error("Unknown material " + std::string(id));
  return it->second->config;
}

} // namespace flop::render::material
