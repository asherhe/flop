#include "flop/render/material/registry.hpp"

#include <algorithm>
#include <cstddef>
#include <set>
#include <stdexcept>
#include <utility>

#include "flop/config/decode/material.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"

namespace flop::render::material {
namespace {

using shader::ShaderFormat;
using shader::Stage;

struct UniformLayout {
  std::string name;
  Stage stage;
  unsigned slot, size;
  std::vector<UniformField> fields;
};

struct TextureLayout {
  std::string name;
  Stage stage;
  unsigned slot;
};

struct Layout {
  std::vector<UniformLayout> buffers;
  std::vector<TextureLayout> textures;
};

Layout read_layout(const Shader &shader, ShaderFormat format) {
  Layout layout;
  for (const auto stage : {Stage::vertex, Stage::fragment}) {
    const auto &code = shader.stage(stage, format);
    if (code.storage_textures || code.storage_buffers)
      throw std::runtime_error("Material shaders require sampled textures or uniform buffers");
    std::set<unsigned> uniform_slots, texture_slots;
    for (const auto &buffer : code.reflection.uniform_buffers) {
      if (buffer.slot >= code.uniform_buffers || !uniform_slots.insert(buffer.slot).second ||
          buffer.size == 0)
        throw std::runtime_error("Invalid uniform buffer layout for " + std::string(buffer.name));
      UniformLayout uniforms{std::string(buffer.name), stage, buffer.slot, buffer.size, {}};
      uniforms.fields.reserve(buffer.members.size());
      for (const auto &member : buffer.members)
        uniforms.fields.push_back(read_uniform_field(member, uniforms.name, buffer.size));
      layout.buffers.push_back(std::move(uniforms));
    }
    for (const auto &texture : code.reflection.textures) {
      if (texture.slot >= code.samplers || !texture_slots.insert(texture.slot).second)
        throw std::runtime_error("Invalid texture slot for " + std::string(texture.name));
      layout.textures.push_back({std::string(texture.name), stage, texture.slot});
    }
    if (uniform_slots.size() != code.uniform_buffers || texture_slots.size() != code.samplers)
      throw std::runtime_error("Shader resource counts do not match reflection");
  }
  return layout;
}

void validate_names(const config::MaterialResourcesConfig &resources, const Layout &layout) {
  for (const auto &[name, fields] : resources.cbuffers) {
    if (std::ranges::find(layout.buffers, name, &UniformLayout::name) == layout.buffers.end())
      throw std::runtime_error("Unknown uniform buffer " + name);
    for (const auto &[field, value] : fields) {
      const UniformField *first = nullptr;
      for (const auto &buffer : layout.buffers) {
        if (buffer.name != name) continue;
        const auto member = std::ranges::find(buffer.fields, field, &UniformField::name);
        if (member == buffer.fields.end()) continue;
        if (first && (first->type != member->type || first->components != member->components))
          throw config::ConfigError(
              value.source_address,
              value.key_path,
              value.mark,
              "Uniform field has incompatible types across shader stages"
          );
        first = &*member;
      }
      if (!first)
        throw config::ConfigError(
            value.source_address, value.key_path, value.mark, "Unknown uniform field"
        );
    }
  }
  for (const auto &[name, texture] : resources.textures) {
    if (std::ranges::find(layout.textures, name, &TextureLayout::name) != layout.textures.end())
      continue;
    if (const auto *file = std::get_if<config::AssetReference>(&texture.source))
      throw config::ConfigError(
          file->source_address, file->key_path, file->mark, "Unknown texture " + name
      );
    throw std::runtime_error("Unknown texture " + name);
  }
}

const config::MaterialUniformConfig *find_field(
    const config::MaterialResourcesConfig &resources,
    const std::string &buffer,
    const std::string &field
) {
  const auto fields = resources.cbuffers.find(buffer);
  if (fields == resources.cbuffers.end()) return nullptr;
  const auto value = fields->second.find(field);
  return value == fields->second.end() ? nullptr : &value->second;
}

SDL_GPUTexture *load_texture(TextureCache &textures, const config::MaterialTextureConfig &config) {
  if (const auto *file = std::get_if<config::AssetReference>(&config.source)) {
    try {
      return textures.get(file->path.address(), config.color_space);
    } catch (const std::exception &error) {
      throw config::ConfigError(file->source_address, file->key_path, file->mark, error.what());
    }
  }
  return textures.get_solid(std::get<Color>(config.source), config.color_space);
}

} // namespace

struct MaterialRegistry::Definition {
  config::AssetPath path;
  config::MaterialConfig config;
  const Shader &shader;
  std::shared_ptr<const Layout> layout;
};

MaterialRegistry::MaterialRegistry(
    const config::AssetResolver &resolver,
    const shader::ShaderRegistry &shaders,
    ShaderFormat format
) {
  constexpr std::string_view directory = "assets/materials";
  std::map<const Shader *, std::shared_ptr<const Layout>> layouts;
  for (const auto &path : resolver.list_yaml(config::AssetPath(directory))) {
    auto name = path.address().substr(directory.size() + 1);
    name.resize(name.rfind('.'));
    const std::string id = "material:" + name;
    auto definition = config::load_config<config::MaterialConfig>(resolver, path);
    try {
      if (!shaders.contains(definition.shader_id))
        throw std::runtime_error("Unknown shader " + definition.shader_id);
      const auto &shader = shaders.find(definition.shader_id);
      auto &layout = layouts[&shader];
      if (!layout) layout = std::make_shared<Layout>(read_layout(shader, format));
      validate_names(definition.settings.resources, *layout);
      auto entry =
          std::make_unique<Definition>(Definition{path, std::move(definition), shader, layout});
      if (!definitions_.emplace(id, std::move(entry)).second)
        throw std::runtime_error("Duplicate material ID " + id);
    } catch (const config::ConfigError &) {
      throw;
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

Material MaterialRegistry::prepare(
    const config::MaterialOverrideConfig &instance,
    DrawKind draw_kind,
    TextureCache &textures,
    SDL_GPUSampler *sampler
) const {
  const auto it = definitions_.find(instance.material_id);
  if (it == definitions_.end())
    throw std::runtime_error("Unknown material " + instance.material_id);
  const auto &definition = *it->second;
  const auto &overrides = instance.settings.resources;
  const auto &defaults = definition.config.settings.resources;
  const auto &layout = *definition.layout;
  ShaderResources resources;
  try {
    validate_names(overrides, layout);
    for (const auto &entry : layout.buffers) {
      shader::ShaderCBuffer buffer{entry.stage, entry.slot, std::vector<std::byte>(entry.size), {}};
      for (const auto &field : entry.fields) {
        const auto *value = find_field(overrides, entry.name, field.name);
        if (!value) value = find_field(defaults, entry.name, field.name);
        prepare_uniform_field(resources, buffer, entry.name, field, draw_kind, value);
      }
      resources.cbuffers.push_back(std::move(buffer));
    }
    // Select a single source by name before asking the cache to upload anything.
    std::map<std::string_view, SDL_GPUTexture *> resolved;
    for (const auto &entry : layout.textures) {
      const auto authored = overrides.textures.find(entry.name);
      const auto fallback = defaults.textures.find(entry.name);
      auto &texture = resolved[entry.name];
      if (!texture) {
        if (authored != overrides.textures.end())
          texture = load_texture(textures, authored->second);
        else if (fallback != defaults.textures.end())
          texture = load_texture(textures, fallback->second);
        else if (entry.name != "local_light")
          throw std::runtime_error("Missing texture " + entry.name);
      }
      resources.textures.push_back({entry.stage, entry.slot, texture, sampler});
      if (definition.config.shader_id == "shader:craft/lit_sprite") {
        if (entry.name == "albedo") resources.albedo = texture;
        if (entry.name == "normal_map") resources.normal_map = texture;
      }
    }
  } catch (const config::ConfigError &) {
    throw;
  } catch (const std::exception &error) {
    throw std::runtime_error(
        definition.path.address() + " [" + instance.material_id + "]: " + error.what()
    );
  }
  const auto blend = instance.settings.blend.value_or(*definition.config.settings.blend);
  return Material(instance.material_id, definition.shader, blend, std::move(resources));
}

} // namespace flop::render::material
