#include "flop/render/material/registry.hpp"

#include <algorithm>
#include <cstddef>
#include <set>
#include <span>
#include <stdexcept>
#include <utility>

#include "flop/config/decode/material.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"

namespace flop::render::material {
namespace {

using shader::ShaderFormat;
using shader::Stage;
using shader::TextureSource;

struct UniformLayout {
  std::string name;
  Stage stage;
  unsigned slot, size;
  std::span<const shader::ReflectedUniformMember> fields;
};

struct TextureLayout {
  std::string name;
  Stage stage;
  unsigned slot;
  TextureSource source;
};

struct Layout {
  std::vector<UniformLayout> buffers;
  std::vector<TextureLayout> textures;
};

TextureSource texture_source(std::string_view name) {
  if (name == "local_light") return TextureSource::local_light;
  if (name == "lighting") return TextureSource::lighting;
  return TextureSource::material;
}

Layout read_layout(const Shader &shader, ShaderFormat format) {
  Layout layout;
  for (const auto stage : {Stage::vertex, Stage::fragment}) {
    const auto &code = shader.stage(stage, format);
    if (code.storage_textures || code.storage_buffers)
      throw std::runtime_error("Material shaders require sampled textures or uniform buffers");
    for (const auto &buffer : code.reflection.uniform_buffers)
      layout.buffers.push_back(
          {std::string(buffer.name), stage, buffer.slot, buffer.size, buffer.members}
      );
    std::set<unsigned> texture_slots;
    for (const auto &texture : code.reflection.textures) {
      if (texture.slot >= code.samplers || !texture_slots.insert(texture.slot).second)
        throw std::runtime_error("Invalid texture slot for " + std::string(texture.name));
      const auto source = texture_source(texture.name);
      if (source != TextureSource::material && stage != Stage::fragment)
        throw std::runtime_error("Scene lighting requires a fragment texture");
      layout.textures.push_back({std::string(texture.name), stage, texture.slot, source});
    }
    if (texture_slots.size() != code.samplers)
      throw std::runtime_error("Shader texture count does not match reflection");
  }
  return layout;
}

void validate_names(const config::MaterialResourcesConfig &resources, const Layout &layout) {
  for (const auto &[name, fields] : resources.cbuffers) {
    if (std::ranges::find(layout.buffers, name, &UniformLayout::name) == layout.buffers.end())
      throw std::runtime_error("Unknown uniform buffer " + name);
    for (const auto &[field, value] : fields) {
      const shader::ReflectedUniformMember *first = nullptr;
      for (const auto &buffer : layout.buffers) {
        if (buffer.name != name) continue;
        const auto member =
            std::ranges::find(buffer.fields, field, &shader::ReflectedUniformMember::name);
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
    const bool scene_lighting = texture_source(name) != TextureSource::material;
    if (!scene_lighting &&
        std::ranges::find(layout.textures, name, &TextureLayout::name) != layout.textures.end())
      continue;
    const auto message =
        scene_lighting ? "Cannot author scene lighting texture " + name : "Unknown texture " + name;
    if (const auto *file = std::get_if<config::AssetReference>(&texture.source))
      throw config::ConfigError(file->source_address, file->key_path, file->mark, message);
    throw std::runtime_error(message);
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
  struct Pass {
    const Shader &shader;
    std::shared_ptr<const Layout> layout;
  };
  std::map<std::string, Pass, std::less<>> passes;
  Layout inputs;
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
      auto entry = std::make_unique<Definition>(Definition{path, std::move(definition), {}, {}});
      for (const auto &[pass, shader_id] : entry->config.shaders) {
        if (!shaders.contains(shader_id))
          throw std::runtime_error("Unknown shader " + shader_id + " for pass " + pass);
        const auto &shader = shaders.find(shader_id);
        auto &layout = layouts[&shader];
        if (!layout) layout = std::make_shared<Layout>(read_layout(shader, format));
        entry->passes.emplace(pass, Definition::Pass{shader, layout});
        entry->inputs.buffers.insert(
            entry->inputs.buffers.end(), layout->buffers.begin(), layout->buffers.end()
        );
        entry->inputs.textures.insert(
            entry->inputs.textures.end(), layout->textures.begin(), layout->textures.end()
        );
      }
      validate_names(entry->config.settings.resources, entry->inputs);
      for (const auto &input : entry->inputs.textures)
        if (input.source != TextureSource::material && !entry->passes.contains("normal"))
          throw std::runtime_error("Scene lighting requires a normal shader");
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
  Material material{instance.settings.blend.value_or(*definition.config.settings.blend), {}};
  try {
    if (draw_kind == DrawKind::particle && definition.passes.contains("normal"))
      throw std::runtime_error("Particle draws cannot use materials with a normal shader");
    validate_names(overrides, definition.inputs);
    std::map<std::string_view, SDL_GPUTexture *> resolved;
    for (const auto &[pass, program] : definition.passes) {
      ShaderResources resources;
      for (const auto &entry : program.layout->buffers) {
        shader::ShaderCBuffer buffer{
            entry.stage, entry.slot, std::vector<std::byte>(entry.size), {}
        };
        for (const auto &field : entry.fields) {
          const std::string name(field.name);
          const auto *value = find_field(overrides, entry.name, name);
          if (!value) value = find_field(defaults, entry.name, name);
          prepare_uniform_field(buffer, entry.name, field, draw_kind, value);
        }
        resources.cbuffers.push_back(std::move(buffer));
      }
      for (const auto &entry : program.layout->textures) {
        SDL_GPUTexture *texture = nullptr;
        if (entry.source == TextureSource::material) {
          auto [binding, inserted] = resolved.try_emplace(entry.name);
          if (inserted) {
            const auto authored = overrides.textures.find(entry.name);
            const auto fallback = defaults.textures.find(entry.name);
            if (authored != overrides.textures.end())
              binding->second = load_texture(textures, authored->second);
            else if (fallback != defaults.textures.end())
              binding->second = load_texture(textures, fallback->second);
            else throw std::runtime_error("Missing texture " + entry.name + " for pass " + pass);
          }
          texture = binding->second;
        } else if (pass == "normal") {
          throw std::runtime_error("The normal pass cannot sample scene lighting");
        }
        resources.textures.push_back({entry.stage, entry.slot, entry.source, texture, sampler});
      }
      material.passes.emplace(pass, MaterialPass{program.shader, std::move(resources)});
    }
  } catch (const config::ConfigError &) {
    throw;
  } catch (const std::exception &error) {
    throw std::runtime_error(
        definition.path.address() + " [" + instance.material_id + "]: " + error.what()
    );
  }
  return material;
}

} // namespace flop::render::material
