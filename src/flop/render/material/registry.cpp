#include "flop/render/material/registry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "flop/config/decode/material.hpp"
#include "flop/render/shader/registry.hpp"
#include "flop/render/texture_cache.hpp"

namespace flop::render::material {
namespace {

using shader::ShaderFormat;
using shader::Stage;
using shader::UniformInput;

struct Field {
  std::string name, type;
  unsigned components, offset;
};

struct UniformLayout {
  std::string name;
  Stage stage;
  unsigned slot, size;
  std::vector<Field> fields;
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
    if (code.reflection_json.empty()) throw std::runtime_error("Missing shader reflection");
    if (code.storage_textures || code.storage_buffers)
      throw std::runtime_error("Material shaders require sampled textures or uniform buffers");
    const auto reflection = YAML::Load(std::string(code.reflection_json));
    const auto buffers = reflection["uniform_buffers"];
    std::set<unsigned> uniform_slots, texture_slots;
    for (const auto &buffer : buffers) {
      auto name = buffer["name"].as<std::string>();
      unsigned slot = code.uniform_buffers;
      if (format == ShaderFormat::dxil) {
        for (const auto &resource : reflection["resources"]) {
          if (resource["type"].as<std::string>() == "uniform_buffer" &&
              resource["name"].as<std::string>() == name) {
            slot = resource["binding"].as<unsigned>();
            break;
          }
        }
      } else {
        slot = buffer["binding"].as<unsigned>();
        if (name.starts_with("type.")) name.erase(0, 5);
      }
      UniformLayout uniforms{name, stage, slot, buffer["size"].as<unsigned>(), {}};
      if (uniforms.slot >= code.uniform_buffers || !uniform_slots.insert(uniforms.slot).second ||
          uniforms.size == 0)
        throw std::runtime_error("Invalid uniform buffer layout for " + name);
      for (const auto &member : buffer["members"]) {
        Field field{
            member["name"].as<std::string>(),
            member["type"].as<std::string>(),
            member["components"].as<unsigned>(),
            member["offset"].as<unsigned>()
        };
        if (field.components < 1 || field.components > 4 || field.offset > uniforms.size ||
            field.components * sizeof(float) > uniforms.size - field.offset ||
            (field.type != "float" && field.type != "int" && field.type != "uint")) {
          throw std::runtime_error("Unsupported uniform layout for " + name + "." + field.name);
        }
        uniforms.fields.push_back(std::move(field));
      }
      layout.buffers.push_back(std::move(uniforms));
    }
    const auto textures = reflection[format == ShaderFormat::dxil ? "resources" : "textures"];
    for (const auto &texture : textures) {
      if (format == ShaderFormat::dxil && texture["type"].as<std::string>() != "texture") continue;
      auto name = texture["name"].as<std::string>();
      const auto slot = texture["binding"].as<unsigned>();
      if (slot >= code.samplers || !texture_slots.insert(slot).second)
        throw std::runtime_error("Invalid texture slot for " + name);
      layout.textures.push_back({std::move(name), stage, slot});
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
      const Field *first = nullptr;
      for (const auto &buffer : layout.buffers) {
        if (buffer.name != name) continue;
        const auto member = std::ranges::find(buffer.fields, field, &Field::name);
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

std::optional<UniformInput> automatic_input(std::string_view buffer, std::string_view field) {
  if (buffer == "SpriteGeometry") {
    if (field == "origin_viewport") return UniformInput::origin_viewport;
    if (field == "xy_axis") return UniformInput::xy_axis;
  }
  if (buffer == "SpriteLighting") {
    if (field == "sun_direction") return UniformInput::sun_direction;
    if (field == "sun_color") return UniformInput::sun_color;
    if (field == "planet_shine_direction_and_spread")
      return UniformInput::planet_shine_direction_and_spread;
    if (field == "planet_shine_color") return UniformInput::planet_shine_color;
  }
  return std::nullopt;
}

template <class T>
std::array<T, 4> decode_uniform(const config::MaterialUniformConfig &value, unsigned components) {
  const auto fail = [&](std::string_view message) {
    throw config::ConfigError(
        value.source_address, value.key_path, value.mark, std::string(message)
    );
  };
  const auto decode = [&](const std::string &text) {
    if constexpr (std::is_unsigned_v<T>) {
      if (text.starts_with('-')) fail("Expected a nonnegative integer");
    }
    try {
      const auto result = YAML::Node(text).as<T>();
      if constexpr (std::is_floating_point_v<T>) {
        if (!std::isfinite(result)) fail("Expected a finite uniform value");
      }
      return result;
    } catch (const YAML::Exception &) {
      fail("Invalid value for the reflected uniform type");
      throw;
    }
  };
  std::array<T, 4> result{};
  if (const auto *scalar = std::get_if<std::string>(&value.value)) {
    if (components != 1) fail("Expected a vector for the reflected uniform type");
    result[0] = decode(*scalar);
  } else {
    const auto &vector = std::get<std::vector<std::string>>(value.value);
    if (vector.size() != components) fail("Unexpected uniform vector length");
    std::ranges::transform(vector, result.begin(), decode);
  }
  return result;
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

void write_field(
    shader::ShaderResources &resources,
    shader::ShaderCBuffer &buffer,
    const Field &field,
    std::optional<UniformInput> automatic,
    const config::MaterialUniformConfig *value
) {
  if (automatic && (field.type != "float" || field.components != 4))
    throw std::runtime_error("Automatic uniform " + field.name + " must be a float4");
  if (!value) {
    if (!automatic) throw std::runtime_error("Missing uniform value for " + field.name);
    buffer.writes.push_back({field.offset, *automatic});
    return;
  }
  const auto copy = [&](const auto &components) {
    std::memcpy(
        buffer.bytes.data() + field.offset,
        components.data(),
        sizeof(components.front()) * field.components
    );
  };
  if (field.type == "float") {
    const auto components = decode_uniform<float>(*value, field.components);
    copy(components);
    if (automatic == UniformInput::origin_viewport) resources.origin_viewport_override = components;
    if (automatic == UniformInput::xy_axis) resources.xy_axis_override = components;
  } else if (field.type == "int") {
    copy(decode_uniform<std::int32_t>(*value, field.components));
  } else {
    copy(decode_uniform<std::uint32_t>(*value, field.components));
  }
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
    const config::MaterialOverrideConfig &instance, TextureCache &textures, SDL_GPUSampler *sampler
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
        write_field(resources, buffer, field, automatic_input(entry.name, field.name), value);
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
