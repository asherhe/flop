#include "flop/config/decode/material.hpp"

#include <array>
#include <string_view>
#include <utility>

#include "flop/config/decode/map_reader.hpp"

namespace flop::config {
namespace {

using detail::MapReader;
using detail::ReadMode;
using detail::Required;
using render::material::BlendChannel;
using render::material::BlendFactor;
using render::material::BlendOp;
using render::material::BlendState;

constexpr std::pair<std::string_view, BlendFactor> blend_factors[] = {
    {"zero", BlendFactor::zero},
    {"one", BlendFactor::one},
    {"src_color", BlendFactor::src_color},
    {"one_minus_src_color", BlendFactor::one_minus_src_color},
    {"dest_color", BlendFactor::dest_color},
    {"one_minus_dest_color", BlendFactor::one_minus_dest_color},
    {"src_alpha", BlendFactor::src_alpha},
    {"one_minus_src_alpha", BlendFactor::one_minus_src_alpha},
    {"dest_alpha", BlendFactor::dest_alpha},
    {"one_minus_dest_alpha", BlendFactor::one_minus_dest_alpha},
    {"src_alpha_saturate", BlendFactor::src_alpha_saturate},
};

constexpr std::pair<std::string_view, BlendOp> blend_ops[] = {
    {"add", BlendOp::add},
    {"subtract", BlendOp::subtract},
    {"reverse_subtract", BlendOp::reverse_subtract},
    {"min", BlendOp::min},
    {"max", BlendOp::max},
};

template <class T, std::size_t N>
T decode_enum(
    const ConfigView &value,
    const std::pair<std::string_view, T> (&options)[N],
    std::string_view error
) {
  const auto name = value.nonempty_string();
  for (const auto &[label, option] : options) {
    if (name == label) return option;
  }
  value.fail(value.mark(), error);
}

BlendChannel decode_blend_channel(const ConfigView &value) {
  const auto factor = [](const ConfigView &field) {
    return decode_enum(field, blend_factors, "Unknown blend factor");
  };
  const auto op = [](const ConfigView &field) {
    return decode_enum(field, blend_ops, "Unknown blend operation");
  };
  MapReader reader(value);
  BlendChannel channel;
  reader.assign("src", channel.src, factor, Required::on_create);
  reader.assign("dest", channel.dest, factor, Required::on_create);
  reader.assign("op", channel.op, op, Required::on_create);
  reader.finish();
  return channel;
}

BlendState decode_blend(const ConfigView &value) {
  using enum BlendFactor;
  if (value.type() == YAML::NodeType::Scalar) {
    const auto preset = value.nonempty_string();
    if (preset == "opaque") return {.enabled = false};
    if (preset == "alpha") return {{src_alpha, one_minus_src_alpha}, {one, one_minus_src_alpha}};
    if (preset == "additive") return {{src_alpha, one}, {zero, one}};
    value.fail(value.mark(), "Unknown blend preset");
  }
  MapReader reader(value);
  BlendState blend;
  reader.assign("color", blend.color, decode_blend_channel, Required::on_create);
  reader.assign("alpha", blend.alpha, decode_blend_channel, Required::on_create);
  reader.finish();
  return blend;
}

Color decode_solid_color(const ConfigView &value) {
  std::array<float, 4> components;
  std::size_t index = 0;
  for (const auto &field : value.sequence()) {
    if (index == components.size()) value.fail(value.mark(), "Expected four RGBA components");
    const auto component = field.as<float>();
    if (component < 0.0f || component > 1.0f)
      field.fail(field.mark(), "Color component must be between 0 and 1");
    components[index++] = component;
  }
  if (index != components.size()) value.fail(value.mark(), "Expected four RGBA components");
  return {components[0], components[1], components[2], components[3]};
}

MaterialTextureConfig decode_texture(const ConfigView &value) {
  MapReader reader(value);
  const auto path = reader.read("path");
  const auto solid = reader.read("solid");
  const auto space = reader.read("color_space", Required::on_create);
  reader.finish();
  if (path.has_value() == solid.has_value())
    value.fail(value.mark(), "Expected exactly one of 'path' or 'solid'");
  constexpr std::pair<std::string_view, ColorSpace> spaces[] = {
      {"linear", ColorSpace::linear},
      {"srgb", ColorSpace::srgb},
  };
  const auto color_space = decode_enum(*space, spaces, "Unknown texture color space");
  if (path) return {path->node_reference(), color_space};
  return {decode_solid_color(*solid), color_space};
}

MaterialUniformConfig decode_uniform(const ConfigView &value) {
  MaterialUniformConfig field{{}, value.source_address(), value.key_path(), value.mark()};
  if (value.type() == YAML::NodeType::Scalar) {
    field.value = value.nonempty_string();
    return field;
  }
  std::vector<std::string> components;
  for (const auto &component : value.sequence()) {
    if (components.size() == 4) value.fail(value.mark(), "Expected at most four vector components");
    components.push_back(component.nonempty_string());
  }
  if (components.empty()) value.fail(value.mark(), "Expected at least one vector component");
  field.value = std::move(components);
  return field;
}

MaterialResourcesConfig decode_resources(const ConfigView &value) {
  MapReader reader(value);
  MaterialResourcesConfig resources;
  if (const auto cbuffers = reader.read("cbuffers")) {
    for (const auto &buffer : cbuffers->entries()) {
      auto &fields = resources.cbuffers[buffer.key];
      for (const auto &field : buffer.value.entries())
        fields.emplace(field.key, decode_uniform(field.value));
    }
  }
  if (const auto textures = reader.read("textures")) {
    for (const auto &texture : textures->entries())
      resources.textures.emplace(texture.key, decode_texture(texture.value));
  }
  reader.finish();
  return resources;
}

MaterialSettingsConfig read_material_settings(MapReader &reader, Required blend_required) {
  MaterialSettingsConfig settings;
  reader.assign("blend", settings.blend, decode_blend, blend_required);
  reader.assign("resources", settings.resources, decode_resources);
  return settings;
}

std::string decode_id(const ConfigView &value, std::string_view prefix) {
  auto id = value.nonempty_string();
  if (!id.starts_with(prefix) || id.size() == prefix.size())
    value.fail(value.mark(), "Expected an ID starting with '" + std::string(prefix) + "'");
  return id;
}

MaterialOverrideConfig read_material_override(const ConfigView &value, ReadMode mode) {
  MapReader reader(value, mode);
  MaterialOverrideConfig config;
  reader.assign(
      "id",
      config.material_id,
      [](const ConfigView &field) { return decode_id(field, "material:"); },
      Required::on_create
  );
  config.settings = read_material_settings(reader, Required::no);
  reader.finish();
  return config;
}

} // namespace

MaterialConfig ConfigDecoder<MaterialConfig>::decode(const ConfigView &document) {
  MapReader reader(document);
  MaterialConfig config;
  const auto shader = *reader.read("shader", Required::on_create);
  if (shader.type() == YAML::NodeType::Scalar) {
    config.shaders.emplace("main", decode_id(shader, "shader:"));
  } else {
    for (const auto &entry : shader.entries())
      config.shaders.emplace(entry.key, decode_id(entry.value, "shader:"));
    static_cast<void>(shader.required("main"));
  }
  config.settings = read_material_settings(reader, Required::on_create);
  reader.finish();
  return config;
}

MaterialOverrideConfig ConfigDecoder<MaterialOverrideConfig>::decode(const ConfigView &value) {
  return read_material_override(value, ReadMode::create);
}

void apply_material_override(MaterialOverrideConfig &config, const ConfigView &value) {
  auto patch = read_material_override(value, ReadMode::override);
  if (!patch.material_id.empty() && patch.material_id != config.material_id) {
    config = std::move(patch);
    return;
  }
  if (patch.settings.blend) config.settings.blend = patch.settings.blend;
  auto &resources = config.settings.resources;
  for (auto &[name, fields] : patch.settings.resources.cbuffers) {
    if (fields.empty()) continue;
    auto &destination = resources.cbuffers[name];
    for (auto &[field, uniform] : fields)
      destination.insert_or_assign(field, std::move(uniform));
  }
  for (auto &[name, texture] : patch.settings.resources.textures)
    resources.textures.insert_or_assign(name, std::move(texture));
}

} // namespace flop::config
