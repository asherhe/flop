#pragma once

#include <string>
#include <string_view>

#include "flop/render/shader/reflection.hpp"

namespace flop::config {
struct MaterialUniformConfig;
}

namespace flop::render::shader {
struct ShaderCBuffer;
struct ShaderResources;
} // namespace flop::render::shader

namespace flop::render::material {

enum class DrawKind { sprite, particle };

struct UniformField {
  std::string name;
  shader::ScalarType type;
  unsigned components, offset;
};

UniformField read_uniform_field(
    const shader::ReflectedUniformMember &member, std::string_view buffer, unsigned buffer_size
);

void prepare_uniform_field(
    shader::ShaderResources &resources,
    shader::ShaderCBuffer &buffer,
    std::string_view buffer_name,
    const UniformField &field,
    DrawKind draw_kind,
    const config::MaterialUniformConfig *value
);

} // namespace flop::render::material
