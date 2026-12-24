#pragma once

#include <string_view>

#include "flop/render/shader/resource.hpp"

namespace flop::config {
struct MaterialUniformConfig;
}

namespace flop::render::material {

enum class DrawKind { sprite, particle, terrain };

void prepare_uniform_field(
    shader::ShaderCBuffer &buffer,
    std::string_view buffer_name,
    const shader::ReflectedUniformMember &field,
    DrawKind draw_kind,
    const config::MaterialUniformConfig *value
);

} // namespace flop::render::material
