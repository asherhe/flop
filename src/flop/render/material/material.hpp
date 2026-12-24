#pragma once

#include <map>
#include <string>

#include "flop/render/material/blend_state.hpp"
#include "flop/render/shader/resource.hpp"
#include "flop/render/shader/shader.hpp"

namespace flop::render::material {

using flop::render::shader::Shader;
using flop::render::shader::ShaderResources;

struct MaterialPass {
  const Shader &shader;
  ShaderResources resources;
};

struct Material {
  BlendState blend;
  std::map<std::string, MaterialPass, std::less<>> passes;
};

} // namespace flop::render::material
