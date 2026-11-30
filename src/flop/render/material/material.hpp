#pragma once

#include <string>
#include <utility>

#include "flop/render/material/blend_state.hpp"
#include "flop/render/shader/resource.hpp"
#include "flop/render/shader/shader.hpp"

namespace flop::render::material {

using flop::render::shader::Shader;
using flop::render::shader::ShaderResources;

class Material {
public:
  Material(
      std::string id,
      const Shader &shader,
      BlendState blend = {.enabled = false},
      ShaderResources resources = {}
  ) : id_(std::move(id)), shader_(&shader), blend_(blend), resources_(std::move(resources)) {}

  Material(std::string, const Shader &&, BlendState = {}, ShaderResources = {}) = delete;

  [[nodiscard]] const std::string &id() const noexcept { return id_; }
  [[nodiscard]] const Shader &shader() const noexcept { return *shader_; }
  [[nodiscard]] const BlendState &blend() const noexcept { return blend_; }
  [[nodiscard]] const ShaderResources &resources() const noexcept { return resources_; }

private:
  std::string id_;
  const Shader *shader_;
  BlendState blend_;
  ShaderResources resources_;
};

} // namespace flop::render::material
