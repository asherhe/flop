#pragma once

#include <map>
#include <string_view>

#include "flop/render/shaders/shader.hpp"
#include "flop/render/shaders/shader_embed.hpp"

namespace flop::render::shaders {

class ShaderRegistry {
public:
  ShaderRegistry(std::span<const Entry> entries);

  bool contains(std::string_view id) const;
  const Shader &find(std::string_view id) const;

private:
  std::map<std::string_view, Shader> shaders_;
};

} // namespace flop::render::shaders
