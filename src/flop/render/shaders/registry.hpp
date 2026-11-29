#pragma once

#include <map>
#include <string_view>

#include "flop/render/shaders/shader.hpp"
#include "flop/render/shaders/shader_embed.hpp"

namespace flop::render::shaders {

struct ShaderKey {
  std::string_view id;
  std::string_view stage;
  std::string_view format;
};

class ShaderRegistry {
public:
  ShaderRegistry(std::span<Entry> entries);

  bool contains(ShaderKey key) const;
  const Shader &find(ShaderKey key) const;

private:
  std::map<ShaderKey, Shader> shaders_;
};

} // namespace flop::render::shaders
