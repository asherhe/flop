#pragma once

#include <map>
#include <memory>
#include <string>
#include <string_view>

#include "flop/config/material_config.hpp"
#include "flop/render/shader/shader.hpp"

namespace flop::render::shader {
class ShaderRegistry;
}

namespace flop::render::material {

class MaterialRegistry {
public:
  MaterialRegistry(
      const config::AssetResolver &resolver,
      const shader::ShaderRegistry &shaders,
      shader::ShaderFormat format
  );
  ~MaterialRegistry();

  [[nodiscard]] bool contains(std::string_view id) const;
  [[nodiscard]] const config::MaterialConfig &find(std::string_view id) const;

private:
  struct Definition;
  std::map<std::string, std::unique_ptr<Definition>, std::less<>> definitions_;
};

} // namespace flop::render::material
