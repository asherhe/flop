#pragma once

#include <map>
#include <memory>
#include <string>
#include <string_view>

#include "flop/config/material_config.hpp"
#include "flop/render/material/material.hpp"
#include "flop/render/material/uniform.hpp"

struct SDL_GPUSampler;

namespace flop::render {
class TextureCache;
namespace shader {
class ShaderRegistry;
}
} // namespace flop::render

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
  [[nodiscard]] Material prepare(
      const config::MaterialOverrideConfig &instance,
      DrawKind draw_kind,
      TextureCache &textures,
      SDL_GPUSampler *sampler
  ) const;

private:
  struct Definition;
  std::map<std::string, std::unique_ptr<Definition>, std::less<>> definitions_;
};

} // namespace flop::render::material
