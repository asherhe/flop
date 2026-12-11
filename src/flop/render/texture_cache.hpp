#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <unordered_map>

#include <SDL3/SDL_gpu.h>

#include "flop/config/asset_path.hpp"
#include "flop/utils/color.hpp"

namespace flop::render {

// owns uploaded GPU textures
class TextureCache {
public:
  TextureCache(SDL_GPUDevice *device, config::AssetResolver resolver);
  TextureCache(const TextureCache &) = delete;
  TextureCache &operator=(const TextureCache &) = delete;
  ~TextureCache();

  SDL_GPUTexture *get(const std::string &address, ColorSpace color_space);
  SDL_GPUTexture *get_solid(Color color, ColorSpace color_space);
  SDL_GPUTexture *get_embedded(
      const std::string &name, const unsigned char *bytes, std::size_t size
  );

  SDL_GPUTexture *get_rgba16(
      const std::string &name, int width, int height, std::span<const std::uint16_t> rgba
  );

private:
  SDL_GPUTexture *upload(
      const std::string &key,
      const std::string &address,
      SDL_GPUTextureFormat format,
      int width,
      int height,
      std::span<const std::byte> pixels
  );
  SDL_GPUTexture *load_png(
      const std::string &key,
      const std::string &address,
      const unsigned char *bytes,
      std::size_t size,
      bool srgb
  );
  SDL_GPUDevice *device_;
  config::AssetResolver resolver_;
  std::unordered_map<std::string, SDL_GPUTexture *> textures_;
};

} // namespace flop::render
