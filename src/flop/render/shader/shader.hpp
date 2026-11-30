#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string_view>
#include <utility>

#include "flop/render/shader/reflection.hpp"

namespace flop::render::shader {

enum class Stage : std::uint8_t { vertex, fragment };
enum class ShaderFormat : std::uint8_t { spirv, dxil };

struct ShaderStage {
  std::string_view id, entrypoint;
  Stage stage;
  ShaderFormat format;
  const unsigned char *code;
  std::size_t size;
  unsigned samplers, storage_textures, storage_buffers, uniform_buffers;
  std::string_view reflection_json;
  StageReflection reflection{};
};

class Shader {
public:
  using Stages = std::map<std::pair<Stage, ShaderFormat>, ShaderStage>;

  explicit Shader(Stages stages) : stages_(std::move(stages)) {}

  const ShaderStage &stage(Stage stage, ShaderFormat format) const {
    return stages_.at({stage, format});
  }

private:
  Stages stages_;
};

} // namespace flop::render::shader
