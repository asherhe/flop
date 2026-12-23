#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <SDL3/SDL.h>

#include "flop/config/asset_path.hpp"
#include "flop/render/renderer.hpp"
#include "flop/render/shader/shader_embed.hpp"
#include "flop/view/flight_view.hpp"

#include "post_process_fixtures.hpp"

namespace {
struct TempDirectory {
  std::filesystem::path path;
  TempDirectory() {
    do {
      path = std::filesystem::temp_directory_path() /
             ("flop-render-test-" + std::to_string(std::random_device{}()));
    } while (!std::filesystem::create_directory(path));
  }
  ~TempDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path, error);
  }
};
constexpr std::array<unsigned char, 70> opaque{
    137, 80, 78,  71,  13, 10,  26,  10, 0,  0,   0,   13,  73,  72,  68,  82,  0, 0,
    0,   1,  0,   0,   0,  1,   8,   6,  0,  0,   0,   31,  21,  196, 137, 0,   0, 0,
    13,  73, 68,  65,  84, 120, 156, 99, 56, 145, 162, 241, 31,  0,   5,   160, 2, 84,
    204, 94, 113, 233, 0,  0,   0,   0,  73, 69,  78,  68,  174, 66,  96,  130
};
constexpr std::array<unsigned char, 70> black{137, 80, 78, 71, 13, 10,  26,  10,  0,   0,  0,  13,
                                              73,  72, 68, 82, 0,  0,   0,   1,   0,   0,  0,  1,
                                              8,   6,  0,  0,  0,  31,  21,  196, 137, 0,  0,  0,
                                              13,  73, 68, 65, 84, 120, 156, 99,  96,  96, 96, 248,
                                              15,  0,  1,  4,  1,  0,   95,  229, 195, 75, 0,  0,
                                              0,   0,  73, 69, 78, 68,  174, 66,  96,  130};
constexpr std::array<unsigned char, 70> half{137, 80, 78, 71, 13, 10,  26,  10,  0,   0,   0,   13,
                                             73,  72, 68, 82, 0,  0,   0,   1,   0,   0,   0,   1,
                                             8,   6,  0,  0,  0,  31,  21,  196, 137, 0,   0,   0,
                                             13,  73, 68, 65, 84, 120, 156, 99,  56,  145, 162, 209,
                                             0,   0,  5,  33, 1,  213, 160, 6,   105, 249, 0,   0,
                                             0,   0,  73, 69, 78, 68,  174, 66,  96,  130};
constexpr std::array<unsigned char, 70> transparent{
    137, 80,  78, 71,  13, 10,  26,  10, 0,  0,   0,   13,  73,  72,  68,  82,  0, 0,
    0,   1,   0,  0,   0,  1,   8,   6,  0,  0,   0,   31,  21,  196, 137, 0,   0, 0,
    13,  73,  68, 65,  84, 120, 156, 99, 56, 145, 162, 193, 0,   0,   4,   161, 1, 85,
    115, 233, 10, 242, 0,  0,   0,   0,  73, 69,  78,  68,  174, 66,  96,  130
};
constexpr std::array<unsigned char, 70> normal_x{
    137, 80,  78,  71,  13, 10,  26,  10, 0,   0,   0,   13,  73,  72,  68,  82,  0, 0,
    0,   1,   0,   0,   0,  1,   8,   6,  0,   0,   0,   31,  21,  196, 137, 0,   0, 0,
    13,  73,  68,  65,  84, 120, 156, 99, 248, 223, 208, 240, 31,  0,   7,   128, 2, 255,
    57,  243, 206, 143, 0,  0,   0,   0,  73,  69,  78,  68,  174, 66,  96,  130
};
void write_png(const std::filesystem::path &path, const std::array<unsigned char, 70> &data) {
  std::ofstream out(path, std::ios::binary);
  out.write(reinterpret_cast<const char *>(data.data()), data.size());
  if (!out) throw std::runtime_error("failed to write fixture PNG");
}
int expected(int srgb, double background, int alpha) {
  const double s = srgb / 255.0;
  const double linear = s <= .04045 ? s / 12.92 : std::pow((s + .055) / 1.055, 2.4);
  const double v = linear * alpha / 255.0 + background * (1.0 - alpha / 255.0);
  return static_cast<int>(
      std::lround(255 * (v <= .0031308 ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - .055))
  );
}
int lit_expected(int srgb, double multiplier) {
  const double s = srgb / 255.0;
  const double linear = s <= .04045 ? s / 12.92 : std::pow((s + .055) / 1.055, 2.4);
  const double v = std::clamp(linear * multiplier, 0.0, 1.0);
  return static_cast<int>(
      std::lround(255 * (v <= .0031308 ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - .055))
  );
}
int lit_blended_expected(int srgb, double multiplier, int alpha) {
  const double s = srgb / 255.0;
  const double linear = s <= .04045 ? s / 12.92 : std::pow((s + .055) / 1.055, 2.4);
  const double v = std::clamp(linear * multiplier * alpha / 255.0, 0.0, 1.0);
  return static_cast<int>(
      std::lround(255 * (v <= .0031308 ? 12.92 * v : 1.055 * std::pow(v, 1.0 / 2.4) - .055))
  );
}
int filmic_expected(double value, double exposure) {
  const auto curve = [](double x) {
    return ((x * (0.15 * x + 0.10 * 0.50) + 0.20 * 0.02) / (x * (0.15 * x + 0.50) + 0.20 * 0.30)) -
           0.02 / 0.30;
  };
  const double linear = std::clamp(curve(value * std::exp2(exposure)) / curve(11.2), 0.0, 1.0);
  return static_cast<int>(std::lround(
      255 * (linear <= .0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - .055)
  ));
}
} // namespace

int main() {
  try {
    TempDirectory temp;
    const auto assets = temp.path / "assets";
    std::filesystem::create_directories(assets / "materials" / "craft");
    {
      std::ofstream out(assets / "materials" / "particle.yaml");
      out << "shader: shader:particle\nblend: alpha\n";
    }
    {
      std::ofstream out(assets / "materials" / "opaque_particle.yaml");
      out << "shader: shader:particle\nblend: opaque\nresources:\n  cbuffers:\n"
             "    ParticleGeometry: {color: [0, 1, 0, 0.5]}\n";
    }
    {
      std::ofstream out(assets / "materials" / "craft" / "sprite.yaml");
      out << "shader: shader:craft/sprite\nblend: alpha\n";
    }
    {
      std::ofstream out(assets / "materials" / "craft" / "lit_sprite.yaml");
      out << "shader: shader:craft/lit_sprite\nblend: alpha\nresources:\n  textures:\n"
             "    albedo: {path: assets/unused.png, color_space: srgb}\n"
             "    normal_map: {solid: [0.5, 0.5, 1, 1], color_space: linear}\n"
             "    emission_map: {solid: [0, 0, 0, 0], color_space: linear}\n";
    }
    std::filesystem::create_directories(assets / "shared" / "images");
    write_png(assets / "shared" / "images" / "space.png", black);
    write_png(assets / "opaque.png", opaque);
    write_png(assets / "half.png", half);
    write_png(assets / "transparent.png", transparent);
    write_png(assets / "normal_x.png", normal_x);
    {
      std::ofstream out(assets / "invalid.png");
      out << "not a png";
    }
    if (!SDL_Init(SDL_INIT_VIDEO)) throw std::runtime_error(SDL_GetError());

    SDL_Window *window = SDL_CreateWindow("renderer probe", 16, 16, SDL_WINDOW_HIDDEN);
    if (!window) throw std::runtime_error(SDL_GetError());
    {
      const flop::config::AssetResolver resolver(assets);
      flop::render::Renderer renderer(window, resolver, flop::render::shader::embedded_manifest());
      const auto particle_config = std::make_shared<const flop::craft::plugin::ParticleConfig>();
      const auto draw_particle =
          [&](
              flop::view::PointF center, float size, std::array<float, 4> color, float angle = 0.0f
          ) { return flop::view::ParticleDraw{center, size, color, angle, particle_config}; };

      flop::view::FlightDrawData frame;
      frame.post_process.antialiasing = false;
      frame.post_process.tonemapping = false;
      frame.post_process.vignette_intensity = 0;
      frame.viewport = {1, 1};
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, {0.2f, 0.2f, 0.2f, 1}));
      const auto flat_without_smaa = renderer.readback_pixel(frame);
      if (flat_without_smaa[0] == 0 || renderer.readback_pixel(frame, {3, 2}) != flat_without_smaa)
        throw std::runtime_error("resize must present the scene projected at the previous size");
      frame.viewport = {0, 0};
      if (renderer.readback_pixel(frame, {3, 2}) != flat_without_smaa)
        throw std::runtime_error("restore must present the last scene until a valid frame");
      frame.viewport = {1, 1};
      frame.post_process.antialiasing = true;
      const auto flat_with_smaa = renderer.readback_pixel(frame);
      if (flat_without_smaa != flat_with_smaa)
        throw std::runtime_error("SMAA changed a flat color");
      frame.post_process.antialiasing = false;

      frame.particles.clear();
      frame.viewport = {16, 16};
      frame.particles.push_back(draw_particle({3.0f, 3.0f}, 6.0f, {0.3f, 0.3f, 0.3f, 1}, 0.5f));
      bool smoothed_edge = false;
      for (int i = 0; i < 12 && !smoothed_edge; ++i) {
        frame.particles[0].center_pixels.x = 2.0f + i * 0.25f;
        frame.post_process.antialiasing = false;
        const auto sharp = renderer.readback_pixel(frame);
        frame.post_process.antialiasing = true;
        const auto smooth = renderer.readback_pixel(frame);
        smoothed_edge = std::abs(int(sharp[0]) - int(smooth[0])) > 1;
      }
      if (!smoothed_edge) throw std::runtime_error("SMAA did not change a diagonal edge");
      frame.post_process.antialiasing = false;

      frame.particles.clear();
      frame.viewport = {1, 1};
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, {0.1f, 0.2f, 0.3f, 1}));
      frame.post_process.tonemapping = true;
      frame.post_process.match_middle_gray = false;
      for (const float exposure : {0.0f, 1.0f}) {
        frame.post_process.exposure_stops = exposure;
        const auto mapped = renderer.readback_pixel(frame);
        for (unsigned i = 0; i < 3; ++i)
          if (std::abs(int(mapped[i]) - filmic_expected(frame.particles[0].color[i], exposure)) > 2)
            throw std::runtime_error("filmic mapping or exposure mismatch");
      }
      frame.post_process.tonemapping = false;
      frame.post_process.exposure_stops = 0;
      frame.viewport = {9, 9};
      frame.particles[0] = draw_particle({4.5f, 4.5f}, 9.0f, {0.2f, 0.2f, 0.2f, 1});
      const auto unvignetted = renderer.readback_pixel(frame);
      frame.post_process.vignette_intensity = 0.308f;
      const auto vignetted = renderer.readback_pixel(frame);
      if (vignetted[0] >= unvignetted[0] || vignetted[3] != 255)
        throw std::runtime_error("vignette corner mismatch");
      frame.post_process.vignette_intensity = 0;

      frame.particles.clear();
      frame.viewport = {9, 9};
      frame.particles.push_back(draw_particle({2.5f, 2.5f}, 3.0f, {0.2f, 0.2f, 0.2f, 1}));
      const auto dim_halo = renderer.readback_pixel(frame);
      if (dim_halo[0] != 0 || dim_halo[1] != 0 || dim_halo[2] != 0)
        throw std::runtime_error("dim particle unexpectedly produced bloom");
      frame.particles[0].color = {16, 16, 16, 1};
      const auto bright_halo = renderer.readback_pixel(frame);
      if (bright_halo[0] <= dim_halo[0] || bright_halo[1] <= dim_halo[1] ||
          bright_halo[2] <= dim_halo[2])
        throw std::runtime_error("HDR particle did not produce bloom outside its bounds");

      frame.particles.clear();
      frame.viewport = {1, 1};
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, hdr_red));
      const auto hdr = renderer.readback_scene(frame);
      if (hdr != hdr_red_half)
        throw std::runtime_error("scene target did not retain HDR particle color");
      if (renderer.readback_sanitized(frame) != hdr_red_half)
        throw std::runtime_error("sanitization changed finite HDR color");
      frame.particles[0].color = {
          std::numeric_limits<float>::infinity(),
          0.25f,
          std::numeric_limits<float>::quiet_NaN(),
          1.0f
      };
      const auto nonfinite = renderer.readback_scene(frame);
      if ((nonfinite[0] & 0x7c00) != 0x7c00 || (nonfinite[2] & 0x7fff) <= 0x7c00)
        throw std::runtime_error("non-finite fixture did not reach scene target");
      const auto sanitized = renderer.readback_sanitized(frame);
      if (sanitized != std::array<std::uint16_t, 4>{0, 0x3400, 0, 0x3c00})
        throw std::runtime_error("sanitization did not isolate non-finite channels");

      frame.particles.clear();
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, {1, 0, 0, 0.5f}));
      const auto particle_pixel = renderer.readback_pixel(frame);
      if (std::abs(int(particle_pixel[0]) - 188) > 3 || particle_pixel[1] > 2 ||
          particle_pixel[2] > 2)
        throw std::runtime_error("particle alpha blending mismatch");
      frame.particles[0].center_pixels = {3, 3};
      const auto control_pixel = renderer.readback_pixel(frame);
      if (control_pixel[0] > 2 || control_pixel[1] > 2 || control_pixel[2] > 2)
        throw std::runtime_error("particle control pixel should remain black");

      frame.particles.clear();
      frame.particles.push_back(draw_particle({1.08f, 0.5f}, 1.0f, {1, 0, 0, 1}));
      const auto unrotated = renderer.readback_pixel(frame);
      if (unrotated[0] > 2)
        throw std::runtime_error("unrotated particle should miss control pixel");
      frame.particles[0].angle_rad = 0.785398163f;
      const auto rotated = renderer.readback_pixel(frame);
      if (rotated[0] < 250) throw std::runtime_error("rotated particle should cover control pixel");

      auto opaque_particle_config = std::make_shared<flop::craft::plugin::ParticleConfig>();
      opaque_particle_config->material.material_id = "material:opaque_particle";
      const auto red_particle = draw_particle({0.5f, 0.5f}, 1.0f, {1, 0, 0, 0.5f});
      auto green_particle = red_particle;
      green_particle.config = opaque_particle_config;
      frame.particles = {red_particle, green_particle};
      const auto opaque_on_top = renderer.readback_pixel(frame);
      if (opaque_on_top[0] > 2 || opaque_on_top[1] < 250 || opaque_on_top[2] > 2)
        throw std::runtime_error("particle material blend or color override mismatch");
      std::ranges::reverse(frame.particles);
      const auto alpha_on_top = renderer.readback_pixel(frame);
      if (std::abs(int(alpha_on_top[0]) - 188) > 3 || std::abs(int(alpha_on_top[1]) - 188) > 3 ||
          alpha_on_top[2] > 2)
        throw std::runtime_error("particle draw order mismatch");

      frame.particles.clear();
      flop::view::SpriteDraw sprite{};
      auto visual = std::make_shared<flop::craft::plugin::SpriteConfig>();
      visual->material.material_id = "material:craft/sprite";
      sprite.visual = visual;
      sprite.corners_pixels = {{{0, 1}, {1, 1}, {1, 0}, {0, 0}}};
      frame.sprites.push_back(sprite);
      const auto edit_visual = [&]() -> flop::craft::plugin::SpriteConfig & {
        auto copy =
            std::make_shared<flop::craft::plugin::SpriteConfig>(*frame.sprites.front().visual);
        frame.sprites.front().visual = copy;
        return *copy;
      };
      const auto sprite_textures = [&]() -> auto & {
        return edit_visual().material.settings.resources.textures;
      };
      const auto select_material = [&](const char *id) {
        auto &material = edit_visual().material;
        material.material_id = id;
        auto albedo = material.settings.resources.textures.extract("albedo");
        material.settings = {};
        if (!albedo.empty()) material.settings.resources.textures.insert(std::move(albedo));
      };
      const auto set_texture = [&](const std::string &name, const std::string &path) {
        const auto space = name == "normal_map" ? flop::ColorSpace::linear : flop::ColorSpace::srgb;
        sprite_textures().insert_or_assign(
            name,
            flop::config::MaterialTextureConfig{
                flop::config::AssetReference{
                    flop::config::AssetPath(path),
                    "assets/test_part.yaml",
                    "plugins.SpritePlugin.material.resources.textures." + name + ".path",
                    YAML::Mark::null_mark()
                },
                space
            }
        );
      };
      select_material("material:particle");
      const auto missing_particle_color = renderer.readback_pixel(frame);
      if (missing_particle_color[0] > 2 || missing_particle_color[1] > 2 ||
          missing_particle_color[2] > 2)
        throw std::runtime_error("sprite draw did not zero-fill absent particle color");
      select_material("material:opaque_particle");
      const auto authored_particle_color = renderer.readback_pixel(frame);
      if (authored_particle_color[0] > 2 || authored_particle_color[1] < 250 ||
          authored_particle_color[2] > 2)
        throw std::runtime_error("sprite draw did not apply authored particle color");
      select_material("material:craft/sprite");

      for (const auto &[name, alpha] : std::array<std::pair<const char *, int>, 3>{
               {{"opaque.png", 255}, {"half.png", 128}, {"transparent.png", 0}}
           }) {
        set_texture("albedo", std::string("assets/") + name);
        const auto pixel = renderer.readback_pixel(frame);
        const std::array<int, 4> target{
            expected(200, 0, alpha), expected(100, 0, alpha), expected(40, 0, alpha), 255
        };
        for (int i = 0; i < 4; ++i)
          if (std::abs(int(pixel[i]) - target[i]) > 2)
            throw std::runtime_error(
                std::string(name) + " pixel mismatch at channel " + std::to_string(i) + ": " +
                std::to_string(pixel[i]) + " expected " + std::to_string(target[i])
            );
        std::cout << name << ": " << int(pixel[0]) << ", " << int(pixel[1]) << ", " << int(pixel[2])
                  << ", " << int(pixel[3]) << '\n';
      }
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, {1, 0, 0, 1}));
      set_texture("albedo", "assets/opaque.png");
      const auto ordered = renderer.readback_pixel(frame);
      if (std::abs(int(ordered[0]) - 200) > 2 || std::abs(int(ordered[1]) - 100) > 2 ||
          std::abs(int(ordered[2]) - 40) > 2)
        throw std::runtime_error("craft sprite should draw over particles");

      frame.particles.clear();
      select_material("material:craft/lit_sprite");
      set_texture("albedo", "assets/opaque.png");
      frame.sprites[0].sun.direction = {1, 0, 0, 0};
      frame.sprites[0].sun.color = {0, 0, 0, 0};
      auto normal_pixel = renderer.readback_normal(frame);
      if (std::abs(int(normal_pixel[0]) - 0x3800) > 8 ||
          std::abs(int(normal_pixel[1]) - 0x3800) > 8 || normal_pixel[2] < 0x3bf0)
        throw std::runtime_error("default normal mismatch");

      set_texture("normal_map", "assets/normal_x.png");
      normal_pixel = renderer.readback_normal(frame);
      if (normal_pixel[0] < 0x3bf0) throw std::runtime_error("positive x normal mismatch");
      frame.sprites[0].angle_rad = 3.141592653589793;
      normal_pixel = renderer.readback_normal(frame);
      if (normal_pixel[0] > 0x2000) throw std::runtime_error("rotated normal mismatch");
      frame.sprites[0].angle_rad = 0.0;
      set_texture("albedo", "assets/half.png");
      normal_pixel = renderer.readback_normal(frame);
      if (std::abs(int(normal_pixel[0]) - 0x3a00) > 8)
        throw std::runtime_error("transparent normal blend mismatch");
      auto foreground = frame.sprites[0];
      foreground.angle_rad = 3.141592653589793;
      set_texture("albedo", "assets/opaque.png");
      frame.sprites.push_back(foreground);
      normal_pixel = renderer.readback_normal(frame);
      if (std::abs(int(normal_pixel[0]) - 0x3800) > 16)
        throw std::runtime_error("overlapping normal blend mismatch");
      std::swap(frame.sprites[0], frame.sprites[1]);
      normal_pixel = renderer.readback_normal(frame);
      if (normal_pixel[0] < 0x3bf0) throw std::runtime_error("normal blend order mismatch");
      frame.sprites.erase(frame.sprites.begin());
      frame.sprites[0].angle_rad = 0.0;
      set_texture("albedo", "assets/transparent.png");
      normal_pixel = renderer.readback_normal(frame);
      if (normal_pixel[0] != 0x3800 || normal_pixel[2] != 0x3c00)
        throw std::runtime_error("transparent normal clear mismatch");
      frame.viewport = {2, 2};

      frame.sprites.clear();
      normal_pixel = renderer.readback_normal(frame);
      if (normal_pixel[0] != 0x3800 || normal_pixel[2] != 0x3c00)
        throw std::runtime_error("resized normal clear mismatch");
      frame.viewport = {1, 1};
      frame.sprites.push_back(sprite);
      select_material("material:craft/lit_sprite");
      set_texture("albedo", "assets/opaque.png");
      frame.sprites[0].sun.direction = {1, 0, 0, 0};
      frame.sprites[0].sun.color = {0, 0, 0, 0};
      auto pixel = renderer.readback_pixel(frame);
      for (int i = 0; i < 3; ++i)
        if (pixel[i] > 2) throw std::runtime_error("unlit default maps should produce black");

      flop::view::LightDraw local{};
      local.center_pixels = {0.5f, 0.5f};
      local.inner_radius_pixels = 0.2f;
      local.outer_radius_pixels = 1.0f;
      local.falloff = 0.5f;
      local.z_offset_pixels = 10000.0f;
      local.color = {0.25f, 0.25f, 0.25f};
      frame.lights.push_back(local);
      pixel = renderer.readback_pixel(frame);
      const int albedo[3]{200, 100, 40};
      for (int i = 0; i < 3; ++i)
        if (std::abs(int(pixel[i]) - lit_expected(albedo[i], .25)) > 3)
          throw std::runtime_error("local light center mismatch");

      set_texture("normal_map", "assets/normal_x.png");
      frame.lights[0].center_pixels = {1.0f, 0.5f};
      frame.lights[0].inner_radius_pixels = 1.0f;
      frame.lights[0].outer_radius_pixels = 2.0f;
      frame.lights[0].z_offset_pixels = 0.0f;
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - lit_expected(200, .25)) > 3)
        throw std::runtime_error("aligned local normal mismatch");
      frame.lights[0].z_offset_pixels = 1.0f;
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - lit_expected(200, .25 / std::sqrt(5.0))) > 3)
        throw std::runtime_error("local light height response mismatch");
      frame.lights[0].z_offset_pixels = 0.0f;
      frame.sprites[0].angle_rad = 3.141592653589793;
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("rotated local normal should be opposed");
      frame.sprites[0].angle_rad = 0.0;
      frame.lights[0].center_pixels = {0.0f, 0.5f};
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("opposed local normal should be dark");
      sprite_textures().erase("normal_map");
      frame.lights[0] = local;
      frame.lights[0].center_pixels = {1.1f, 0.5f}; // t = 0.5, u = 0.625
      pixel = renderer.readback_pixel(frame);
      for (int i = 0; i < 3; ++i)
        if (std::abs(int(pixel[i]) - lit_expected(albedo[i], .25 * .31640625)) > 3)
          throw std::runtime_error("local light falloff mismatch");
      frame.lights[0].center_pixels = {2.0f, 0.5f};
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("outside-radius control should be dark");
      frame.lights[0] = local;
      frame.lights[0].color = {0, 1, 0};
      frame.lights.push_back(frame.lights[0]);
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || std::abs(int(pixel[1]) - lit_expected(100, 2.0)) > 3 || pixel[2] > 2)
        throw std::runtime_error("additive light overlap mismatch");
      set_texture("albedo", "assets/half.png");
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[1]) - lit_blended_expected(100, 2.0, 128)) > 3 || pixel[3] != 255)
        throw std::runtime_error("local light alpha mismatch");
      set_texture("albedo", "assets/opaque.png");

      select_material("material:craft/sprite");
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - 200) > 2 || std::abs(int(pixel[1]) - 100) > 2)
        throw std::runtime_error("unlit sprite should ignore local lights");

      frame.sprites.clear();
      frame.particles.push_back(draw_particle({0.5f, 0.5f}, 1.0f, {1, 0, 0, 1}));
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] < 250 || pixel[1] > 2)
        throw std::runtime_error("particles should ignore local lights");

      frame.particles.clear();
      frame.sprites.push_back(sprite);
      select_material("material:craft/lit_sprite");
      set_texture("albedo", "assets/opaque.png");
      frame.sprites[0].sun.direction = {1, 0, 0, 0};
      frame.sprites[0].sun.color = {0, 0, 0, 0};
      frame.lights.clear();
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("empty light pass must clear without resize");
      frame.lights.push_back(local);
      frame.lights[0].outer_radius_pixels = 0;
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("zero-radius light should be dark");
      frame.lights[0] = local;
      frame.lights[0].color = {0, 1, 0};
      frame.lights.push_back(frame.lights[0]);
      frame.viewport = {2, 2};
      frame.sprites[0].corners_pixels = {{{0, 2}, {2, 2}, {2, 0}, {0, 0}}};
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[1]) - lit_expected(100, 2.0)) > 3)
        throw std::runtime_error("resized light texture mismatch");
      frame.viewport = {1, 1};
      frame.sprites[0].corners_pixels = {{{0, 1}, {1, 1}, {1, 0}, {0, 0}}};
      frame.lights.clear();
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("empty light pass must clear previous contributions");

      std::cout << "local lights, falloff, overlap, alpha, controls and resize: passed\n";

      set_texture("emission_map", "assets/opaque.png");
      pixel = renderer.readback_pixel(frame);
      const std::array<int, 3> emission{200, 100, 40};
      for (int i = 0; i < 3; ++i)
        if (std::abs(int(pixel[i]) - emission[i]) > 2)
          throw std::runtime_error("lit emission overlay mismatch");

      // Compare positive half-float channels before tonemapping can hide the added glow.
      frame.sprites[0].sun.color = {3, 3, 3, 0};
      const auto full_glow = renderer.readback_scene(frame);
      set_texture("emission_map", "assets/half.png");
      const auto partial_glow = renderer.readback_scene(frame);
      sprite_textures().erase("emission_map");
      const auto bright_surface = renderer.readback_scene(frame);
      for (int i = 0; i < 3; ++i) {
        if (full_glow[i] <= partial_glow[i] || partial_glow[i] <= bright_surface[i])
          throw std::runtime_error("emission must add light according to its alpha");
      }

      sprite_textures().erase("emission_map");
      frame.sprites[0].sun.color = {1, 1, 1, 0};
      pixel = renderer.readback_pixel(frame);
      const double normal_component = 1.0 / 255.0;
      const double multiplier =
          (normal_component + 0.3) /
          (std::sqrt(1.0 + 2.0 * normal_component * normal_component) * std::sqrt(1.09));
      for (int i = 0; i < 3; ++i)
        if (std::abs(int(pixel[i]) - lit_expected(emission[i], multiplier)) > 3)
          throw std::runtime_error("default normal sunlight pixel mismatch");

      set_texture("normal_map", "assets/normal_x.png");
      frame.sprites[0].sun.color = {.5f, .5f, .5f, 0};
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - lit_expected(200, 0.5 / std::sqrt(1.09))) > 3)
        throw std::runtime_error("aligned normal pixel mismatch");
      frame.sprites[0].sun.direction = {-1, 0, 0, 0};
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("opposed normal should be dark");
      frame.sprites[0].sun.color = {0, 0, 0, 0};

      frame.sprites[0].planet_shine.direction_and_spread = {1, 0, 0, 0};
      frame.sprites[0].planet_shine.color = {.5f, .5f, .5f, 0};
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - lit_expected(200, .5)) > 3)
        throw std::runtime_error("planet shine aligned pixel mismatch");
      frame.sprites[0].planet_shine.direction_and_spread = {-1, 0, 0, 0};
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2)
        throw std::runtime_error("opposed planet shine should be dark");

      frame.sprites[0].planet_shine = {};
      frame.sprites[0].sun.color = {.5f, .5f, .5f, 0};
      // rotate the quad while supplying the corresponding local light direction
      frame.sprites[0].corners_pixels = {{{1, 1}, {1, 0}, {0, 0}, {0, 1}}};
      frame.sprites[0].sun.direction = {1, 0, 0, 0};
      pixel = renderer.readback_pixel(frame);
      if (std::abs(int(pixel[0]) - lit_expected(200, 0.5 / std::sqrt(1.09))) > 3)
        throw std::runtime_error("rotated sprite pixel mismatch");
      frame.sprites[0].corners_pixels = {{{2, 2}, {3, 2}, {3, 3}, {2, 3}}};
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2 || pixel[3] != 255)
        throw std::runtime_error("background control pixel mismatch");
      frame.sprites[0].corners_pixels = {{{0, 1}, {1, 1}, {1, 0}, {0, 0}}};

      set_texture("normal_map", "assets/invalid.png");
      try {
        renderer.readback_pixel(frame);
        throw std::runtime_error("invalid normal accepted");
      } catch (const std::exception &e) {
        const std::string text = e.what();
        if (text.find("assets/test_part.yaml") == std::string::npos ||
            text.find("material.resources.textures.normal_map.path") == std::string::npos ||
            text.find("assets/invalid.png") == std::string::npos)
          throw;
      }
      sprite_textures().erase("normal_map");

      set_texture("emission_map", "assets/invalid.png");
      try {
        renderer.readback_pixel(frame);
        throw std::runtime_error("invalid emission accepted");
      } catch (const std::exception &e) {
        const std::string text = e.what();
        if (text.find("assets/test_part.yaml") == std::string::npos ||
            text.find("material.resources.textures.emission_map.path") == std::string::npos ||
            text.find("assets/invalid.png") == std::string::npos)
          throw;
      }

      set_texture("emission_map", "assets/half.png");
      set_texture("albedo", "assets/transparent.png");
      frame.sprites[0].sun.color = {0, 0, 0, 0};
      pixel = renderer.readback_pixel(frame);
      for (int i = 0; i < 3; ++i) {
        const int target = expected(emission[i], 0, 128);
        if (std::abs(int(pixel[i]) - target) > 2)
          throw std::runtime_error("emission alpha overlay mismatch");
      }

      sprite_textures().erase("emission_map");
      pixel = renderer.readback_pixel(frame);
      if (pixel[0] > 2 || pixel[1] > 2 || pixel[2] > 2 || pixel[3] != 255)
        throw std::runtime_error("zero alpha control mismatch");
      std::cout << "lit default maps, emission and sunlight: passed\n";

      set_texture("albedo", "assets/opaque.png");
      set_texture("normal_map", "assets/normal_x.png");
      set_texture("emission_map", "assets/opaque.png");
      frame.sprites[0].angle_rad = 0;
      if (renderer.readback_normal(frame)[0] < 0x3bf0 || renderer.readback_pixel(frame)[0] < 100)
        throw std::runtime_error("uniform override control sprite missed the sample");
      const auto default_sprite = frame.sprites.front();
      constexpr auto legacy_key = "material.resources.cbuffers.SpriteGeometry.origin_viewport";
      edit_visual().material.settings.resources.cbuffers["SpriteGeometry"].emplace(
          "origin_viewport",
          flop::config::MaterialUniformConfig{
              std::vector<std::string>{"8", "8", "1", "1"},
              "assets/test_part.yaml",
              legacy_key,
              YAML::Mark::null_mark()
          }
      );
      try {
        renderer.readback_pixel(frame);
        throw std::runtime_error("removed uniform accepted");
      } catch (const std::exception &error) {
        const std::string text = error.what();
        if (text.find("assets/test_part.yaml") == std::string::npos ||
            text.find(legacy_key) == std::string::npos ||
            text.find("Unknown uniform field") == std::string::npos)
          throw;
      }
      edit_visual().material.settings.resources.cbuffers.erase("SpriteGeometry");
      edit_visual().material.settings.resources.cbuffers["SpriteGeometry"].emplace(
          "origin_pixels",
          flop::config::MaterialUniformConfig{
              std::vector<std::string>{"8", "8"},
              "assets/test_part.yaml",
              "material.resources.cbuffers.SpriteGeometry.origin_pixels",
              YAML::Mark::null_mark()
          }
      );
      if (renderer.readback_normal(frame)[0] != 0x3800 || renderer.readback_pixel(frame)[0] > 2)
        throw std::runtime_error("sprite geometry override must apply to scene and normal draws");

      frame.sprites.front() = default_sprite;
      edit_visual().material.settings.resources.cbuffers["Camera"].emplace(
          "pixel_to_clip",
          flop::config::MaterialUniformConfig{
              std::vector<std::string>{"2", "-2", "3", "1"},
              "assets/test_part.yaml",
              "material.resources.cbuffers.Camera.pixel_to_clip",
              YAML::Mark::null_mark()
          }
      );
      if (renderer.readback_normal(frame)[0] != 0x3800 || renderer.readback_pixel(frame)[0] > 2)
        throw std::runtime_error("authored camera uniform must apply to scene and normal draws");
      frame.sprites.push_back(default_sprite);
      if (renderer.readback_normal(frame)[0] < 0x3bf0 || renderer.readback_pixel(frame)[0] < 100)
        throw std::runtime_error("subsequent sprite must use its own camera uniform");
      frame.sprites.pop_back();

      select_material("material:craft/sprite");
      set_texture("albedo", "assets/invalid.png");
      try {
        renderer.readback_pixel(frame);
        throw std::runtime_error("invalid PNG accepted");
      } catch (const std::exception &e) {
        const std::string text = e.what();
        if (text.find("assets/test_part.yaml") == std::string::npos ||
            text.find("plugins.SpritePlugin.material.resources.textures.albedo.path") ==
                std::string::npos ||
            text.find("assets/invalid.png") == std::string::npos)
          throw;
        std::cout << "invalid PNG diagnostic: " << text << '\n';
      }
    }
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "renderer probe: " << error.what() << '\n';
    SDL_Quit();
    return 1;
  }
}
