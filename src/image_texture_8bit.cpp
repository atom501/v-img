#include <color_utils.h>
#include <comptime_settings.h>
#include <texture/texture_RGB.h>
#include <texture/texture_common.h>

#include <glm/gtc/color_space.hpp>

glm::vec3 ImageTexture8Bit::linear_col_mipmap(
    int mipmap, const glm::vec2& uv,
    const std::vector<std::vector<glm::vec3>>& linear_mipmaps) const {
  uint32_t mip_w = std::max(width >> mipmap, 1u);
  uint32_t mip_h = std::max(height >> mipmap, 1u);

  // get value on the mipmap level
  float pixel_u = handle_wrapping(uv[0], u_wrapping_mode) * mip_w;
  float pixel_v = handle_wrapping(uv[1], v_wrapping_mode) * mip_h;

  // get pixel value using sampling
  int curr_x = fast_clampi(static_cast<int>(pixel_u), 0, static_cast<int>(mip_w) - 1);
  int curr_y = fast_clampi(static_cast<int>(pixel_v), 0, static_cast<int>(mip_h) - 1);

  int next_x = std::min(curr_x + 1, static_cast<int>(mip_w) - 1);
  int next_y = std::min(curr_y + 1, static_cast<int>(mip_h) - 1);

  float x_fraction = pixel_u - curr_x;
  float y_fraction = pixel_v - curr_y;

  glm::vec3 x0 = linear_mipmaps[mipmap][curr_x + curr_y * mip_w];
  glm::vec3 x1 = linear_mipmaps[mipmap][next_x + curr_y * mip_w];

  glm::vec3 a = glm::mix(x0, x1, glm::vec3(x_fraction));

  glm::vec3 y0 = linear_mipmaps[mipmap][curr_x + next_y * mip_w];
  glm::vec3 y1 = linear_mipmaps[mipmap][next_x + next_y * mip_w];

  glm::vec3 b = glm::mix(y0, y1, glm::vec3(x_fraction));

  return glm::mix(a, b, glm::vec3(y_fraction));
}

static std::vector<glm::vec3> convert_sRGB_to_linear(const std::vector<glm::u8vec3>& image) {
  std::vector<glm::vec3> linear_img(image.size());

#pragma omp parallel for
  for (int pixel = 0; pixel < image.size(); pixel++) {
    linear_img[pixel] = image[pixel];
    linear_img[pixel] /= 255.f;

    linear_img[pixel] = pix_sRGB_to_linear(image[pixel]);
  }

  return std::move(linear_img);
}

static std::vector<glm::u8vec3> convert_linear_to_sRGB(const std::vector<glm::vec3>& linear_image) {
  std::vector<glm::u8vec3> img(linear_image.size());

#pragma omp parallel for
  for (int i = 0; i < linear_image.size(); i++) {
    glm::vec3 pixel = glm::clamp(linear_image[i], 0.0f, 1.0f);

    if (pixel.x < 0.0031308f)
      pixel.x *= 12.92f;
    else
      pixel.x = 1.055f * std::pow(pixel.x, 1.0f / 2.4f) - 0.055f;

    if (pixel.y < 0.0031308f)
      pixel.y *= 12.92f;
    else
      pixel.y = 1.055f * std::pow(pixel.y, 1.0f / 2.4f) - 0.055f;

    if (pixel.z < 0.0031308f)
      pixel.z *= 12.92f;
    else
      pixel.z = 1.055f * std::pow(pixel.z, 1.0f / 2.4f) - 0.055f;

    img[i] = glm::round(pixel * 255.0f);
  }

  return std::move(img);
}

ImageTexture8Bit::ImageTexture8Bit(const std::vector<glm::u8vec3>& image, uint32_t width,
                                   uint32_t height, TextureWrappingMode u_wrapping_mode,
                                   TextureWrappingMode v_wrapping_mode) {
  // add first mipmap layer as is
  ImageTexture8Bit::mipmap.push_back(image);

  ImageTexture8Bit::width = width;
  ImageTexture8Bit::height = height;

  ImageTexture8Bit::u_wrapping_mode = u_wrapping_mode;
  ImageTexture8Bit::v_wrapping_mode = v_wrapping_mode;

  // convert from sRGB to linear
  std::vector<std::vector<glm::vec3>> linear_mipmaps;

  linear_mipmaps.push_back(convert_sRGB_to_linear(image));

  // make mipmaps using blur filter
  static constexpr int max_mipmap_level = 15;
  uint32_t size = std::min(width, height);

  // make mipmap by applying filter to each level
  int num_levels = std::min((int)std::ceil(std::log2(float(size))), max_mipmap_level);

  uint32_t prev_width = width;
  uint32_t prev_height = height;

  for (size_t l = 1; l < num_levels; l++) {
    int next_w = std::max(prev_width / 2u, 1u);
    int next_h = std::max(prev_height / 2u, 1u);

    std::vector<glm::vec3> new_level(next_w * next_h);

#pragma omp parallel for if (next_w * next_h > 4096)
    for (int y = 0; y < next_h; y++) {
      for (size_t x = 0; x < next_w; x++) {
        glm::vec3 sum = glm::vec3(0.f);

        // downsampling filter. source:
        // https://bartwronski.com/2022/03/07/fast-gpu-friendly-antialiasing-downsampling-filter/

        glm::vec2 inv_res = glm::vec2(1.f / prev_width, 1.f / prev_height);
        glm::vec2 curr_uv = glm::vec2(2 * x, 2 * y) * inv_res;
        sum += 0.37487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(-0.75777, -0.75777) * inv_res,
                                   linear_mipmaps);
        sum += 0.37487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(0.75777, -0.75777) * inv_res,
                                   linear_mipmaps);
        sum += 0.37487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(0.75777, 0.75777) * inv_res,
                                   linear_mipmaps);
        sum += 0.37487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(-0.75777, 0.75777) * inv_res,
                                   linear_mipmaps);

        sum += -0.12487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(-2.907, 0.0) * inv_res,
                                   linear_mipmaps);
        sum += -0.12487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(2.907, 0.0) * inv_res,
                                   linear_mipmaps);
        sum += -0.12487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(0.0, -2.907) * inv_res,
                                   linear_mipmaps);
        sum += -0.12487566f
               * linear_col_mipmap(l - 1, curr_uv + glm::vec2(0.0, 2.907) * inv_res,
                                   linear_mipmaps);

        if (sum.x < 0) sum.x = 0.f;
        if (sum.y < 0) sum.y = 0.f;
        if (sum.z < 0) sum.z = 0.f;

        new_level[x + y * next_w] = sum;
      }
    }

    linear_mipmaps.push_back(new_level);

    prev_width = next_w;
    prev_height = next_h;
  }

  // convert mipmaps to sRGB 8 bit and save
  for (size_t i = 1; i < linear_mipmaps.size(); i++) {
    mipmap.push_back(convert_linear_to_sRGB(linear_mipmaps[i]));
  }
}

static glm::vec3 convert_8bit_rgb_to_normal(const glm::u8vec3& input_rgb, float scale) {
  glm::vec3 n = glm::vec3(input_rgb);

  n = (n / 127.5f) - glm::vec3(1.f);

  n.x *= scale;
  n.y *= scale;

  return glm::normalize(n);
}

glm::vec3 ImageTexture8Bit::normal_at_uv(const glm::vec2& uv) const {
  // get value on the mipmap level
  float pixel_u = handle_wrapping(uv[0], ImageTexture8Bit::u_wrapping_mode) * width;
  float pixel_v = handle_wrapping(uv[1], ImageTexture8Bit::v_wrapping_mode) * height;

  // get pixel value using sampling
  int curr_x = fast_clampi(static_cast<int>(pixel_u), 0, static_cast<int>(width) - 1);
  int curr_y = fast_clampi(static_cast<int>(pixel_v), 0, static_cast<int>(height) - 1);

  int next_x = std::min(curr_x + 1, static_cast<int>(width) - 1);
  int next_y = std::min(curr_y + 1, static_cast<int>(height) - 1);

  float x_fraction = pixel_u - curr_x;
  float y_fraction = pixel_v - curr_y;

  glm::vec3 x0
      = convert_8bit_rgb_to_normal(ImageTexture8Bit::mipmap[0][curr_x + curr_y * width], scale);
  glm::vec3 x1
      = convert_8bit_rgb_to_normal(ImageTexture8Bit::mipmap[0][next_x + curr_y * width], scale);

  glm::vec3 a = glm::mix(x0, x1, glm::vec3(x_fraction));

  glm::vec3 y0
      = convert_8bit_rgb_to_normal(ImageTexture8Bit::mipmap[0][curr_x + next_y * width], scale);
  glm::vec3 y1
      = convert_8bit_rgb_to_normal(ImageTexture8Bit::mipmap[0][next_x + next_y * width], scale);

  glm::vec3 b = glm::mix(y0, y1, glm::vec3(x_fraction));

  return glm::mix(a, b, glm::vec3(y_fraction));
}

glm::vec3 ImageTexture8Bit::get_normal(const glm::vec2& uv) const {
  return glm::normalize(normal_at_uv(uv));
}

glm::vec3 ImageTexture8Bit::col_at_uv_mipmap(int mipmap_level, const glm::vec2& uv) const {
  uint32_t mip_w = std::max(ImageTexture8Bit::width >> mipmap_level, 1u);
  uint32_t mip_h = std::max(ImageTexture8Bit::height >> mipmap_level, 1u);

  // get value on the mipmap level
  float pixel_u = handle_wrapping(uv[0], ImageTexture8Bit::u_wrapping_mode) * mip_w;
  float pixel_v = handle_wrapping(uv[1], ImageTexture8Bit::v_wrapping_mode) * mip_h;

  // get pixel value using sampling
  int curr_x = fast_clampi(static_cast<int>(pixel_u), 0, static_cast<int>(mip_w) - 1);
  int curr_y = fast_clampi(static_cast<int>(pixel_v), 0, static_cast<int>(mip_h) - 1);

  int next_x = std::min(curr_x + 1, static_cast<int>(mip_w) - 1);
  int next_y = std::min(curr_y + 1, static_cast<int>(mip_h) - 1);

  float x_fraction = pixel_u - curr_x;
  float y_fraction = pixel_v - curr_y;

  // sRGB values
  glm::vec3 x0 = ImageTexture8Bit::mipmap[mipmap_level][curr_x + curr_y * mip_w];
  glm::vec3 x1 = ImageTexture8Bit::mipmap[mipmap_level][next_x + curr_y * mip_w];

  glm::vec3 y0 = ImageTexture8Bit::mipmap[mipmap_level][curr_x + next_y * mip_w];
  glm::vec3 y1 = ImageTexture8Bit::mipmap[mipmap_level][next_x + next_y * mip_w];

  // convert sRGB [0, 255] to linear space [0, 1] before interpolation
  x0 = glm::convertSRGBToLinear(x0 / 255.f);
  x1 = glm::convertSRGBToLinear(x1 / 255.f);

  y0 = glm::convertSRGBToLinear(y0 / 255.f);
  y1 = glm::convertSRGBToLinear(y1 / 255.f);

  glm::vec3 a = glm::mix(x0, x1, glm::vec3(x_fraction));
  glm::vec3 b = glm::mix(y0, y1, glm::vec3(x_fraction));

  return glm::mix(a, b, glm::vec3(y_fraction));
}

glm::vec3 ImageTexture8Bit::col_at_ray_hit(const glm::vec3& ray_in_dir, const RayCone& cone,
                                           const HitInfo& surf_hit) const {
  float lambda;
  if constexpr (CompileConsts::mipmap0) {
    lambda = 0;
  } else {
    // calculate mipmap level. subtract so it isn't too aggressive
    lambda = compute_texture_LOD(ray_in_dir, cone, surf_hit) - 2.f;
  }

  return col_mipmap_interpolate(lambda, surf_hit.uv);
}

glm::vec3 ImageTexture8Bit::col_mipmap_interpolate(float lambda, const glm::vec2& uv) const {
  lambda = fast_clampf(lambda, 0.f, static_cast<float>(mipmap.size() - 1));
  int mipmap_level0 = fast_clampi(static_cast<int>(std::floor(lambda)), static_cast<int>(0),
                                  static_cast<int>(mipmap.size() - 1));
  int mipmap_level1
      = fast_clampi(mipmap_level0 + 1, static_cast<int>(0), static_cast<int>(mipmap.size() - 1));

  float fraction = lambda - static_cast<int>(lambda);

  glm::vec3 col0 = col_at_uv_mipmap(mipmap_level0, uv);
  glm::vec3 col1 = col_at_uv_mipmap(mipmap_level1, uv);

  return glm::mix(col0, col1, glm::vec3(fraction));
}