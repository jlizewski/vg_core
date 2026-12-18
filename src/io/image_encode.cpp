#include "vg_core/io/image_encode.hpp"

#include <algorithm>
#include <cstddef>

// stb_image_write, compiled here with its functions static, so it can't
// clash with another copy (vg_site_overlay compiles its own).
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#define STBI_WRITE_NO_STDIO
#if defined(_MSC_VER)
#pragma warning(push, 0)
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wdouble-promotion"
#pragma GCC diagnostic ignored "-Wcast-qual"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include <stb_image_write.h>
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace vg::io {
namespace {

void append(void* context, void* data, int size) {
  auto* out = static_cast<std::vector<std::uint8_t>*>(context);
  const auto* bytes = static_cast<const std::uint8_t*>(data);
  out->insert(out->end(), bytes, bytes + size);
}

std::uint8_t clamp_byte(float v) {
  return static_cast<std::uint8_t>(std::clamp(v, 0.0f, 255.0f) + 0.5f);
}

}  // namespace

std::vector<std::uint8_t> encode_jpeg(const ImageView& image, int quality) {
  std::vector<std::uint8_t> out;
  if (image.data == nullptr || image.width <= 0 || image.height <= 0) {
    return out;
  }
  const auto w = static_cast<std::size_t>(image.width);
  const auto h = static_cast<std::size_t>(image.height);
  std::vector<std::uint8_t> rgb(w * h * 3);
  if (image.format == ImageView::Format::Rgb8) {
    const std::size_t stride = image.row_stride > 0 ? static_cast<std::size_t>(image.row_stride) : 3 * w;
    for (std::size_t y = 0; y < h; ++y) {
      std::copy_n(image.data + y * stride, 3 * w, rgb.data() + y * 3 * w);
    }
  } else {
    // NV21: the Y plane, then interleaved V and U at half resolution (BT.601
    // full range, as Android cameras produce).
    const std::size_t stride = image.row_stride > 0 ? static_cast<std::size_t>(image.row_stride) : w;
    const std::uint8_t* vu = image.data + stride * h;
    for (std::size_t y = 0; y < h; ++y) {
      for (std::size_t x = 0; x < w; ++x) {
        const float luma = image.data[y * stride + x];
        const std::size_t c = (y / 2) * stride + (x / 2) * 2;
        const float v = static_cast<float>(vu[c]) - 128.0f;
        const float u = static_cast<float>(vu[c + 1]) - 128.0f;
        std::uint8_t* p = rgb.data() + (y * w + x) * 3;
        p[0] = clamp_byte(luma + 1.402f * v);
        p[1] = clamp_byte(luma - 0.344136f * u - 0.714136f * v);
        p[2] = clamp_byte(luma + 1.772f * u);
      }
    }
  }
  out.reserve(w * h / 4);
  if (stbi_write_jpg_to_func(append, &out, image.width, image.height, 3, rgb.data(),
                             std::clamp(quality, 1, 100)) == 0) {
    out.clear();
  }
  return out;
}

std::vector<std::uint8_t> encode_png(const std::uint8_t* pixels, int width, int height,
                                     int channels) {
  std::vector<std::uint8_t> out;
  if (pixels == nullptr || width <= 0 || height <= 0 || channels < 1 || channels > 4) return out;
  if (stbi_write_png_to_func(append, &out, width, height, channels, pixels, width * channels) ==
      0) {
    out.clear();
  }
  return out;
}

}  // namespace vg::io
