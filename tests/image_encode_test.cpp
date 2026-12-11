#include "vg_core/io/image_encode.hpp"

#include <gtest/gtest.h>

#include <vector>

#include "vg_core/io/image_decode.hpp"

namespace {

TEST(ImageEncode, Nv21RoundTripsThroughJpeg) {
  // 64 x 48 NV21: a gray ramp, no color.
  const int w = 64, h = 48;
  std::vector<std::uint8_t> nv21(static_cast<std::size_t>(w * h * 3 / 2), 128);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      nv21[static_cast<std::size_t>(y * w + x)] = static_cast<std::uint8_t>(x * 4);
    }
  }
  const auto jpeg = vg::io::encode_jpeg({nv21.data(), w, h, vg::ImageView::Format::Nv21, 0});
  ASSERT_GT(jpeg.size(), 100u);
  EXPECT_EQ(jpeg[0], 0xFF);
  EXPECT_EQ(jpeg[1], 0xD8);
  vg::io::CameraImage image;
  image.format = "jpeg";
  image.data = jpeg;
  const auto rgb = vg::io::decode_image(image);
  ASSERT_TRUE(rgb.has_value());
  EXPECT_EQ(rgb->width, w);
  EXPECT_EQ(rgb->height, h);
  const auto at = [&](int x, int y, int c) {
    return static_cast<int>(rgb->pixels[static_cast<std::size_t>((y * w + x) * 3 + c)]);
  };
  EXPECT_NEAR(at(5, 20, 0), 20, 6);   // Dark at the left,
  EXPECT_NEAR(at(60, 20, 0), 240, 6);  // light at the right,
  EXPECT_NEAR(at(60, 20, 1), at(60, 20, 2), 4);  // and gray.

  EXPECT_TRUE(vg::io::encode_jpeg({nullptr, w, h, vg::ImageView::Format::Nv21, 0}).empty());
}

}  // namespace
