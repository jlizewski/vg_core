#pragma once

// Encoding camera images as JPEG, as recordings keep them: e.g. a phone's
// live NV21 frame kept with a landmark (landmarks.hpp).

#include <cstdint>
#include <vector>

#include "vg_core/segmentation.hpp"

namespace vg::io {

// The image (Rgb8 or Nv21, in the camera's orientation) as a JPEG of the
// given quality (1-100); empty if it can't be encoded.
std::vector<std::uint8_t> encode_jpeg(const ImageView& image, int quality = 85);

// PNG of packed 8-bit pixels with 1 to 4 channels (4: RGBA); empty if it
// can't.
std::vector<std::uint8_t> encode_png(const std::uint8_t* pixels, int width, int height,
                                     int channels);

}  // namespace vg::io
