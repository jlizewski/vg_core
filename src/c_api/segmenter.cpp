// The C API's segmentation: vg::Segmenter behind a handle, on the runtime
// built in (LiteRT on Android).

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>

#include "common.hpp"
#include "vg_core/segmentation.hpp"
#ifdef VG_CORE_C_LITERT
#include "vg_core/litert_backend.hpp"
#endif

using vg::c_api::guard;
using vg::c_api::require;

struct vg_segmenter {
  explicit vg_segmenter(vg::Segmenter s) : segmenter(std::move(s)) {}
  vg::Segmenter segmenter;
  std::string backend;
};

namespace {

// A model's normalization and classes, by name.
vg::SegmentationModelInfo model_info(const std::string& name) {
  if (name == "deeplabv3_mnv2_ade20k") {
    return vg::deeplabv3_mnv2_ade20k();
  }
  if (name == "segformer_b0_ade20k") {
    return vg::segformer_b0_ade20k();
  }
  throw vg::config::ConfigError("unknown segmentation model \"" + name +
                               "\" (deeplabv3_mnv2_ade20k or segformer_b0_ade20k)");
}

}  // namespace

vg_status vg_segmenter_open(const vg_segmenter_options* options, vg_segmenter** out) {
  return guard([&] {
    require(options, "options");
    require(out, "out");
    const auto path = vg::c_api::path_of(options->model_path, "model_path");
    require(options->model, "model");
    auto info = model_info(options->model);
#ifdef VG_CORE_C_LITERT
    vg::LiteRtOptions litert;
    litert.gpu = options->gpu != 0;
    litert.threads = options->threads;
    auto backend = vg::make_litert_backend(path, litert);
    std::unique_ptr<vg_segmenter> made;
    try {
      made = std::make_unique<vg_segmenter>(vg::Segmenter(std::move(backend), std::move(info)));
    } catch (const std::invalid_argument& e) {
      // The model's tensors don't fit: a bad model file, not a bad argument.
      throw std::runtime_error(path.string() + ": " + e.what());
    }
    auto* s = made.release();
    s->backend = s->segmenter.backend().name();
    *out = s;
#else
    (void)path;
    throw std::runtime_error("this vg_core library has no segmentation runtime built in");
#endif
  });
}

void vg_segmenter_free(vg_segmenter* segmenter) { delete segmenter; }

const char* vg_segmenter_backend(const vg_segmenter* segmenter) {
  return segmenter != nullptr ? segmenter->backend.c_str() : "";
}

vg_status vg_segmenter_label_nv21(vg_segmenter* segmenter, const uint8_t* nv21, int32_t width,
                                  int32_t height, int32_t rotation_cw, int32_t depth_width,
                                  int32_t depth_height, uint8_t* labels,
                                  vg_segment_timing* timing) {
  return guard([&] {
    require(segmenter, "segmenter");
    require(nv21, "nv21");
    require(labels, "labels");
    if (width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0 || depth_width <= 0 ||
        depth_height <= 0) {
      throw std::invalid_argument("image and depth sizes must be positive (the image's even)");
    }
    if (rotation_cw != 0 && rotation_cw != 90 && rotation_cw != 180 && rotation_cw != 270) {
      throw std::invalid_argument("rotation_cw must be 0, 90, 180 or 270");
    }
    vg::ImageView image;
    image.data = nv21;
    image.width = width;
    image.height = height;
    image.format = vg::ImageView::Format::Nv21;
    const auto result =
        segmenter->segmenter.segment(image, rotation_cw, depth_width, depth_height);
    std::copy(result.labels.begin(), result.labels.end(), labels);
    if (timing != nullptr) {
      timing->preprocess_ms = result.preprocess_ms;
      timing->inference_ms = result.inference_ms;
      timing->postprocess_ms = result.postprocess_ms;
    }
  });
}

int32_t vg_upright_rotation(const vg_pose* world_from_camera) {
  if (world_from_camera == nullptr) {
    return 0;
  }
  return vg::upright_rotation(vg::c_api::to_isometry(*world_from_camera));
}
