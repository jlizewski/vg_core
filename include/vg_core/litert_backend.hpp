#pragma once

// An InferenceBackend running .tflite models with LiteRT (formerly TensorFlow
// Lite): the phone's segmentation runtime, on the GPU where the phone can run
// the model there, else on the CPU. Built as vg_core_litert, apart from
// vg_core, against the LiteRT Android libraries (cmake/LiteRtDependencies.cmake).
//
// The model needs one image input with a fixed size, NHWC or NCHW, float32 or
// uint8, and one output of per-class float scores, as vg_android's models
// (deeplabv3_mnv2_ade20k.tflite) have.
//
// LiteRT's GPU delegate belongs to the thread that made it: make, run and
// destroy the backend on one thread.

#include <filesystem>
#include <memory>

#include "vg_core/segmentation.hpp"

namespace vg {

struct LiteRtOptions {
  // Try the GPU first; the CPU if the phone or the model can't use it.
  bool gpu = true;
  // CPU threads (when on the CPU), 0 for LiteRT's default.
  int threads = 4;
};

// Loads the model. Throws std::runtime_error if it can't be loaded or isn't
// one image in, scores out. The backend's name() says where it runs, e.g.
// "LiteRT GPU" or "LiteRT CPU (GPU failed)".
std::unique_ptr<InferenceBackend> make_litert_backend(const std::filesystem::path& model,
                                                      const LiteRtOptions& options = {});

}  // namespace vg
