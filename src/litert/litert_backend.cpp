#include "vg_core/litert_backend.hpp"

#include <tflite/c/c_api.h>
#include <tflite/delegates/gpu/delegate.h>

#include <cstdarg>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace vg {
namespace {

// LiteRT's error messages, kept for the exception when loading fails.
void report(void* user, const char* format, va_list args) {
  char buffer[512];
  std::vsnprintf(buffer, sizeof buffer, format, args);
  auto* messages = static_cast<std::string*>(user);
  if (!messages->empty()) {
    *messages += "; ";
  }
  *messages += buffer;
}

std::string shape_text(const TfLiteTensor* t) {
  std::string s = "[";
  for (int i = 0; i < TfLiteTensorNumDims(t); ++i) {
    s += (i > 0 ? ", " : "") + std::to_string(TfLiteTensorDim(t, i));
  }
  return s + "]";
}

// Height, width, channels and layout of a 4D image-like tensor (as the ONNX
// backend reads them): an RGB input, or per-class scores.
InferenceBackend::Tensor image_tensor(const TfLiteTensor* t, bool rgb, const std::string& model) {
  if (TfLiteTensorNumDims(t) != 4 || TfLiteTensorDim(t, 0) != 1) {
    throw std::runtime_error("tflite model " + model + ": tensor " + shape_text(t) +
                             " is not one image");
  }
  const int d1 = TfLiteTensorDim(t, 1);
  const int d2 = TfLiteTensorDim(t, 2);
  const int d3 = TfLiteTensorDim(t, 3);
  InferenceBackend::Tensor out;
  out.channels_first = rgb ? (d1 == 3 && d3 != 3) : (d2 == d3 && d1 != d2);
  out.channels = out.channels_first ? d1 : d3;
  out.height = out.channels_first ? d2 : d1;
  out.width = out.channels_first ? d3 : d2;
  return out;
}

class LiteRtBackend : public InferenceBackend {
 public:
  LiteRtBackend(const std::filesystem::path& path, const LiteRtOptions& options)
      : path_(path.string()) {
    model_ = TfLiteModelCreateFromFileWithErrorReporter(path_.c_str(), report, &messages_);
    if (model_ == nullptr) {
      throw std::runtime_error("tflite model " + path_ + " could not be loaded: " + messages_);
    }
    if (options.gpu) {
      TfLiteGpuDelegateOptionsV2 gpu_options = TfLiteGpuDelegateOptionsV2Default();
      // Labels are the best class per cell: half precision doesn't change them
      // enough to matter, and is much faster.
      gpu_options.is_precision_loss_allowed = 1;
      gpu_options.inference_preference = TFLITE_GPU_INFERENCE_PREFERENCE_SUSTAINED_SPEED;
      gpu_ = TfLiteGpuDelegateV2Create(&gpu_options);
      if (gpu_ != nullptr) {
        interpreter_ = create(options, gpu_);
      }
      if (interpreter_ == nullptr) {
        // An op the GPU delegate can't run, or a driver problem.
        if (gpu_ != nullptr) {
          TfLiteGpuDelegateV2Delete(gpu_);
          gpu_ = nullptr;
        }
        gpu_error_ = messages_.empty() ? "not supported" : messages_;
        messages_.clear();
      }
    }
    if (interpreter_ == nullptr) {
      interpreter_ = create(options, nullptr);
    }
    if (interpreter_ == nullptr) {
      const std::string error = messages_;
      TfLiteModelDelete(model_);
      throw std::runtime_error("tflite model " + path_ + ": " + error);
    }
    name_ = gpu_ != nullptr            ? "LiteRT GPU"
            : !gpu_error_.empty()      ? "LiteRT CPU (GPU failed: " + gpu_error_ + ")"
                                       : "LiteRT CPU";

    try {
      read_tensors();
    } catch (...) {
      release();
      throw;
    }
  }

  ~LiteRtBackend() override { release(); }

  LiteRtBackend(const LiteRtBackend&) = delete;
  LiteRtBackend& operator=(const LiteRtBackend&) = delete;

  Tensor input() const override { return in_; }
  Tensor output() const override { return out_; }
  bool float_input() const override { return float_input_; }
  std::string name() const override { return name_; }

  void run(const void* input, float* scores) override {
    if (TfLiteTensorCopyFromBuffer(input_, input, TfLiteTensorByteSize(input_)) != kTfLiteOk ||
        TfLiteInterpreterInvoke(interpreter_) != kTfLiteOk ||
        TfLiteTensorCopyToBuffer(output_, scores, TfLiteTensorByteSize(output_)) != kTfLiteOk) {
      std::string error;
      error.swap(messages_);
      throw std::runtime_error("tflite model " + path_ + " failed: " + error);
    }
  }

 private:
  void read_tensors() {
    if (TfLiteInterpreterGetInputTensorCount(interpreter_) != 1) {
      fail("needs one input");
    }
    input_ = TfLiteInterpreterGetInputTensor(interpreter_, 0);
    const auto type = TfLiteTensorType(input_);
    if (type != kTfLiteFloat32 && type != kTfLiteUInt8) {
      fail("input is not float32 or uint8");
    }
    float_input_ = type == kTfLiteFloat32;
    in_ = image_tensor(input_, true, path_);
    if (in_.channels != 3) {
      fail("input " + shape_text(input_) + " is not RGB");
    }
    output_ = TfLiteInterpreterGetOutputTensor(interpreter_, 0);
    if (TfLiteTensorType(output_) != kTfLiteFloat32) {
      fail("output is not float scores");
    }
    out_ = image_tensor(output_, false, path_);
  }

  TfLiteInterpreter* create(const LiteRtOptions& options, TfLiteDelegate* delegate) {
    TfLiteInterpreterOptions* o = TfLiteInterpreterOptionsCreate();
    TfLiteInterpreterOptionsSetErrorReporter(o, report, &messages_);
    if (options.threads > 0) {
      TfLiteInterpreterOptionsSetNumThreads(o, options.threads);
    }
    if (delegate != nullptr) {
      TfLiteInterpreterOptionsAddDelegate(o, delegate);
    }
    TfLiteInterpreter* interpreter = TfLiteInterpreterCreate(model_, o);
    TfLiteInterpreterOptionsDelete(o);
    if (interpreter != nullptr && TfLiteInterpreterAllocateTensors(interpreter) != kTfLiteOk) {
      TfLiteInterpreterDelete(interpreter);
      interpreter = nullptr;
    }
    return interpreter;
  }

  [[noreturn]] void fail(const std::string& what) {
    throw std::runtime_error("tflite model " + path_ + ": " + what);
  }

  void release() {
    if (interpreter_ != nullptr) {
      TfLiteInterpreterDelete(interpreter_);
      interpreter_ = nullptr;
    }
    if (gpu_ != nullptr) {
      TfLiteGpuDelegateV2Delete(gpu_);
      gpu_ = nullptr;
    }
    if (model_ != nullptr) {
      TfLiteModelDelete(model_);
      model_ = nullptr;
    }
  }

  std::string path_;
  std::string messages_;
  std::string gpu_error_;
  std::string name_;
  TfLiteModel* model_ = nullptr;
  TfLiteDelegate* gpu_ = nullptr;
  TfLiteInterpreter* interpreter_ = nullptr;
  TfLiteTensor* input_ = nullptr;
  const TfLiteTensor* output_ = nullptr;
  bool float_input_ = true;
  Tensor in_;
  Tensor out_;
};

}  // namespace

std::unique_ptr<InferenceBackend> make_litert_backend(const std::filesystem::path& model,
                                                      const LiteRtOptions& options) {
  return std::make_unique<LiteRtBackend>(model, options);
}

}  // namespace vg
