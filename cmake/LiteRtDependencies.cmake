include(FetchContent)

# LiteRT (formerly TensorFlow Lite), for vg_core_litert: running segmentation
# models on Android phones, through LiteRT's C API. The Android libraries come
# from Google's Maven packages (AARs, pinned by checksum), which carry the C
# headers and the native libraries for each ABI: libtensorflowlite_jni.so has
# the C API, libtensorflowlite_gpu_jni.so the GPU delegate. The app packages
# the same libraries by depending on the same AARs
# (com.google.ai.edge.litert:litert and litert-gpu, VG_LITERT_VERSION).
if(NOT ANDROID)
  message(FATAL_ERROR "VG_CORE_BUILD_LITERT: LiteRT is only fetched for Android; "
                      "the desktop uses ONNX Runtime (VG_CORE_BUILD_ONNX)")
endif()

set(VG_LITERT_VERSION 1.4.0)
set(_litert_maven https://dl.google.com/dl/android/maven2/com/google/ai/edge/litert)

# An AAR is a zip: naming the download .zip lets FetchContent unpack it.
FetchContent_Declare(litert
  URL ${_litert_maven}/litert/${VG_LITERT_VERSION}/litert-${VG_LITERT_VERSION}.aar
  URL_HASH SHA256=54b567572cb2d1295571c785198f87597809cbf22d6cb8acfeac23869041887d
  DOWNLOAD_NAME litert-${VG_LITERT_VERSION}.zip
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-add)
FetchContent_Declare(litert_gpu
  URL ${_litert_maven}/litert-gpu/${VG_LITERT_VERSION}/litert-gpu-${VG_LITERT_VERSION}.aar
  URL_HASH SHA256=48f69a7809d82bdcc4d10d401a786c4124dc7932be6b1255eea806cd25f03274
  DOWNLOAD_NAME litert-gpu-${VG_LITERT_VERSION}.zip
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-add)
FetchContent_MakeAvailable(litert litert_gpu)

add_library(litert::litert SHARED IMPORTED GLOBAL)
set_target_properties(litert::litert PROPERTIES
  IMPORTED_LOCATION ${litert_SOURCE_DIR}/jni/${ANDROID_ABI}/libtensorflowlite_jni.so
  # Its headers include TensorFlow's by their own path.
  INTERFACE_INCLUDE_DIRECTORIES
    "${litert_SOURCE_DIR}/headers;${litert_SOURCE_DIR}/headers/external/org_tensorflow")
add_library(litert::gpu SHARED IMPORTED GLOBAL)
set_target_properties(litert::gpu PROPERTIES
  IMPORTED_LOCATION ${litert_gpu_SOURCE_DIR}/jni/${ANDROID_ABI}/libtensorflowlite_gpu_jni.so
  INTERFACE_INCLUDE_DIRECTORIES ${litert_gpu_SOURCE_DIR}/headers)
