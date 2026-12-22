cmake_minimum_required(VERSION 3.20)

project(vg_core
  VERSION 0.1.0
  DESCRIPTION "Platform-agnostic core for Victory Garden: mapping, entity tracking and sun analysis"
  LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Only build tests by default when vg_core is the top-level project, so a
# consuming app (e.g. vg_android via add_subdirectory) doesn't pull them in.
if(PROJECT_IS_TOP_LEVEL)
  set(_vg_core_tests_default ON)
else()
  set(_vg_core_tests_default OFF)
endif()
option(VG_CORE_BUILD_TESTS "Build vg_core unit tests" ${_vg_core_tests_default})
option(VG_CORE_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(VG_CORE_BUILD_IO "Build vg_core_io (capture session recording and playback)" ON)
option(VG_CORE_BUILD_APPS "Build command-line apps such as vg_replay" ${_vg_core_tests_default})
option(VG_CORE_BUILD_CONFIG
  "Build vg_core_config (mapping settings in YAML files; needs vg_core_io)" ON)
# Desktop segmentation (ONNX Runtime) for the vg segment tool. On by default in
# a desktop checkout; phones bring their own runtime.
if(PROJECT_IS_TOP_LEVEL AND NOT ANDROID AND NOT IOS)
  set(_vg_core_onnx_default ON)
else()
  set(_vg_core_onnx_default OFF)
endif()
option(VG_CORE_BUILD_ONNX
  "Build vg_core_onnx (segmentation with ONNX Runtime, downloaded) and vg segment"
  ${_vg_core_onnx_default})
# Phone segmentation (LiteRT, on the GPU where it can be) for the C API's
# vg_segmenter_*: Android only, off unless the app turns it on.
option(VG_CORE_BUILD_LITERT
  "Build vg_core_litert (segmentation with LiteRT, downloaded; Android only)" OFF)
# The C API for apps in other languages (docs/c-api.md). Needs vg_core_io and
# vg_core_config. Shared for FFI (Dart, Python, desktop); apps that link it
# statically (iOS) turn VG_CORE_C_SHARED off.
option(VG_CORE_BUILD_C "Build vg_core_c, the C API (needs vg_core_io)" ON)
option(VG_CORE_C_SHARED "Build vg_core_c as a shared library" ON)
if(VG_CORE_BUILD_C AND VG_CORE_C_SHARED)
  # Everything linked into the shared library, fetched dependencies included.
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
endif()

include(cmake/CompilerWarnings.cmake)
include(cmake/Dependencies.cmake)

add_library(vg_core
  src/boundary.cpp
  src/depth_filter.cpp
  src/depth_spool.cpp
  src/diagnostics.cpp
  src/features.cpp
  src/garden.cpp
  src/geo_reference.cpp
  src/ground_layer.cpp
  src/guidance.cpp
  src/landmarks.cpp
  src/ground_segmentation.cpp
  src/height_map.cpp
  src/height_map_io.cpp
  src/json.cpp
  src/label_consistency.cpp
  src/live_guidance.cpp
  src/localizability.cpp
  src/live_height_map.cpp
  src/map_builder.cpp
  src/map_package.cpp
  src/pose_jumps.cpp
  src/public_colours.cpp
  src/public_data.cpp
  src/public_frost.cpp
  src/public_soil.cpp
  src/public_world.cpp
  src/public_zone.cpp
  src/public_objects.cpp
  src/public_paved.cpp
  src/public_placement.cpp
  src/public_sun.cpp
  src/public_views.cpp
  src/ept.cpp
  src/segmentation.cpp
  src/semantics.cpp
  src/solar.cpp
  src/registration.cpp
  src/relocalizer.cpp
  src/site.cpp
  src/site_layers.cpp
  src/site_overlay.cpp
  src/sky.cpp
  src/skyline.cpp
  src/canopy_station.cpp
  src/structures.cpp
  src/site_sun.cpp
  src/sun_map.cpp
  src/surface_mesh.cpp
  src/terrain.cpp
  src/tsdf_volume.cpp
  src/wall_path.cpp
  src/voxel_cleanup.cpp
  src/voxel_map_io.cpp
  src/volume_io.cpp
  src/version.cpp)
add_library(vg_core::vg_core ALIAS vg_core)

target_compile_features(vg_core PUBLIC cxx_std_17)
set_target_properties(vg_core PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(vg_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
find_package(Threads REQUIRED)
target_link_libraries(vg_core PUBLIC Eigen3::Eigen Threads::Threads)
# laz-perf's objects go into vg_core itself (no extra library to install);
# its headers are only used inside src/ept.cpp.
target_sources(vg_core PRIVATE $<TARGET_OBJECTS:vg_lazperf>)
target_include_directories(vg_core SYSTEM PRIVATE $<TARGET_PROPERTY:vg_lazperf,INTERFACE_INCLUDE_DIRECTORIES>)
target_compile_definitions(vg_core PRIVATE LAZPERF_VENDORED)
vg_core_set_warnings(vg_core)

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/src/version_config.hpp.in
  ${CMAKE_CURRENT_BINARY_DIR}/generated/vg_core/version_config.hpp)
target_include_directories(vg_core PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated)

# Capture session I/O (MCAP + protobuf). Kept out of vg_core so the mapping
# library has no file-format dependencies.
if(VG_CORE_BUILD_IO)
  include(cmake/IoDependencies.cmake)
  add_library(vg_core_io
    src/io/foxglove_export.cpp
    src/io/image_decode.cpp
    src/io/image_encode.cpp
    src/io/landmark_recording.cpp
    src/io/map_build.cpp
    src/io/mcap_impl.cpp
    src/io/mcap_repair.cpp
    src/io/public_views_io.cpp
    src/io/messages.cpp
    src/io/protobuf.cpp
    src/io/schema_descriptors.cpp
    src/io/session.cpp
    src/io/session_player.cpp
    src/io/session_reader.cpp
    src/io/session_writer.cpp)
  add_library(vg_core::vg_core_io ALIAS vg_core_io)
  target_link_libraries(vg_core_io PUBLIC vg_core PRIVATE vg_mcap vg_stb)
  set_target_properties(vg_core_io PROPERTIES CXX_EXTENSIONS OFF)
  vg_core_set_warnings(vg_core_io)

  # Segmentation on the desktop: an InferenceBackend running ONNX models with
  # ONNX Runtime (include/vg_core/onnx_backend.hpp).
  if(VG_CORE_BUILD_ONNX)
    include(cmake/OnnxDependencies.cmake)
    add_library(vg_core_onnx src/onnx/onnx_backend.cpp)
    add_library(vg_core::vg_core_onnx ALIAS vg_core_onnx)
    target_link_libraries(vg_core_onnx PUBLIC vg_core PRIVATE onnxruntime::onnxruntime)
    if(WIN32)
      # Loaded on first use from beside the module (src/onnx/onnx_backend.cpp),
      # not System32's older copy.
      target_link_options(vg_core_onnx INTERFACE "/DELAYLOAD:onnxruntime.dll")
      target_link_libraries(vg_core_onnx INTERFACE delayimp)
    endif()
    set_target_properties(vg_core_onnx PROPERTIES CXX_EXTENSIONS OFF)
    vg_core_set_warnings(vg_core_onnx)
  endif()

  # Segmentation on Android phones: an InferenceBackend running .tflite models
  # with LiteRT (include/vg_core/litert_backend.hpp).
  if(VG_CORE_BUILD_LITERT)
    include(cmake/LiteRtDependencies.cmake)
    add_library(vg_core_litert src/litert/litert_backend.cpp)
    add_library(vg_core::vg_core_litert ALIAS vg_core_litert)
    target_link_libraries(vg_core_litert PUBLIC vg_core PRIVATE litert::litert litert::gpu)
    set_target_properties(vg_core_litert PROPERTIES CXX_EXTENSIONS OFF)
    vg_core_set_warnings(vg_core_litert)
  endif()

  # Mapping settings: every tunable parameter of the map package pipeline,
  # read from YAML files and command-line flags. Kept out of vg_core so the
  # mapping library has no YAML dependency.
  if(VG_CORE_BUILD_CONFIG OR VG_CORE_BUILD_APPS OR VG_CORE_BUILD_C)
    include(cmake/ConfigDependencies.cmake)
    add_library(vg_core_config
      src/config/jobs.cpp
      src/config/knowledge.cpp
      src/config/mapping_config.cpp
      src/config/params.cpp)
    add_library(vg_core::vg_core_config ALIAS vg_core_config)
    target_link_libraries(vg_core_config PUBLIC vg_core_io PRIVATE yaml-cpp::yaml-cpp)
    set_target_properties(vg_core_config PROPERTIES CXX_EXTENSIONS OFF)
    vg_core_set_warnings(vg_core_config)
  endif()

  # The C API: one header (include/vg_core_c/vg_core_c.h) over the C++ library.
  if(VG_CORE_BUILD_C)
    set(_vg_core_c_sources
      src/c_api/layers.cpp
      src/c_api/live_guidance.cpp
      src/c_api/library.cpp
      src/c_api/map_builder.cpp
      src/c_api/maps.cpp
      src/c_api/overlay.cpp
      src/c_api/public_data.cpp
      src/c_api/structures.cpp
      src/c_api/canopy_station.cpp
      src/c_api/garden.cpp
      src/c_api/knowledge.cpp
      src/c_api/landmarks.cpp
      src/c_api/skyline_station.cpp
      src/c_api/pipeline.cpp
      src/c_api/recorder.cpp
      src/c_api/relocalizer.cpp
      src/c_api/segmenter.cpp
      src/c_api/session.cpp
      src/c_api/wall_path.cpp)
    if(VG_CORE_C_SHARED)
      add_library(vg_core_c SHARED ${_vg_core_c_sources})
      # Consumers on Windows import the functions from the DLL.
      target_compile_definitions(vg_core_c INTERFACE VG_CORE_C_SHARED)
    else()
      add_library(vg_core_c STATIC ${_vg_core_c_sources})
    endif()
    add_library(vg_core::vg_core_c ALIAS vg_core_c)
    target_compile_definitions(vg_core_c PRIVATE VG_CORE_C_BUILD)
    target_include_directories(vg_core_c
      PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
    target_link_libraries(vg_core_c PRIVATE vg_core_config)
    # vg_segmenter_* runs models where a runtime is built in (LiteRT on
    # Android); elsewhere opening one fails.
    if(TARGET vg_core_litert)
      target_link_libraries(vg_core_c PRIVATE vg_core_litert)
      target_compile_definitions(vg_core_c PRIVATE VG_CORE_C_LITERT)
    endif()
    # vg_landmark_* runs the feature model with ONNX Runtime where it's built
    # in (the desktop, and Android with VG_CORE_BUILD_ONNX).
    if(TARGET vg_core_onnx)
      target_link_libraries(vg_core_c PRIVATE vg_core_onnx)
      target_compile_definitions(vg_core_c PRIVATE VG_CORE_C_ONNX)
      # Beside vg_core_c.dll, for its callers (Dart's tests load it there).
      vg_core_copy_onnxruntime(vg_core_c)
    endif()
    set_target_properties(vg_core_c PROPERTIES
      CXX_EXTENSIONS OFF
      CXX_VISIBILITY_PRESET hidden
      VISIBILITY_INLINES_HIDDEN ON)
    vg_core_set_warnings(vg_core_c)
  endif()

  # Each apps/vg_<name>.cpp is a target vg_<name>, which the Python tools run
  # as `vg <name>` (underscores become subcommand words: vg_mcap_repair is
  # `vg mcap repair`). See tools/vg_tools/apps.py.
  if(VG_CORE_BUILD_APPS)
    file(GLOB _vg_core_apps CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/apps/vg_*.cpp)
    foreach(source ${_vg_core_apps})
      get_filename_component(app ${source} NAME_WE)
      if((app STREQUAL "vg_segment" OR app STREQUAL "vg_landmark") AND NOT TARGET vg_core_onnx)
        continue()  # Needs ONNX Runtime.
      endif()
      add_executable(${app} ${source})
      target_link_libraries(${app} PRIVATE vg_core_config)
      if(app STREQUAL "vg_site_overlay" OR app STREQUAL "vg_live_path")
        target_link_libraries(${app} PRIVATE vg_stb)  # Writes JPEGs.
      endif()
      if(app STREQUAL "vg_landmark")
        target_link_libraries(${app} PRIVATE vg_core_onnx)
        vg_core_copy_onnxruntime(${app})
      endif()
      if(app STREQUAL "vg_segment")
        target_link_libraries(${app} PRIVATE vg_core_onnx)
        # Where `vg models export` puts models: the default place to look.
        target_compile_definitions(${app} PRIVATE
          VG_CORE_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/models")
        vg_core_copy_onnxruntime(${app})
      endif()
      vg_core_set_warnings(${app})
    endforeach()
  endif()
elseif(VG_CORE_BUILD_C)
  message(WARNING "vg_core_c needs VG_CORE_BUILD_IO; not building it")
endif()

if(VG_CORE_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

include(GNUInstallDirs)
install(TARGETS vg_core EXPORT vg_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT vg_coreTargets
  NAMESPACE vg_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/vg_core)
