include(FetchContent)

# Prefer a system GoogleTest; fall back to fetching a pinned release.
find_package(GTest 1.14 QUIET)
if(NOT GTest_FOUND)
  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG b514bdc898e2951020cbdca1304b75f5950d1f59 # v1.15.2
    GIT_SHALLOW FALSE)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

include(GoogleTest)

add_executable(vg_core_tests
  boundary_test.cpp
  depth_filter_test.cpp
  depth_spool_test.cpp
  diagnostics_test.cpp
  ept_test.cpp
  features_test.cpp
  geo_reference_test.cpp
  garden_test.cpp
  ground_layer_test.cpp
  guidance_test.cpp
  ground_segmentation_test.cpp
  height_map_io_test.cpp
  map_builder_test.cpp
  label_consistency_test.cpp
  landmarks_test.cpp
  live_guidance_test.cpp
  map_package_test.cpp
  pose_jumps_test.cpp
  public_data_test.cpp
  public_colours_test.cpp
  public_paved_test.cpp
  public_placement_test.cpp
  public_soil_zone_test.cpp
  public_frost_test.cpp
  public_world_test.cpp
  public_views_test.cpp
  registration_test.cpp
  relocalizer_test.cpp
  segmentation_test.cpp
  site_overlay_test.cpp
  site_test.cpp
  sky_test.cpp
  canopy_station_test.cpp
  skyline_test.cpp
  structures_test.cpp
  solar_test.cpp
  sun_map_test.cpp
  site_sun_test.cpp
  surface_mesh_test.cpp
  terrain_test.cpp
  tsdf_volume_test.cpp
  version_test.cpp
  wall_path_test.cpp
  volume_io_test.cpp
  voxel_cleanup_test.cpp
  voxel_map_io_test.cpp)
target_link_libraries(vg_core_tests PRIVATE vg_core::vg_core GTest::gtest_main)
# The EPT tests write LAZ files with laz-perf (compiled into vg_core).
target_include_directories(vg_core_tests SYSTEM PRIVATE
  $<TARGET_PROPERTY:vg_lazperf,INTERFACE_INCLUDE_DIRECTORIES>)
target_compile_definitions(vg_core_tests PRIVATE LAZPERF_VENDORED)
vg_core_set_warnings(vg_core_tests)

gtest_discover_tests(vg_core_tests)

if(VG_CORE_BUILD_IO)
  add_executable(vg_core_io_tests
    foxglove_export_test.cpp
    image_encode_test.cpp
    mcap_repair_test.cpp
    protobuf_test.cpp
    session_io_test.cpp)
  target_link_libraries(vg_core_io_tests PRIVATE vg_core::vg_core_io vg_mcap GTest::gtest_main)
  vg_core_set_warnings(vg_core_io_tests)
  gtest_discover_tests(vg_core_io_tests)
endif()

if(TARGET vg_core_config)
  add_executable(vg_core_config_tests config_test.cpp knowledge_test.cpp)
  target_link_libraries(vg_core_config_tests PRIVATE vg_core::vg_core_config GTest::gtest_main)
  target_compile_definitions(vg_core_config_tests PRIVATE
    VG_CORE_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  vg_core_set_warnings(vg_core_config_tests)
  gtest_discover_tests(vg_core_config_tests)
endif()

if(TARGET vg_core_c)
  # The header compiled as C (not C++), as C callers and FFI generators read it.
  add_library(vg_core_c_header_check STATIC c_api_header_check.c)
  target_link_libraries(vg_core_c_header_check PRIVATE vg_core::vg_core_c)
  if(MSVC)
    target_compile_options(vg_core_c_header_check PRIVATE /W4 /WX)
  else()
    target_compile_options(vg_core_c_header_check PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()

  add_executable(vg_core_c_tests c_api_test.cpp)
  target_link_libraries(vg_core_c_tests PRIVATE
    vg_core_c_header_check vg_core::vg_core_c vg_core::vg_core_io GTest::gtest_main)
  vg_core_set_warnings(vg_core_c_tests)
  if(WIN32 AND VG_CORE_C_SHARED)
    # Windows finds DLLs next to the executable.
    add_custom_command(TARGET vg_core_c_tests POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:vg_core_c> $<TARGET_FILE_DIR:vg_core_c_tests>)
  endif()
  if(TARGET vg_core_onnx)
    vg_core_copy_onnxruntime(vg_core_c_tests)
  endif()
  gtest_discover_tests(vg_core_c_tests DISCOVERY_MODE PRE_TEST)
endif()

if(TARGET vg_core_onnx)
  add_executable(vg_core_onnx_tests onnx_backend_test.cpp)
  target_link_libraries(vg_core_onnx_tests PRIVATE vg_core::vg_core_onnx GTest::gtest_main)
  target_compile_definitions(vg_core_onnx_tests PRIVATE
    VG_CORE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
  vg_core_set_warnings(vg_core_onnx_tests)
  vg_core_copy_onnxruntime(vg_core_onnx_tests)
  gtest_discover_tests(vg_core_onnx_tests DISCOVERY_MODE PRE_TEST)
endif()
