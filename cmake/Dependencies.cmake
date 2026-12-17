include(FetchContent)

# Eigen (header-only). Prefer a system install; otherwise fetch a pinned
# release. Only the headers are used, so the fetched tree is not added as a
# subdirectory (SOURCE_SUBDIR points nowhere) to skip Eigen's own CMake setup.
find_package(Eigen3 3.4 QUIET NO_MODULE)
if(NOT TARGET Eigen3::Eigen)
  FetchContent_Declare(eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3147391d946bb4b6c68edd901f2add6ac1f31f8c # 3.4.0
    GIT_SHALLOW FALSE
    SOURCE_SUBDIR do-not-add)
  FetchContent_MakeAvailable(eigen)
  add_library(Eigen3::Eigen INTERFACE IMPORTED GLOBAL)
  target_include_directories(Eigen3::Eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})
endif()

# laz-perf (Apache 2.0): decompresses the LAZ files of the public lidar's EPT
# tiles (src/ept.cpp). Only its library sources are compiled, into an object
# library vg_core takes in: its own CMake adds tests, tools and installs.
FetchContent_Declare(lazperf
  GIT_REPOSITORY https://github.com/hobuinc/laz-perf.git
  GIT_TAG b7bbe26109dc986f42d4fc80b8de3d2b6ca634ce # 3.4.0
  SOURCE_SUBDIR do-not-add)
FetchContent_MakeAvailable(lazperf)
file(GLOB _lazperf_sources ${lazperf_SOURCE_DIR}/cpp/lazperf/*.cpp
     ${lazperf_SOURCE_DIR}/cpp/lazperf/detail/*.cpp)
add_library(vg_lazperf OBJECT ${_lazperf_sources})
target_compile_features(vg_lazperf PUBLIC cxx_std_17)
target_compile_definitions(vg_lazperf PUBLIC LAZPERF_VENDORED)
target_include_directories(vg_lazperf SYSTEM PUBLIC $<BUILD_INTERFACE:${lazperf_SOURCE_DIR}/cpp>)
set_target_properties(vg_lazperf PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(vg_lazperf PRIVATE /W0)
else()
  target_compile_options(vg_lazperf PRIVATE -w)
endif()
