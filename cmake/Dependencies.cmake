# The test bed's dependencies. mujoco-livox-mid360 brings MuJoCo 4.2.0 (the imported target mujoco::mujoco: MUJOCO_ROOT,
# or the release tarball on Linux), the lidar library mid360 and the built scan pattern (MID360_PATTERN_FILE).
include(FetchContent)

set(MID360_BUILD_TESTS OFF)
set(MID360_INSTALL OFF)
# FETCHCONTENT_SOURCE_DIR_MUJOCO_LIVOX_MID360=<a local copy> builds that copy instead.
FetchContent_Declare(mujoco_livox_mid360
  URL https://github.com/Nassif101/mujoco-livox-mid360/archive/8b72b57de90810f919d97c32ce17e27697a2c762.tar.gz
  URL_HASH SHA256=bfa5894c45c9f1393f54a2c6dd25b5e8bbe6501dfc148e1afe90661b88b4533e
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(mujoco_livox_mid360)
# the pattern's license sits beside the built pattern's source files (mujoco-livox-mid360's cmake/ScanPattern.cmake)
get_filename_component(SITE_TESTBED_PATTERN_LICENSE
  ${mujoco_livox_mid360_BINARY_DIR}/LICENSE.livox_scan_pattern ABSOLUTE)

find_package(Eigen3 REQUIRED NO_MODULE)  # no version in the call: Eigen 5's version file would refuse "3.3"
if(Eigen3_VERSION VERSION_LESS 3.3)
  message(FATAL_ERROR "Eigen 3.3 or newer is required (found ${Eigen3_VERSION})")
endif()
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(ZLIB REQUIRED)
