cmake_minimum_required(VERSION 3.24)
project(mujoco_site_testbed VERSION 0.1.0 LANGUAGES CXX)

option(SITE_TESTBED_BUILD_TESTS "Build the tests (GoogleTest is downloaded if missing)" ${PROJECT_IS_TOP_LEVEL})
# The simulation's speed is part of what it is for: optimize unless the caller chose a build type.
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(GNUInstallDirs)
include(cmake/Dependencies.cmake)
find_package(Threads REQUIRED)
# The ROS 2 bridge, when built in a sourced ROS 2 workspace (colcon); a plain CMake build leaves it out.
find_package(ament_cmake QUIET)
option(SITE_TESTBED_ROS "Build the ROS 2 bridge (needs a sourced ROS 2 Jazzy)" ${ament_cmake_FOUND})

# MuJoCo's library, headers and license install with the package when mujoco-livox-mid360 downloaded the release; a
# MuJoCo from MUJOCO_ROOT or from a parent project's mujoco::mujoco stays where it is (its RPATH is kept instead).
FetchContent_GetProperties(mujoco_release)
if(mujoco_release_POPULATED)
  set(install_mujoco_default ON)
else()
  set(install_mujoco_default OFF)
endif()
option(SITE_TESTBED_INSTALL_MUJOCO "Install MuJoCo's library, headers and license with the package" ${install_mujoco_default})
if(NOT SITE_TESTBED_INSTALL_MUJOCO)
  set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
endif()

set(SITE_TESTBED_SHARE ${CMAKE_INSTALL_DATADIR}/mujoco_site_testbed)
# the installed data relative to the installed library: a moved install still finds it
file(RELATIVE_PATH lib_to_data ${CMAKE_INSTALL_FULL_LIBDIR} ${CMAKE_INSTALL_FULL_DATADIR}/mujoco_site_testbed)

# The test bed: robot profile, plant, frames and run log.
add_library(site_testbed SHARED
  src/paths.cpp src/frames.cpp src/run_log.cpp src/pacer.cpp src/movers.cpp src/base_drive.cpp src/arm_servo.cpp
  src/robot_profile.cpp src/model_builder.cpp src/lidar.cpp src/plant.cpp src/replay.cpp src/scenario.cpp src/runner.cpp
  src/realtime.cpp src/session_frames.cpp src/stream_server.cpp src/live.cpp)
target_include_directories(site_testbed PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(site_testbed
  PUBLIC mujoco::mujoco Eigen3::Eigen nlohmann_json::nlohmann_json
  PRIVATE mid360 yaml-cpp::yaml-cpp ZLIB::ZLIB Threads::Threads ${CMAKE_DL_LIBS})
target_compile_options(site_testbed PRIVATE -Wall -Wextra -Wpedantic)
set_source_files_properties(src/paths.cpp PROPERTIES COMPILE_DEFINITIONS
  "SITE_TESTBED_SOURCE_DATA=\"${CMAKE_CURRENT_SOURCE_DIR}/data\";SITE_TESTBED_LIB_TO_DATA=\"${lib_to_data}\";SITE_TESTBED_BUILD_PATTERN=\"${MID360_PATTERN_FILE}\"")
set_target_properties(site_testbed PROPERTIES INSTALL_RPATH "$ORIGIN")  # MuJoCo's library beside it
# mid360 is private: keep its symbols out of this library's exports (a consumer may link its own mujoco-livox-mid360)
include(CheckLinkerFlag)
check_linker_flag(CXX "LINKER:--exclude-libs,ALL" SITE_TESTBED_LINKER_EXCLUDE_LIBS)  # GNU-style linkers
if(SITE_TESTBED_LINKER_EXCLUDE_LIBS)
  target_link_options(site_testbed PRIVATE "LINKER:--exclude-libs,ALL")
endif()
# the adapter over mid360: its inline instantiations stay hidden (site_testbed::Lidar itself is exported)
set_source_files_properties(src/lidar.cpp PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden;-fvisibility-inlines-hidden")
add_dependencies(site_testbed mid360_scan_pattern)

# Tools: open-loop replay, a scenario's model as MJCF.
file(RELATIVE_PATH bin_to_lib ${CMAKE_INSTALL_FULL_BINDIR} ${CMAKE_INSTALL_FULL_LIBDIR})
foreach(tool testbed_replay testbed_export_model)
  add_executable(${tool} tools/${tool}.cpp)
  target_link_libraries(${tool} PRIVATE site_testbed)
  target_compile_options(${tool} PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(${tool} PROPERTIES INSTALL_RPATH "$ORIGIN/${bin_to_lib}")
  install(TARGETS ${tool} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endforeach()

install(TARGETS site_testbed EXPORT site_testbed_targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY data/ DESTINATION ${SITE_TESTBED_SHARE})
install(DIRECTORY examples/ DESTINATION ${SITE_TESTBED_SHARE}/examples)
install(FILES ${MID360_PATTERN_FILE} ${SITE_TESTBED_PATTERN_LICENSE} DESTINATION ${SITE_TESTBED_SHARE}/lidar)
if(SITE_TESTBED_INSTALL_MUJOCO)
  get_target_property(mujoco_library mujoco::mujoco IMPORTED_LOCATION)
  if(NOT mujoco_library)
    get_target_property(mujoco_library mujoco::mujoco IMPORTED_LOCATION_RELEASE)
  endif()
  if(NOT mujoco_library)
    message(FATAL_ERROR "SITE_TESTBED_INSTALL_MUJOCO: mujoco::mujoco names no library file to install; set it OFF")
  endif()
  get_filename_component(mujoco_lib_dir ${mujoco_library} DIRECTORY)
  get_filename_component(mujoco_root ${mujoco_lib_dir} DIRECTORY)
  install(DIRECTORY ${mujoco_lib_dir}/ DESTINATION ${CMAKE_INSTALL_LIBDIR}
    FILES_MATCHING PATTERN "libmujoco.so*" PATTERN "cmake" EXCLUDE PATTERN "pkgconfig" EXCLUDE)
  install(DIRECTORY ${mujoco_root}/include/mujoco DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(FILES ${mujoco_root}/LICENSE ${mujoco_root}/THIRD_PARTY_NOTICES DESTINATION ${SITE_TESTBED_SHARE}/mujoco)
endif()
include(CMakePackageConfigHelpers)
install(EXPORT site_testbed_targets NAMESPACE site_testbed:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mujoco_site_testbed)
configure_package_config_file(cmake/mujoco_site_testbedConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/mujoco_site_testbedConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mujoco_site_testbed
  PATH_VARS CMAKE_INSTALL_LIBDIR CMAKE_INSTALL_INCLUDEDIR)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/mujoco_site_testbedConfigVersion.cmake
  COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/mujoco_site_testbedConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/mujoco_site_testbedConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mujoco_site_testbed)

if(SITE_TESTBED_BUILD_TESTS)
  include(CTest)
endif()
if(SITE_TESTBED_BUILD_TESTS AND BUILD_TESTING)
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)  # never install the fetched GoogleTest with this project
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(googletest URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
      URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926 DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(googletest)
  endif()
  include(GoogleTest)
  set(site_dir ${CMAKE_CURRENT_SOURCE_DIR}/data/sites/construction_site_v2)
  file(SHA256 ${site_dir}/boxes.yaml boxes_sha256)
  foreach(name paths frames movers base_drive robot_profile arm_servo plant_ideal plant_realistic plant_wheels lidar
               site_model site replay reference scenario runner realtime_runner session_frames stream_server live)
    add_executable(test_${name} test/test_${name}.cpp)
    # mid360: the lidar tests read the scan pattern's directions for their expected ranges
    target_link_libraries(test_${name} PRIVATE site_testbed mid360 GTest::gtest_main yaml-cpp::yaml-cpp)
    target_compile_definitions(test_${name} PRIVATE
      SOURCE_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data" PROFILE_YAML="${CMAKE_CURRENT_SOURCE_DIR}/data/robot/profile.yaml"
      PLANAR_PROFILE_YAML="${CMAKE_CURRENT_SOURCE_DIR}/test/data/profile_planar.yaml"
      SITE_MODEL="${site_dir}/site.xml" BOXES_YAML="${site_dir}/boxes.yaml" BOXES_SHA256="${boxes_sha256}"
      BUILD_PATTERN="${MID360_PATTERN_FILE}" REFERENCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/reference"
      INSTALL_LIBDIR="${CMAKE_INSTALL_LIBDIR}" INSTALL_DATADIR="${CMAKE_INSTALL_DATADIR}"
      TWO_BOXES_SITE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/two_boxes.site.xml"
      TWO_BOXES_YAML="${CMAKE_CURRENT_SOURCE_DIR}/test/data/two_boxes.yaml"
      EXAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/examples")
    set(test_properties TIMEOUT 300)
    if(name MATCHES "^(realtime_runner|live)$")  # runs paced by the wall clock: not beside other tests
      list(APPEND test_properties RUN_SERIAL TRUE)
    endif()
    gtest_discover_tests(test_${name} DISCOVERY_TIMEOUT 60 PROPERTIES ${test_properties})
  endforeach()
  target_include_directories(test_realtime_runner PRIVATE src)  # the real-time plant's own header
  target_include_directories(test_session_frames PRIVATE src)
  target_include_directories(test_stream_server PRIVATE src)
  # the library exports none of mid360's symbols
  if(SITE_TESTBED_LINKER_EXCLUDE_LIBS AND CMAKE_NM)
    add_test(NAME library_exports_no_mid360_symbols
      COMMAND sh -c "! ${CMAKE_NM} -D --defined-only -C $<TARGET_FILE:site_testbed> | grep -q 'mid360::'")
  endif()
  # The tools on the example and a scenario
  add_test(NAME example_drive_open_yard COMMAND testbed_replay ${CMAKE_CURRENT_SOURCE_DIR}/examples/drive_open_yard.json
           ${CMAKE_CURRENT_BINARY_DIR}/drive_open_yard.out.json)
  add_test(NAME example_export_model COMMAND testbed_export_model showcase_nav ${CMAKE_CURRENT_BINARY_DIR}/showcase_nav.xml)
  add_test(NAME example_export_known_map COMMAND sh -c "$<TARGET_FILE:testbed_export_model> tilt_beam_nav tilt_beam.xml \
--known-map tilt_beam.yaml && grep -q 'roll: 0' tilt_beam.yaml" WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
  add_test(NAME tool_rejects_an_unknown_scenario COMMAND testbed_export_model no_such_scenario ${CMAKE_CURRENT_BINARY_DIR}/x.xml)
  set_tests_properties(tool_rejects_an_unknown_scenario PROPERTIES PASS_REGULAR_EXPRESSION "no scenario no_such_scenario")
  # The campaign tool (needs pytest); the Python generators and the committed generated files (need PyYAML and NumPy
  # too).
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND)
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import pytest" RESULT_VARIABLE python_pytest
                    OUTPUT_QUIET ERROR_QUIET)
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import pytest, yaml, numpy" RESULT_VARIABLE python_modules
                    OUTPUT_QUIET ERROR_QUIET)
  endif()
  set(campaign_test ${CMAKE_CURRENT_SOURCE_DIR}/test/python/test_campaign.py)
  if(Python3_FOUND AND python_pytest EQUAL 0)
    add_test(NAME python_campaign COMMAND ${Python3_EXECUTABLE} -m pytest -q -p no:cacheprovider ${campaign_test})
  else()
    message(STATUS "mujoco_site_testbed: no Python 3 with pytest: the campaign tool's tests are skipped")
  endif()
  if(Python3_FOUND AND python_modules EQUAL 0)
    add_test(NAME python_generators
      COMMAND ${Python3_EXECUTABLE} -m pytest -q -p no:cacheprovider --ignore=${campaign_test}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/python)
  else()
    message(STATUS "mujoco_site_testbed: no Python 3 with pytest, PyYAML and NumPy: the generator tests are skipped")
  endif()
endif()

if(SITE_TESTBED_ROS)
  include(cmake/Ros.cmake)
endif()
