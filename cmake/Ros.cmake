# The ROS 2 bridge: the plant on one scenario with its topics, the arm's ros2_control hardware, launch and RViz.
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_manager REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

set(ros_include $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/ros/include>)
# executables and plugins in lib/<package>/ and lib/: MuJoCo's and the test bed's libraries in lib/
set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/..")

# The link between the bridge's plant and the arm's hardware plugin: its own shared library, linked by both, so they
# see one link and pluginlib alone loads the plugin library.
add_library(site_testbed_arm_link SHARED ros/src/arm_link.cpp)
target_include_directories(site_testbed_arm_link PUBLIC ${ros_include})
# The arm's ros2_control hardware, loaded by the bridge's controller manager.
add_library(site_testbed_arm_system SHARED ros/src/mujoco_arm_system.cpp)
target_link_libraries(site_testbed_arm_system PUBLIC site_testbed_arm_link hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp_lifecycle::rclcpp_lifecycle rclcpp::rclcpp)
pluginlib_export_plugin_description_file(hardware_interface ros/mujoco_arm_plugin.xml)

# The bridge.
add_library(site_testbed_bridge STATIC ros/src/bridge.cpp ros/src/conversions.cpp ros/src/base_command_latch.cpp
  ros/src/truth_recorder.cpp ros/src/spin_thread.cpp ros/src/stop_on_signals.cpp ros/src/arm_description.cpp
  ros/src/box_markers.cpp)
target_include_directories(site_testbed_bridge PUBLIC ${ros_include})
target_link_libraries(site_testbed_bridge PUBLIC site_testbed site_testbed_arm_link rclcpp::rclcpp tf2_ros::tf2_ros
  ament_index_cpp::ament_index_cpp controller_manager::controller_manager tinyxml2::tinyxml2
  ${rosgraph_msgs_TARGETS} ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS})
target_compile_options(site_testbed_bridge PRIVATE -Wall -Wextra -Wpedantic)
add_executable(testbed_bridge ros/src/testbed_bridge_main.cpp)
target_link_libraries(testbed_bridge site_testbed_bridge)

install(TARGETS site_testbed_arm_link site_testbed_arm_system LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS testbed_bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/smoke_bridge.sh DESTINATION lib/${PROJECT_NAME})

if(SITE_TESTBED_BUILD_TESTS AND BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name conversions bridge_parts mujoco_arm_system spin_thread stop_on_signals bridge_config arm_description
               box_markers)
    ament_add_gtest(test_ros_${name} ros/test/test_${name}.cpp TIMEOUT 120)
    target_link_libraries(test_ros_${name} site_testbed_bridge site_testbed_arm_system)
    target_compile_definitions(test_ros_${name} PRIVATE URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/robot/mobile_manipulator.urdf"
      TWO_BOXES_YAML="${CMAKE_CURRENT_SOURCE_DIR}/test/data/two_boxes.yaml"
      TWO_BOXES_SITE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/two_boxes.site.xml")
  endforeach()
endif()
ament_package()
