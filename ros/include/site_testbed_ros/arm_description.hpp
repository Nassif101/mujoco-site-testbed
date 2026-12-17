#pragma once
// The arm's description for its ros2_control hardware: the robot's URDF with a ros2_control block that puts the six arm
// joints on the MuJoCo arm system (site_testbed_ros/MujocoArmSystem): per joint its URDF limits (lower, upper,
// velocity), position, velocity and acceleration commands, position and velocity states.
#include <array>
#include <string>

namespace site_testbed_ros
{
// Throws std::invalid_argument for a URDF that does not parse or a joint it does not have (naming it).
std::string arm_description(const std::string & urdf_xml, const std::array<std::string, 6> & joints);
}  // namespace site_testbed_ros
