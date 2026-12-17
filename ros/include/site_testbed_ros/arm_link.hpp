#pragma once
// The link between the bridge's plant and the arm's ros2_control hardware plugin. The
// controller manager runs inside the bridge's process and loads MujocoArmSystem through pluginlib; both see this one
// process-wide link (it lives in the plugin's shared library, which the bridge links too). The bridge sets it before
// its controller manager loads hardware and clears it before the plant goes; the plugin calls it from the controller
// manager's read and write, which the bridge runs in its own loop thread.

#include <array>
#include <functional>
#include <string>

namespace site_testbed_ros
{
struct ArmLinkState
{
  std::array<double, 6> q{}, qd{};
};

struct ArmLinkTarget
{
  std::array<double, 6> q{}, v{}, a{};
};

struct ArmLink
{
  std::function<ArmLinkState()> read;                 // the plant's measured arm
  std::function<void(const ArmLinkTarget &)> write;  // the JTC's command, held by the plant until the next one
  std::array<std::string, 6> joint_names;              // the plant's arm joints in its order (the profile's)
};

ArmLink & arm_link();
}  // namespace site_testbed_ros
