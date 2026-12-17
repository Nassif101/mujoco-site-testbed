#pragma once
// The arm's ros2_control hardware on the MuJoCo plant. Six joints with position and
// velocity states and position, velocity and acceleration commands (the JTC's, as controllers.yaml claims them).
// read copies the plant's measured arm; write hands the JTC's command to the plant (its arm command delay and servo)
// while a controller claims the joints. Before a claim, or for a command with a non-finite value, the plant keeps its
// last target: the arm holds, it is never driven to NaN or zero.

#include <array>
#include <atomic>
#include <optional>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>

#include "site_testbed_ros/arm_link.hpp"

namespace site_testbed_ros
{
class MujocoArmSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string> & start,
                                                              const std::vector<std::string> & stop) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void hold_current();  // commands = the measured positions, zero velocity and acceleration
  std::vector<std::string> names_;
  ArmLinkState measured_;
  std::optional<ArmLinkTarget> last_target_;
  // set by the lifecycle on the controller manager's threads, read by write() on the bridge's loop
  std::atomic<bool> active_{false}, claimed_{false};
  void hold_at_rest();  // the last target sent again with zero velocity and acceleration, then forgotten
};
}  // namespace site_testbed_ros
