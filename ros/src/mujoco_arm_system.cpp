// The arm's ros2_control hardware on the MuJoCo plant.
#include "site_testbed_ros/mujoco_arm_system.hpp"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace site_testbed_ros
{
namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("MujocoArmSystem");

std::vector<std::string> sorted_names(const std::vector<hardware_interface::InterfaceInfo> & interfaces)
{
  std::vector<std::string> names;
  for (const auto & i : interfaces) names.push_back(i.name);
  std::sort(names.begin(), names.end());
  return names;
}

bool finite(const std::array<double, 6> & a)
{
  return std::all_of(a.begin(), a.end(), [](double v) { return std::isfinite(v); });
}
}  // namespace

hardware_interface::CallbackReturn MujocoArmSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;
  const auto & info = params.hardware_info;
  if (!arm_link().read || !arm_link().write) {
    RCLCPP_ERROR(kLogger, "no plant in this process: MujocoArmSystem runs inside the plant bridge (arm_control:=true)");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info.joints.size() != 6) {
    RCLCPP_ERROR(kLogger, "the arm needs six joints, got %zu", info.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  names_.clear();
  for (const auto & joint : info.joints) {
    if (sorted_names(joint.command_interfaces) != std::vector<std::string>{"acceleration", "position", "velocity"} ||
        sorted_names(joint.state_interfaces) != std::vector<std::string>{"position", "velocity"}) {
      RCLCPP_ERROR(kLogger, "%s: position, velocity and acceleration commands and position and velocity states needed",
                   joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    names_.push_back(joint.name);
  }
  // the joints by name, not only by position: the plant's order is the robot profile's
  for (std::size_t i = 0; i < 6; ++i)
    if (names_[i] != arm_link().joint_names[i]) {
      RCLCPP_ERROR(kLogger, "joint %zu is %s here and %s on the plant", i, names_[i].c_str(),
                   arm_link().joint_names[i].c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MujocoArmSystem::hold_at_rest()
{
  if (!last_target_) return;
  last_target_->v.fill(0.0);
  last_target_->a.fill(0.0);
  arm_link().write(*last_target_);
  last_target_.reset();
}

void MujocoArmSystem::hold_current()
{
  last_target_.reset();  // a new controller starts from the measured pose, never from an earlier one's target
  measured_ = arm_link().read();
  for (std::size_t i = 0; i < 6; ++i) {
    set_command(names_[i] + "/position", measured_.q[i]);
    set_command(names_[i] + "/velocity", 0.0);
    set_command(names_[i] + "/acceleration", 0.0);
  }
}

hardware_interface::CallbackReturn MujocoArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  hold_current();
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MujocoArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  hold_at_rest();
  active_ = false;
  claimed_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MujocoArmSystem::perform_command_mode_switch(const std::vector<std::string> & start,
                                                                             const std::vector<std::string> & stop)
{
  const auto ours = [this](const std::string & s) {
    return std::any_of(names_.begin(), names_.end(), [&](const std::string & n) {
      return s == n + "/position" || s == n + "/velocity" || s == n + "/acceleration";
    });
  };
  const bool starting = std::any_of(start.begin(), start.end(), ours);
  if (std::any_of(stop.begin(), stop.end(), ours)) {
    claimed_ = false;
    // the controller stops before it zeroes its own command: hold where the arm was sent,
    // at rest, rather than keep the last velocity and acceleration in the servo's feedforward
    if (!starting) hold_at_rest();
  }
  if (starting) {
    hold_current();  // a new controller starts from where the arm is
    claimed_ = true;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoArmSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  measured_ = arm_link().read();
  for (std::size_t i = 0; i < 6; ++i) {
    set_state(names_[i] + "/position", measured_.q[i]);
    set_state(names_[i] + "/velocity", measured_.qd[i]);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoArmSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_ || !claimed_) return hardware_interface::return_type::OK;  // the plant keeps its own target
  ArmLinkTarget target;
  for (std::size_t i = 0; i < 6; ++i) {
    target.q[i] = get_command<double>(names_[i] + "/position");
    target.v[i] = get_command<double>(names_[i] + "/velocity");
    target.a[i] = get_command<double>(names_[i] + "/acceleration");
  }
  if (finite(target.q) && finite(target.v) && finite(target.a)) {
    last_target_ = target;
  } else if (!last_target_) {
    RCLCPP_WARN_ONCE(kLogger, "non-finite arm command before any finite one: the arm holds");
    return hardware_interface::return_type::OK;
  } else {  // hold where the arm was sent, at rest
    RCLCPP_WARN_ONCE(kLogger, "non-finite arm command: the arm holds at its last target, at rest");
    last_target_->v.fill(0.0);
    last_target_->a.fill(0.0);
  }
  arm_link().write(*last_target_);
  return hardware_interface::return_type::OK;
}
}  // namespace site_testbed_ros

PLUGINLIB_EXPORT_CLASS(site_testbed_ros::MujocoArmSystem, hardware_interface::SystemInterface)
