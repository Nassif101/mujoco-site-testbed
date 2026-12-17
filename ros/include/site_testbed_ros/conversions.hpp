#pragma once
// The plant's state and scans as ROS 2 messages: names, frames and layouts for Nav2, MoveIt and the collision monitor
// (UnitySensors' point layout for the scans, below).

#include <array>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "site_testbed/lidar.hpp"
#include "site_testbed/types.hpp"

namespace site_testbed_ros
{
// The /joint_states order: the four wheels, then the arm.
extern const std::array<std::string, 10> kJointNames;

rosgraph_msgs::msg::Clock to_clock(double t);

// The base's ground truth: odom -> base_footprint, the twist in the base frame, a
// diagonal covariance of 1e-6 (ground truth; consumers that invert it stay finite).
nav_msgs::msg::Odometry to_odometry(const site_testbed::PlantState & s);
geometry_msgs::msg::TransformStamped to_base_transform(const site_testbed::PlantState & s);

// The wheel angles robot_state_publisher needs: the skid-steer wheel speeds of the measured twist, integrated. Order
// front left, front right, rear left, rear right; the left wheels turn at wheel_speeds' first component.
class WheelOdometer
{
public:
  WheelOdometer(double effective_track_m, double wheel_radius_m);
  void advance(double v, double omega, double dt);
  std::array<double, 4> angles() const { return angles_; }
  std::array<double, 4> speeds() const { return speeds_; }  // the last advance's wheel speeds (rad/s)

private:
  double track_, radius_;
  std::array<double, 4> angles_{}, speeds_{};
};

// Positions and velocities (no efforts).
sensor_msgs::msg::JointState to_joint_state(double t, const std::array<double, 4> & wheels,
                                            const std::array<double, 4> & wheel_speeds,
                                            const site_testbed::Vec6 & q,
                                            const site_testbed::Vec6 & qd);

// UnitySensors' PointXYZI layout (y@0, z@4, x@8, intensity@12, FLOAT32, point_step 16), one slot per ray of the scan,
// rays without a hit all zeros, intensity 0, in livox_frame, stamped at the scan's end.
sensor_msgs::msg::PointCloud2 to_point_cloud(const site_testbed::PlantScan & scan);

struct MoverPose
{
  std::string name;
  double x = 0.0, y = 0.0, z = 0.0;
};
// /scenario/movers: the workers' box centres in the map frame, sorted by name.
geometry_msgs::msg::PoseArray to_movers(double t, std::vector<MoverPose> movers);

// An arm stream as a planner sends it to the JTC on /arm_controller/joint_trajectory: the arm
// joints in the plant's order, stamped 0 (the JTC starts it on receipt), each point's positions, velocities and time
// from the start.
trajectory_msgs::msg::JointTrajectory to_joint_trajectory(const site_testbed::ArmReference & stream,
                                                          const std::array<std::string, 6> & joints);
}  // namespace site_testbed_ros
