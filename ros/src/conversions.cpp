// The plant's state and scans as ROS 2 messages.
#include "site_testbed_ros/conversions.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "site_testbed/base_drive.hpp"

namespace tb = site_testbed;

namespace site_testbed_ros
{
namespace
{
constexpr double kGroundTruthVariance = 1e-6;  // ground truth, yet invertible

builtin_interfaces::msg::Time stamp(double t)
{
  builtin_interfaces::msg::Time s;
  const auto ns = static_cast<int64_t>(std::llround(t * 1e9));
  int64_t sec = ns / 1000000000, rem = ns % 1000000000;
  if (rem < 0) {  // before zero, as ROS splits it (nanoseconds positive)
    rem += 1000000000;
    --sec;
  }
  s.sec = static_cast<int32_t>(sec);
  s.nanosec = static_cast<uint32_t>(rem);
  return s;
}

geometry_msgs::msg::Quaternion yaw_quaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

sensor_msgs::msg::PointField float_field(const std::string & name, uint32_t offset)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  f.count = 1;
  return f;
}
}  // namespace

const std::array<std::string, 10> kJointNames{
  "front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint", "rear_right_wheel_joint",
  "shoulder_pan_joint",     "shoulder_lift_joint",     "elbow_joint",           "wrist_1_joint",
  "wrist_2_joint",          "wrist_3_joint"};

rosgraph_msgs::msg::Clock to_clock(double t)
{
  rosgraph_msgs::msg::Clock c;
  c.clock = stamp(t);
  return c;
}

nav_msgs::msg::Odometry to_odometry(const tb::PlantState & s)
{
  nav_msgs::msg::Odometry o;
  o.header.stamp = stamp(s.t);
  o.header.frame_id = "odom";
  o.child_frame_id = "base_footprint";
  o.pose.pose.position.x = s.base.x;
  o.pose.pose.position.y = s.base.y;
  o.pose.pose.orientation = yaw_quaternion(s.base.yaw);
  o.twist.twist.linear.x = s.v;
  o.twist.twist.angular.z = s.omega;
  for (int i = 0; i < 6; ++i) {
    o.pose.covariance[i * 7] = kGroundTruthVariance;
    o.twist.covariance[i * 7] = kGroundTruthVariance;
  }
  return o;
}

geometry_msgs::msg::TransformStamped to_base_transform(const tb::PlantState & s)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp(s.t);
  t.header.frame_id = "odom";
  t.child_frame_id = "base_footprint";
  t.transform.translation.x = s.base.x;
  t.transform.translation.y = s.base.y;
  t.transform.rotation = yaw_quaternion(s.base.yaw);
  return t;
}

WheelOdometer::WheelOdometer(double effective_track_m, double wheel_radius_m)
: track_(effective_track_m), radius_(wheel_radius_m)
{
}

void WheelOdometer::advance(double v, double omega, double dt)
{
  const Eigen::Vector2d w = tb::wheel_speeds(Eigen::Vector2d(v, omega), track_, radius_);
  speeds_ = {w(0), w(1), w(0), w(1)};
  angles_[0] += w(0) * dt;
  angles_[2] += w(0) * dt;
  angles_[1] += w(1) * dt;
  angles_[3] += w(1) * dt;
}

sensor_msgs::msg::JointState to_joint_state(double t, const std::array<double, 4> & wheels,
                                            const std::array<double, 4> & wheel_speeds, const tb::Vec6 & q,
                                            const tb::Vec6 & qd)
{
  sensor_msgs::msg::JointState j;
  j.header.stamp = stamp(t);
  j.name.assign(kJointNames.begin(), kJointNames.end());
  j.position.assign(wheels.begin(), wheels.end());
  j.velocity.assign(wheel_speeds.begin(), wheel_speeds.end());
  for (int i = 0; i < 6; ++i) {
    j.position.push_back(q(i));
    j.velocity.push_back(qd(i));
  }
  return j;
}

sensor_msgs::msg::PointCloud2 to_point_cloud(const tb::PlantScan & scan)
{
  sensor_msgs::msg::PointCloud2 c;
  c.header.stamp = stamp(scan.t_end);
  c.header.frame_id = "livox_frame";
  c.height = 1;
  c.width = static_cast<uint32_t>(scan.rays);
  c.fields = {float_field("y", 0), float_field("z", 4), float_field("x", 8), float_field("intensity", 12)};
  c.is_bigendian = false;
  c.point_step = 16;
  c.row_step = c.point_step * c.width;
  c.is_dense = true;
  c.data.assign(static_cast<std::size_t>(c.row_step), 0);
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const int ray = scan.ray.at(i);
    if (ray < 0 || ray >= scan.rays) continue;
    const Eigen::Vector3f & p = scan.points[i];
    const float slot[4] = {p.y(), p.z(), p.x(), 0.0F};
    std::memcpy(c.data.data() + static_cast<std::size_t>(ray) * c.point_step, slot, sizeof slot);
  }
  return c;
}

geometry_msgs::msg::PoseArray to_movers(double t, std::vector<MoverPose> movers)
{
  std::sort(movers.begin(), movers.end(), [](const MoverPose & a, const MoverPose & b) { return a.name < b.name; });
  geometry_msgs::msg::PoseArray m;
  m.header.stamp = stamp(t);
  m.header.frame_id = "map";
  for (const MoverPose & mover : movers) {
    geometry_msgs::msg::Pose p;
    p.position.x = mover.x;
    p.position.y = mover.y;
    p.position.z = mover.z;
    p.orientation.w = 1.0;
    m.poses.push_back(p);
  }
  return m;
}

trajectory_msgs::msg::JointTrajectory to_joint_trajectory(const tb::ArmReference & stream,
                                                          const std::array<std::string, 6> & joints)
{
  trajectory_msgs::msg::JointTrajectory t;  // header.stamp 0: the JTC starts it on receipt
  t.joint_names.assign(joints.begin(), joints.end());
  for (const auto & p : stream.points) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(p.q.data(), p.q.data() + 6);
    point.velocities.assign(p.v.data(), p.v.data() + 6);
    const auto ns = static_cast<int64_t>(std::llround(p.t * 1e9));
    point.time_from_start.sec = static_cast<int32_t>(ns / 1000000000);
    point.time_from_start.nanosec = static_cast<uint32_t>(ns % 1000000000);
    t.points.push_back(point);
  }
  return t;
}
}  // namespace site_testbed_ros
