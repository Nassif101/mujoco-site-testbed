// The plant's state and scans as ROS 2 messages.

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "site_testbed_ros/conversions.hpp"

namespace tb = site_testbed;
namespace str = site_testbed_ros;

namespace
{
double seconds(const builtin_interfaces::msg::Time & t) { return t.sec + 1e-9 * t.nanosec; }
double yaw_of(const geometry_msgs::msg::Quaternion & q) { return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)); }

// The value of field `name` in point slot `i`, located by the cloud's own field table.
float field(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t i, const std::string & name)
{
  for (const auto & f : cloud.fields)
    if (f.name == name) {
      float v = 0.0F;
      std::memcpy(&v, cloud.data.data() + i * cloud.point_step + f.offset, sizeof v);
      return v;
    }
  ADD_FAILURE() << "no field " << name;
  return NAN;
}

tb::PlantScan scan_with(int rays, const std::vector<std::pair<int, Eigen::Vector3f>> & hits)
{
  tb::PlantScan s;
  s.t_start = 4.0;
  s.t_end = 4.1;
  s.rays = rays;
  for (const auto & [ray, p] : hits) {
    s.points.push_back(p);
    s.ray.push_back(ray);
    s.dt.push_back(0.0F);
    s.geom.push_back(0);
    s.cls.push_back(tb::HitClass::Site);
  }
  return s;
}
}  // namespace

TEST(Conversions, ClockCarriesTheSimTime)
{
  const auto c = str::to_clock(1.25);
  EXPECT_EQ(c.clock.sec, 1);
  EXPECT_EQ(c.clock.nanosec, 250000000u);
}

TEST(Conversions, OdometryIsTheBaseInTheOdomFrame)
{
  tb::PlantState s;
  s.t = 2.5;
  s.base = {1.0, 2.0, 0.5};
  s.v = 0.3;
  s.omega = 0.1;
  const auto o = str::to_odometry(s);
  EXPECT_EQ(o.header.frame_id, "odom");
  EXPECT_EQ(o.child_frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(seconds(o.header.stamp), 2.5);
  EXPECT_DOUBLE_EQ(o.pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(o.pose.pose.position.y, 2.0);
  EXPECT_NEAR(yaw_of(o.pose.pose.orientation), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(o.twist.twist.linear.x, 0.3);
  EXPECT_DOUBLE_EQ(o.twist.twist.angular.z, 0.1);
  EXPECT_DOUBLE_EQ(o.pose.covariance[0], 1e-6);
  EXPECT_DOUBLE_EQ(o.pose.covariance[35], 1e-6);
  EXPECT_DOUBLE_EQ(o.twist.covariance[0], 1e-6);
  EXPECT_DOUBLE_EQ(o.pose.covariance[1], 0.0);
}

TEST(Conversions, BaseTransformIsOdomToBaseFootprint)
{
  tb::PlantState s;
  s.t = 2.5;
  s.base = {1.0, 2.0, -0.7};
  const auto t = str::to_base_transform(s);
  EXPECT_EQ(t.header.frame_id, "odom");
  EXPECT_EQ(t.child_frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(seconds(t.header.stamp), 2.5);
  EXPECT_DOUBLE_EQ(t.transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(t.transform.translation.y, 2.0);
  EXPECT_DOUBLE_EQ(t.transform.translation.z, 0.0);
  EXPECT_NEAR(yaw_of(t.transform.rotation), -0.7, 1e-12);
}

TEST(Conversions, JointStateHasTheTenJointsInOrder)
{
  tb::Vec6 q, qd;
  q << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6;
  qd << -0.1, -0.2, -0.3, -0.4, -0.5, -0.6;
  const auto j = str::to_joint_state(3.0, {1.0, 2.0, 3.0, 4.0}, {5.0, 6.0, 7.0, 8.0}, q, qd);
  const std::vector<std::string> expected{"front_left_wheel_joint", "front_right_wheel_joint", "rear_left_wheel_joint",
                                          "rear_right_wheel_joint",  "shoulder_pan_joint",      "shoulder_lift_joint",
                                          "elbow_joint",             "wrist_1_joint",           "wrist_2_joint",
                                          "wrist_3_joint"};
  EXPECT_EQ(j.name, expected);
  ASSERT_EQ(j.position.size(), 10u);
  EXPECT_DOUBLE_EQ(j.position[0], 1.0);
  EXPECT_DOUBLE_EQ(j.position[3], 4.0);
  EXPECT_DOUBLE_EQ(j.position[4], 0.1);
  EXPECT_DOUBLE_EQ(j.position[9], 0.6);
  ASSERT_EQ(j.velocity.size(), 10u);  // positions and velocities, no efforts
  EXPECT_DOUBLE_EQ(j.velocity[0], 5.0);
  EXPECT_DOUBLE_EQ(j.velocity[3], 8.0);
  EXPECT_DOUBLE_EQ(j.velocity[4], -0.1);
  EXPECT_DOUBLE_EQ(j.velocity[9], -0.6);
  EXPECT_TRUE(j.effort.empty());
  EXPECT_DOUBLE_EQ(seconds(j.header.stamp), 3.0);
}

TEST(Conversions, WheelOdometerIntegratesTheSkidSteerSpeeds)
{
  const double r = 0.14, b = 1.5;
  str::WheelOdometer straight(b, r);
  for (int i = 0; i < 100; ++i) straight.advance(0.3, 0.0, 0.01);
  for (double a : straight.angles()) EXPECT_NEAR(a, 0.3 / r, 1e-9);
  for (double w : straight.speeds()) EXPECT_NEAR(w, 0.3 / r, 1e-9);

  str::WheelOdometer turning(b, r);
  turning.advance(0.0, 0.4, 1.0);
  const auto a = turning.angles();
  EXPECT_NEAR(a[0], -0.4 * b / 2.0 / r, 1e-9);  // front left
  EXPECT_NEAR(a[1], 0.4 * b / 2.0 / r, 1e-9);   // front right
  EXPECT_DOUBLE_EQ(a[0], a[2]);
  EXPECT_DOUBLE_EQ(a[1], a[3]);
}

TEST(Conversions, PointCloudHasTheXyziLayout)
{
  const auto c = str::to_point_cloud(scan_with(20000, {}));
  EXPECT_EQ(c.header.frame_id, "livox_frame");
  EXPECT_DOUBLE_EQ(seconds(c.header.stamp), 4.1);
  EXPECT_EQ(c.height, 1u);
  EXPECT_EQ(c.width, 20000u);
  EXPECT_EQ(c.point_step, 16u);
  EXPECT_EQ(c.row_step, 16u * 20000u);
  EXPECT_FALSE(c.is_bigendian);
  EXPECT_TRUE(c.is_dense);
  ASSERT_EQ(c.fields.size(), 4u);
  const std::vector<std::pair<std::string, uint32_t>> layout{{"y", 0}, {"z", 4}, {"x", 8}, {"intensity", 12}};
  for (std::size_t i = 0; i < layout.size(); ++i) {
    EXPECT_EQ(c.fields[i].name, layout[i].first);
    EXPECT_EQ(c.fields[i].offset, layout[i].second);
    EXPECT_EQ(c.fields[i].datatype, sensor_msgs::msg::PointField::FLOAT32);
    EXPECT_EQ(c.fields[i].count, 1u);
  }
  EXPECT_EQ(c.data.size(), 16u * 20000u);
}

TEST(Conversions, PointCloudPutsEachPointInItsRaySlot)
{
  const auto c = str::to_point_cloud(scan_with(10, {{3, {1.0F, 2.0F, 3.0F}}, {7, {-4.0F, 5.5F, 0.25F}}}));
  EXPECT_FLOAT_EQ(field(c, 3, "x"), 1.0F);
  EXPECT_FLOAT_EQ(field(c, 3, "y"), 2.0F);
  EXPECT_FLOAT_EQ(field(c, 3, "z"), 3.0F);
  EXPECT_FLOAT_EQ(field(c, 7, "x"), -4.0F);
  EXPECT_FLOAT_EQ(field(c, 7, "y"), 5.5F);
  EXPECT_FLOAT_EQ(field(c, 7, "z"), 0.25F);
  EXPECT_FLOAT_EQ(field(c, 7, "intensity"), 0.0F);
  for (const char * f : {"x", "y", "z", "intensity"}) EXPECT_FLOAT_EQ(field(c, 0, f), 0.0F);
}

TEST(Conversions, AnEmptyScanIsAllZeros)
{
  const auto c = str::to_point_cloud(scan_with(20000, {}));
  ASSERT_EQ(c.width, 20000u);
  for (uint8_t byte : c.data) ASSERT_EQ(byte, 0);
}

TEST(Conversions, MoversAreSortedByNameInTheMapFrame)
{
  const auto m = str::to_movers(5.0, {{"w2", 1.0, 2.0, 0.9}, {"w1", -3.0, 4.0, 0.8}});
  EXPECT_EQ(m.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(seconds(m.header.stamp), 5.0);
  ASSERT_EQ(m.poses.size(), 2u);
  EXPECT_DOUBLE_EQ(m.poses[0].position.x, -3.0);
  EXPECT_DOUBLE_EQ(m.poses[0].position.z, 0.8);
  EXPECT_DOUBLE_EQ(m.poses[1].position.y, 2.0);
  EXPECT_DOUBLE_EQ(m.poses[1].orientation.w, 1.0);
}

TEST(Conversions, AnArmStreamBecomesTheNodesJointTrajectory)
{
  tb::ArmReference stream;
  tb::Vec6 q0 = tb::Vec6::Constant(0.1), q1 = tb::Vec6::Constant(0.2), v1 = tb::Vec6::Constant(-0.5);
  stream.points = {{0.0, q0, tb::Vec6::Zero()}, {0.25, q1, v1}};
  const std::array<std::string, 6> joints{"a", "b", "c", "d", "e", "f"};
  const auto t = str::to_joint_trajectory(stream, joints);
  EXPECT_EQ(t.header.stamp.sec, 0);  // start on receipt
  EXPECT_EQ(t.header.stamp.nanosec, 0u);
  EXPECT_EQ(t.joint_names, std::vector<std::string>(joints.begin(), joints.end()));
  ASSERT_EQ(t.points.size(), 2u);
  EXPECT_DOUBLE_EQ(t.points[1].positions[5], 0.2);
  EXPECT_DOUBLE_EQ(t.points[1].velocities[0], -0.5);
  EXPECT_EQ(t.points[1].time_from_start.sec, 0);
  EXPECT_EQ(t.points[1].time_from_start.nanosec, 250000000u);
  EXPECT_TRUE(t.points[1].accelerations.empty());
}

// A time before zero splits into seconds and nanoseconds as ROS does (nanoseconds positive).
TEST(Conversions, ANegativeTimeSplitsLikeRos)
{
  const auto c = str::to_clock(-0.25);
  EXPECT_EQ(c.clock.sec, -1);
  EXPECT_EQ(c.clock.nanosec, 750000000u);
}
