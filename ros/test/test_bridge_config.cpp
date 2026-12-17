// The bridge refuses parameters it cannot run with, before it loads anything or publishes anything; without a run
// directory it runs and records nothing.
#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

#include <rosgraph_msgs/msg/clock.hpp>

#include "site_testbed_ros/bridge.hpp"

namespace str = site_testbed_ros;

namespace
{
str::BridgeConfig ok()
{
  str::BridgeConfig c;
  c.scenario = "v2_open_yard_nav";
  c.run_dir = (std::filesystem::temp_directory_path() / ("bridge_config_test_" + std::to_string(getpid()))).string();
  return c;
}

// The /clock publishers of `node` itself (another process in the ROS domain may publish /clock too).
size_t own_clock_publishers(const rclcpp::Node & node)
{
  size_t n = 0;
  for (const auto & info : node.get_publishers_info_by_topic("/clock"))
    n += info.node_name() == node.get_name() && info.node_namespace() == node.get_namespace();
  return n;
}

// The bridge's std::invalid_argument for `c`, checked to come before any publisher of the node.
std::string refusal(const str::BridgeConfig & c)
{
  auto node = std::make_shared<rclcpp::Node>("bridge_config_test");
  std::string what;
  try {
    str::PlantBridge bridge(node, c);
  } catch (const std::invalid_argument & e) {
    what = e.what();
  }
  EXPECT_EQ(own_clock_publishers(*node), 0u);
  return what;
}

}  // namespace

TEST(BridgeConfig, RefusesWhatItCannotRunWith)
{
  auto other = std::make_shared<rclcpp::Node>("another_clock");
  auto other_clock = other->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  str::BridgeConfig c = ok();
  c.clock_hz = 0.0;
  EXPECT_NE(refusal(c), "");
  c = ok();
  c.clock_hz = std::numeric_limits<double>::infinity();
  EXPECT_NE(refusal(c), "");
  c = ok();
  c.real_time_factor = std::numeric_limits<double>::infinity();
  EXPECT_NE(refusal(c), "");
  c = ok();
  c.real_time_factor = 0.0;
  EXPECT_NE(refusal(c), "");
  c = ok();
  c.scenario = "";
  EXPECT_NE(refusal(c), "");
  c = ok();
  c.scenario = "no_such_scenario";
  const std::string unknown = refusal(c);
  EXPECT_NE(unknown.find("no_such_scenario"), std::string::npos) << unknown;
  EXPECT_NE(unknown.find("catalog.yaml"), std::string::npos) << unknown;
  c = ok();
  c.run_dir = "/proc/no_such_place/run";  // cannot be created
  const std::string unwritable = refusal(c);
  EXPECT_NE(unwritable.find("/proc/no_such_place/run"), std::string::npos) << unwritable;
}

TEST(BridgeConfig, RunsWithoutARunDirectory)
{
  auto node = std::make_shared<rclcpp::Node>("bridge_config_run_test");
  str::BridgeConfig c = ok();
  c.run_dir = "";
  auto other = std::make_shared<rclcpp::Node>("another_clock");
  auto other_clock = other->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  str::PlantBridge bridge(node, c);  // the plant loads; nothing to record into
  EXPECT_EQ(own_clock_publishers(*node), 1u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
