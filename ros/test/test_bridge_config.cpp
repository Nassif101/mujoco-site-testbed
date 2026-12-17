// The bridge refuses parameters it cannot run with, before it loads anything or publishes anything; without a run
// directory it runs and records nothing.
#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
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

TEST(BridgeConfig, RunsAScenarioOfAnotherCatalog)
{
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("bridge_own_catalog_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir / "sites" / "yard");
  fs::create_directories(dir / "scenarios");
  fs::copy_file(TWO_BOXES_YAML, dir / "sites" / "yard" / "boxes.yaml");
  fs::copy_file(TWO_BOXES_SITE, dir / "sites" / "yard" / "site.xml");
  std::ofstream(dir / "scenarios" / "catalog.yaml")
    << "format: 1\nsite: yard\nscenarios:\n  to_the_wall:\n    description: Toward the wall.\n"
       "    start: [0, 0, 0]\n    arm_pose: carry\n    goals: [[2, 0, 0]]\n";
  auto node = std::make_shared<rclcpp::Node>("bridge_own_catalog_test");
  str::BridgeConfig c = ok();
  c.catalog = (dir / "scenarios" / "catalog.yaml").string();
  c.scenario = "to_the_wall";
  c.run_dir = "";
  str::PlantBridge bridge(node, c);  // the plant on the user's site
  EXPECT_EQ(own_clock_publishers(*node), 1u);
  fs::remove_all(dir);
}

TEST(BridgeConfig, DeclaresItsParameters)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"scenario", "showcase_nav"}, {"catalog", "/tmp/own/scenarios/catalog.yaml"}, {"seed", 7}});
  auto node = std::make_shared<rclcpp::Node>("bridge_parameters_test", options);
  const str::BridgeConfig c = str::declare_config(*node);
  EXPECT_EQ(c.scenario, "showcase_nav");
  EXPECT_EQ(c.catalog, "/tmp/own/scenarios/catalog.yaml");
  EXPECT_EQ(c.seed, 7u);
  EXPECT_DOUBLE_EQ(c.real_time_factor, 1.0);
  EXPECT_EQ(c.run_dir, "");
  EXPECT_FALSE(c.arm_control);
}

TEST(BridgeConfig, RefusesANegativeSeed)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"scenario", "showcase_nav"}, {"seed", -1}});
  auto node = std::make_shared<rclcpp::Node>("bridge_seed_test", options);
  try {
    str::declare_config(*node);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & e) {
    EXPECT_NE(std::string(e.what()).find("seed"), std::string::npos) << e.what();
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
