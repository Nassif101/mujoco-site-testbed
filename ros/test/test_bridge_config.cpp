// The bridge refuses parameters it cannot run with, before it loads anything or publishes anything; without a run
// directory it runs and records nothing.
#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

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
  EXPECT_EQ(node->count_publishers("/clock"), 0u);
  EXPECT_EQ(node->get_topic_names_and_types().count("/clock"), 0u);
  return what;
}
}  // namespace

TEST(BridgeConfig, RefusesWhatItCannotRunWith)
{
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
  str::PlantBridge bridge(node, c);  // the plant loads; nothing to record into
  EXPECT_EQ(node->count_publishers("/clock"), 1u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
