// testbed_bridge: the plant on one scenario, as ROS 2 sees a robot. Parameters (declare_config in bridge.hpp):
// scenario, catalog ("": the test bed's), seed (1), real_time_factor (1.0), clock_hz (100), run_dir ("": no record),
// arm_control (false). The bridge is the clock: its own node runs on wall time.
#include <atomic>

#include <rclcpp/rclcpp.hpp>

#include "site_testbed_ros/bridge.hpp"
#include "site_testbed_ros/spin_thread.hpp"
#include "site_testbed_ros/stop_on_signals.hpp"

int main(int argc, char ** argv)
{
  // the bridge stops on SIGINT/SIGTERM by its own flag and shuts ROS down last (stop_on_signals.hpp)
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  static std::atomic<bool> signalled{false};  // outlives everything the handlers could still see
  site_testbed_ros::stop_on_signals(&signalled);
  auto node = std::make_shared<rclcpp::Node>("testbed_bridge");
  int status = 0;
  try {
    // a parameter of the wrong type or a negative seed throws here, into the catch below
    const site_testbed_ros::BridgeConfig config = site_testbed_ros::declare_config(*node);
    // the bridge outlives the spin thread; an exception from run() stops the thread, then the bridge writes its
    // ground truth unfinished, then the catch below logs it
    site_testbed_ros::PlantBridge bridge(node, config);
    site_testbed_ros::SpinThread spin(node);
    RCLCPP_INFO(node->get_logger(), "testbed_bridge: %s%s%s, seed %lu, real-time factor %.3f", config.scenario.c_str(),
                config.catalog.empty() ? "" : " from ", config.catalog.c_str(),
                static_cast<unsigned long>(config.seed), config.real_time_factor);
    bridge.run(&signalled);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());  // the bridge's messages name it
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
