// The bridge's spin thread ends cleanly when the work in front of it throws.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <stdexcept>
#include <thread>

#include <std_msgs/msg/int32.hpp>

#include "site_testbed_ros/spin_thread.hpp"

namespace str = site_testbed_ros;

TEST(SpinThread, ServesTheNodeAndStopsWhenTheWorkThrows)
{
  auto node = std::make_shared<rclcpp::Node>("spin_thread_test");
  std::atomic<int> received{0};
  auto sub = node->create_subscription<std_msgs::msg::Int32>("spin_thread_test", 10,
                                                             [&](std_msgs::msg::Int32::ConstSharedPtr) { ++received; });
  auto pub = node->create_publisher<std_msgs::msg::Int32>("spin_thread_test", 10);
  EXPECT_THROW(
    {
      str::SpinThread spin(node);
      for (int i = 0; i < 200 && received == 0; ++i) {
        pub->publish(std_msgs::msg::Int32{});
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      throw std::runtime_error("the bridge's loop failed");
    },
    std::runtime_error);
  EXPECT_GT(received.load(), 0);  // the executor served the subscription while the scope lived
}

// An executor cancelled before its thread enters spin() would spin forever (Jazzy's
// cancel does not latch), so a SpinThread destroyed right away, as on an early signal or a throw, must still stop.
TEST(SpinThread, StopsWhenDestroyedBeforeItSpins)
{
  auto node = std::make_shared<rclcpp::Node>("spin_thread_early_stop");
  auto done = std::async(std::launch::async, [&] {
    for (int i = 0; i < 300; ++i) str::SpinThread spin(node);
  });
  EXPECT_EQ(done.wait_for(std::chrono::seconds(20)), std::future_status::ready);
  if (done.wait_for(std::chrono::seconds(0)) != std::future_status::ready) std::_Exit(1);  // hung: fail, do not hang
}

TEST(SpinThread, SpinsAnExecutorItIsGiven)
{
  auto node = std::make_shared<rclcpp::Node>("spin_thread_given");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  std::atomic<int> received{0};
  rclcpp::SubscriptionOptions options;
  options.callback_group = group;
  auto sub = node->create_subscription<std_msgs::msg::Int32>(
    "spin_thread_given", 10, [&](std_msgs::msg::Int32::ConstSharedPtr) { ++received; }, options);
  auto pub = node->create_publisher<std_msgs::msg::Int32>("spin_thread_given", 10);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_callback_group(group, node->get_node_base_interface());
  {
    str::SpinThread spin(executor);
    for (int i = 0; i < 200 && received == 0; ++i) {
      pub->publish(std_msgs::msg::Int32{});
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  EXPECT_GT(received.load(), 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
