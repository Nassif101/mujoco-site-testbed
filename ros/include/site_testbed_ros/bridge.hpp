#pragma once
// The bridge: one process owns one MuJoCo plant in realistic mode on one scenario, steps it on sim time at a set
// real-time factor and publishes the clock, odometry, joint states, lidar scans and workers to ROS 2; /cmd_vel drives
// the base, and the arm's ros2_control hardware runs in the same process. One run per process.

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "site_testbed/types.hpp"

namespace site_testbed_ros
{
struct BridgeConfig
{
  std::string scenario;  // a name of the scenario catalog
  std::string catalog;   // the catalog file ("": the test bed's)
  uint64_t seed = 1;
  double real_time_factor = 1.0;
  double clock_hz = 100.0;
  std::string run_dir;      // plant_truth.json goes here; empty: no record
  bool arm_control = false;  // the embedded controller manager; false: the arm holds its start joints
};

// The bridge's ROS parameters, declared on `node`: scenario, catalog (""), seed (1), real_time_factor (1.0), clock_hz
// (100), run_dir (""), arm_control (false). Throws std::invalid_argument for a negative seed, rclcpp's exception for a
// parameter of the wrong type.
BridgeConfig declare_config(rclcpp::Node & node);

class PlantBridge
{
public:
  PlantBridge(rclcpp::Node::SharedPtr node, BridgeConfig config);
  ~PlantBridge();
  PlantBridge(const PlantBridge &) = delete;
  PlantBridge & operator=(const PlantBridge &) = delete;
  // Steps until stop(), `also_stop` (the executable's signal flag) or rclcpp shutdown, then writes the ground truth.
  void run(const std::atomic<bool> * also_stop = nullptr);
  void stop() { stop_ = true; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::atomic<bool> stop_{false};
};
}  // namespace site_testbed_ros
