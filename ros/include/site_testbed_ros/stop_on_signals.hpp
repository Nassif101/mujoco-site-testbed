#pragma once
// SIGINT and SIGTERM set a stop flag instead of shutting the ROS context down at once. The bridge then
// leaves its loop, writes its ground truth and takes its controller manager down while the context is still valid
// (the controller manager's statistics thread throws, and the process aborts, when the context goes first), and the
// executable shuts ROS down last. rclcpp must be initialised without its own signal handlers.

#include <atomic>

namespace site_testbed_ros
{
// `flag` must outlive the handlers or be replaced first (nullptr: the signals set nothing); a second call replaces it.
void stop_on_signals(std::atomic<bool> * flag);
}  // namespace site_testbed_ros
