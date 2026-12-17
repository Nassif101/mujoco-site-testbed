// The bridge stops on SIGINT and SIGTERM by a flag, not by the signal killing it.
#include <gtest/gtest.h>

#include <csignal>

#include "site_testbed_ros/stop_on_signals.hpp"

namespace str = site_testbed_ros;

TEST(StopOnSignals, InterruptAndTerminateSetTheFlag)
{
  std::atomic<bool> stop{false};
  str::stop_on_signals(&stop);
  ASSERT_EQ(std::raise(SIGINT), 0);  // without the handler the default action ends the test process
  EXPECT_TRUE(stop.load());
  stop = false;
  ASSERT_EQ(std::raise(SIGTERM), 0);
  EXPECT_TRUE(stop.load());
  str::stop_on_signals(nullptr);  // no pointer to this stack frame left behind
  ASSERT_EQ(std::raise(SIGINT), 0);  // handled (no flag), not the default action
}
