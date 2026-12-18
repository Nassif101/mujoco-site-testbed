#pragma once
// A simple controller for the runner's tests.
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "site_testbed/runner.hpp"

namespace test_support
{
namespace tb = site_testbed;

inline double wrap(double a) { return std::remainder(a, 2.0 * M_PI); }

// Turns towards each place in turn (the scenario's goals, or its own `visits`), drives to it, turns to its yaw and
// stops; finished after the last, or after `drive_s` of driving towards a place it cannot reach.
class TurnAndDrive : public tb::Controller
{
public:
  explicit TurnAndDrive(double drive_s = 1e9, std::vector<tb::Pose2> visits = {})
  : drive_s_(drive_s), visits_(std::move(visits))
  {
  }
  std::string name() const override { return "turn_and_drive"; }
  void start(const tb::Scenario & scenario, tb::SimRobot & robot) override
  {
    goals_ = visits_.empty() ? scenario.goals : visits_;
    mode = robot.mode();
  }
  bool cycle(tb::SimRobot & robot) override
  {
    if (goal_ >= goals_.size()) return false;
    const tb::PlantState & s = robot.state();
    const tb::Pose2 & g = goals_[goal_];
    const double dx = g.x - s.base.x, dy = g.y - s.base.y, distance = std::hypot(dx, dy);
    tb::PlantCommand c;
    c.stamp = robot.now();
    c.arm.joint_velocity = tb::Vec6::Zero();
    const double heading = wrap(std::atan2(dy, dx) - s.base.yaw), yaw = wrap(g.yaw - s.base.yaw);
    if (distance > 0.05 && robot.time() - goal_started_ < drive_s_) {
      c.omega = std::clamp(1.5 * heading, -0.5, 0.5);
      c.v = std::abs(heading) < 0.3 ? std::min(0.5, 0.8 * distance) : 0.0;
    } else if (std::abs(yaw) > 0.02 && distance <= 0.05) {
      c.omega = std::clamp(1.5 * yaw, -0.5, 0.5);
    } else if (robot.base_at_rest()) {
      ++goal_;
      goal_started_ = robot.time();
    }
    robot.step(c, 0.02);
    return true;
  }
  nlohmann::json record() const override { return {{"goals_driven", goal_}}; }

private:
  std::vector<tb::Pose2> goals_;
  std::size_t goal_ = 0;
  double drive_s_, goal_started_ = 0.0;
  std::vector<tb::Pose2> visits_;

public:
  tb::PlantMode mode = tb::PlantMode::Realistic;
};
}  // namespace test_support
