// The arm's ros2_control hardware on the MuJoCo plant.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <map>
#include <string>

#include <hardware_interface/component_parser.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "site_testbed_ros/mujoco_arm_system.hpp"

namespace str = site_testbed_ros;

namespace
{
std::string urdf(bool with_acceleration = true)
{
  std::string links = "<link name='l0'/>", joints, controlled;
  for (int i = 1; i <= 6; ++i) {
    const std::string j = "j" + std::to_string(i);
    links += "<link name='l" + std::to_string(i) + "'/>";
    joints += "<joint name='" + j + "' type='revolute'><parent link='l" + std::to_string(i - 1) + "'/><child link='l" +
              std::to_string(i) + "'/><axis xyz='0 0 1'/><limit lower='-3' upper='3' velocity='2' effort='50'/></joint>";
    controlled += "<joint name='" + j + "'><command_interface name='position'/><command_interface name='velocity'/>" +
                  std::string(with_acceleration || i < 6 ? "<command_interface name='acceleration'/>" : "") +
                  "<state_interface name='position'/><state_interface name='velocity'/></joint>";
  }
  return "<robot name='arm'>" + links + joints +
         "<ros2_control name='MujocoArm' type='system'><hardware><plugin>site_testbed_ros/MujocoArmSystem"
         "</plugin></hardware>" +
         controlled + "</ros2_control></robot>";
}

class ArmSystemTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    for (int i = 0; i < 6; ++i) {
      plant_.q[i] = 0.1 * (i + 1);
      plant_.qd[i] = 0.01 * (i + 1);
    }
    str::arm_link().read = [this] { return plant_; };
    str::arm_link().write = [this](const str::ArmLinkTarget & t) {
      written_ = t;
      ++writes_;
    };
    str::arm_link().joint_names = {"j1", "j2", "j3", "j4", "j5", "j6"};
  }
  void TearDown() override { str::arm_link() = {}; }

  hardware_interface::CallbackReturn init(bool with_acceleration = true)
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(urdf(with_acceleration)).at(0);
    const auto result = system_.on_init(params);
    if (result != hardware_interface::CallbackReturn::SUCCESS) return result;
    for (const auto & s : system_.on_export_state_interfaces()) states_[s->get_name()] = s;
    for (const auto & c : system_.on_export_command_interfaces()) commands_[c->get_name()] = c;
    return result;
  }
  double state(const std::string & name) { return states_.at(name)->get_optional<double>().value(); }
  double command(const std::string & name) { return commands_.at(name)->get_optional<double>().value(); }
  void set_command(const std::string & name, double v) { ASSERT_TRUE(commands_.at(name)->set_value(v)); }
  void activate_and_claim()
  {
    ASSERT_EQ(system_.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
    std::vector<std::string> all;
    for (const auto & [name, c] : commands_) all.push_back(name);
    ASSERT_EQ(system_.perform_command_mode_switch(all, {}), hardware_interface::return_type::OK);
  }

  str::MujocoArmSystem system_;
  str::ArmLinkState plant_;
  str::ArmLinkTarget written_;
  int writes_ = 0;
  std::map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states_;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands_;
  const rclcpp::Time t_{1, 0, RCL_ROS_TIME};
  const rclcpp::Duration dt_{0, 20000000};
};
}  // namespace

TEST_F(ArmSystemTest, ReadCopiesThePlantsArmState)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system_.read(t_, dt_), hardware_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(state("j1/position"), 0.1);
  EXPECT_DOUBLE_EQ(state("j6/position"), 0.6);
  EXPECT_DOUBLE_EQ(state("j3/velocity"), 0.03);
}

TEST_F(ArmSystemTest, ActivationHoldsTheCurrentPose)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system_.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  for (int i = 1; i <= 6; ++i) {
    const std::string j = "j" + std::to_string(i);
    EXPECT_DOUBLE_EQ(command(j + "/position"), 0.1 * i);
    EXPECT_DOUBLE_EQ(command(j + "/velocity"), 0.0);
    EXPECT_DOUBLE_EQ(command(j + "/acceleration"), 0.0);
  }
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  EXPECT_EQ(writes_, 0);  // no controller claims the joints yet: the plant keeps its own target
}

TEST_F(ArmSystemTest, WriteHandsTheJtcCommandToThePlant)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  for (int i = 1; i <= 6; ++i) {
    const std::string j = "j" + std::to_string(i);
    set_command(j + "/position", 1.0 + i);
    set_command(j + "/velocity", -0.5 * i);
    set_command(j + "/acceleration", 0.25 * i);
  }
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  ASSERT_EQ(writes_, 1);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(written_.q[i], 2.0 + i);
    EXPECT_DOUBLE_EQ(written_.v[i], -0.5 * (i + 1));
    EXPECT_DOUBLE_EQ(written_.a[i], 0.25 * (i + 1));
  }
}

TEST_F(ArmSystemTest, NaNCommandsHoldTheLastTarget)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j2/position", 1.5);
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  const str::ArmLinkTarget finite = written_;
  EXPECT_DOUBLE_EQ(finite.q[1], 1.5);
  set_command("j2/position", std::numeric_limits<double>::quiet_NaN());
  set_command("j4/velocity", std::numeric_limits<double>::infinity());
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  ASSERT_EQ(writes_, 2);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(written_.q[i], finite.q[i]);
    EXPECT_DOUBLE_EQ(written_.v[i], finite.v[i]);
    EXPECT_DOUBLE_EQ(written_.a[i], finite.a[i]);
  }
}

TEST_F(ArmSystemTest, RejectsAJointWithoutTheJtcsInterfaces)
{
  EXPECT_EQ(init(false), hardware_interface::CallbackReturn::ERROR);
}

TEST_F(ArmSystemTest, RefusesToStartWithoutAPlantInTheProcess)
{
  str::arm_link() = {};
  EXPECT_EQ(init(), hardware_interface::CallbackReturn::ERROR);
}

TEST_F(ArmSystemTest, StoppingTheClaimHoldsAtRestWhereTheArmWasSent)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j3/position", 1.25);
  set_command("j3/velocity", 0.4);
  set_command("j3/acceleration", 0.9);
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  ASSERT_EQ(writes_, 1);
  std::vector<std::string> all;
  for (const auto & [name, c] : commands_) all.push_back(name);
  ASSERT_EQ(system_.perform_command_mode_switch({}, all), hardware_interface::return_type::OK);  // the JTC stops
  ASSERT_EQ(writes_, 2);  // one hold: the last position, at rest
  EXPECT_DOUBLE_EQ(written_.q[2], 1.25);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(written_.v[i], 0.0);
    EXPECT_DOUBLE_EQ(written_.a[i], 0.0);
  }
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  EXPECT_EQ(writes_, 2);  // unclaimed: no more writes
}

TEST_F(ArmSystemTest, ANonFiniteCommandBeforeAnyFiniteOneWritesNothing)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j1/position", std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  EXPECT_EQ(writes_, 0);  // the plant keeps its own target
}

TEST_F(ArmSystemTest, RefusesJointsThatAreNotThePlantsInItsOrder)
{
  str::arm_link().joint_names = {"j2", "j1", "j3", "j4", "j5", "j6"};
  EXPECT_EQ(init(), hardware_interface::CallbackReturn::ERROR);
}

// A non-finite command while the arm moves, a deactivation and a fresh claim leave the arm
// at rest where it was sent, never with the last velocity and acceleration still in the servo's feedforward.
TEST_F(ArmSystemTest, ANonFiniteCommandWhileMovingHoldsAtRest)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j2/position", 1.5);
  set_command("j2/velocity", 0.4);
  set_command("j2/acceleration", 0.9);
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  set_command("j2/position", std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  ASSERT_EQ(writes_, 2);
  EXPECT_DOUBLE_EQ(written_.q[1], 1.5);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(written_.v[i], 0.0);
    EXPECT_DOUBLE_EQ(written_.a[i], 0.0);
  }
}

TEST_F(ArmSystemTest, DeactivationHoldsAtRest)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j4/position", 0.7);
  set_command("j4/velocity", -0.3);
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  ASSERT_EQ(system_.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(writes_, 2);
  EXPECT_DOUBLE_EQ(written_.q[3], 0.7);
  EXPECT_DOUBLE_EQ(written_.v[3], 0.0);
}

TEST_F(ArmSystemTest, AFreshClaimForgetsThePreviousTarget)
{
  ASSERT_EQ(init(), hardware_interface::CallbackReturn::SUCCESS);
  activate_and_claim();
  set_command("j1/position", 1.25);
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  std::vector<std::string> all;
  for (const auto & [name, c] : commands_) all.push_back(name);
  ASSERT_EQ(system_.perform_command_mode_switch({}, all), hardware_interface::return_type::OK);
  ASSERT_EQ(system_.perform_command_mode_switch(all, {}), hardware_interface::return_type::OK);  // a new controller
  const int before = writes_;
  set_command("j1/position", std::numeric_limits<double>::quiet_NaN());  // its first command non-finite
  ASSERT_EQ(system_.write(t_, dt_), hardware_interface::return_type::OK);
  EXPECT_EQ(writes_, before);  // not the previous controller's 1.25
}
