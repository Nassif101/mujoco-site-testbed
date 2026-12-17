// The plant in realistic mode on the planar base: the base through the skid-steer limiter on a force-limited planar
// velocity servo, the arm through the JTC sampler and the servos with MuJoCo's feedforward,
// command and state delays, physical contacts.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "site_testbed/plant.hpp"

namespace tb = site_testbed;

namespace
{
// The planar test profile with its calibrated base and delays neutralized (identity skid map, no lag, no delays): these
// tests check mechanisms, not the calibration.
tb::RobotProfile profile()
{
  auto p = tb::load_profile(PLANAR_PROFILE_YAML);
  p.skid_share = {0.0};
  p.skid_v = {1.0};
  p.skid_w = {1.0};
  p.skid_w_in_place = 1.0;
  p.base_lag_s.setZero();
  p.base_slip.setOnes();
  p.base_command_delay_s = 0.0;
  p.arm_command_delay_s = 0.0;
  p.base_state_delay_s = 0.0;
  p.arm_state_delay_s = 0.0;
  p.kp << 2000.0, 6000.0, 3500.0, 500.0, 650.0, 300.0;  // fixed drives, not calibrated gains
  p.kd << 240.0, 360.0, 180.0, 40.0, 35.0, 28.0;
  return p;
}
const tb::Pose2 kYard{-5.0, -5.5, 0.0};

tb::PlantCommand twist(double t, double v, double w, const tb::Vec6 & qd = tb::Vec6::Zero())
{
  tb::PlantCommand c;
  c.stamp = t;
  c.v = v;
  c.omega = w;
  c.arm.joint_velocity = qd;
  return c;
}

double true_x(const tb::Plant & plant) { return plant.data()->qpos[plant.model()->jnt_qposadr[mj_name2id(plant.model(), mjOBJ_JOINT, "base_x")]]; }
}  // namespace

TEST(PlantRealistic, DriveReachesTheCommandedSpeed)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  for (int k = 0; k < 100; ++k) plant.step(twist(plant.state().t, 0.3, 0.0), 0.02);  // 2 s
  EXPECT_NEAR(plant.state().v, 0.3, 0.01);
  EXPECT_NEAR(plant.state().omega, 0.0, 0.01);
  EXPECT_NEAR(plant.state().base.y, kYard.y, 0.01);  // no sideslip
}

TEST(PlantRealistic, TheCalibratedProfileRunsAndReachesItsSpeed)
{
  // the calibrated profile itself: straight driving settles at its skid map's straight factor
  const auto p = tb::load_profile(PLANAR_PROFILE_YAML);  // the calibrated profile itself
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  for (int k = 0; k < 150; ++k) plant.step(twist(plant.state().t, 0.3, 0.0), 0.02);
  EXPECT_NEAR(plant.state().v, 0.3 * p.skid_v.front(), 0.01);
  EXPECT_LT((plant.state().q - p.poses.at("carry")).cwiseAbs().maxCoeff(), 3e-3);
}

TEST(PlantRealistic, CommandDelayShiftsTheResponse)
{
  double start[2];
  for (const double delay : {0.0, 0.04}) {
    auto p = profile();
    p.base_command_delay_s = delay;
    tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
    plant.reset({}, kYard, p.poses.at("carry"), 1);
    start[delay > 0.0] = -1.0;
    for (int k = 0; k < 100 && start[delay > 0.0] < 0.0; ++k) {
      plant.step(twist(plant.state().t, 0.3, 0.0), 0.002);
      if (true_x(plant) > kYard.x + 1e-6) start[delay > 0.0] = plant.state().t;
    }
  }
  EXPECT_NEAR(start[1] - start[0], 0.04, 0.002 + 1e-9);
}

TEST(PlantRealistic, StateDelayShiftsTheReportedState)
{
  auto p = profile();
  p.base_state_delay_s = 0.04;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  std::vector<double> truth;
  for (int k = 0; k < 400; ++k) {
    plant.step(twist(plant.state().t, 0.3, 0.0), 0.002);
    truth.push_back(true_x(plant));
  }
  // the report at step k is the truth at step k - 20 (0.04 s)
  EXPECT_DOUBLE_EQ(plant.state().base.x, truth[truth.size() - 21]);
}

TEST(PlantRealistic, ArmHoldsItsPoseAtRest)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  for (int k = 0; k < 100; ++k) plant.step(twist(plant.state().t, 0.0, 0.0), 0.02);
  EXPECT_LT((plant.state().q - p.poses.at("carry")).cwiseAbs().maxCoeff(), 2e-3);
}

TEST(PlantRealistic, FeedforwardSwitchesOff)
{
  double sag[2];
  for (const bool ff : {true, false}) {
    auto p = profile();
    p.gravity_ff = ff;
    p.motion_ff = ff;
    tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
    plant.reset({}, kYard, p.poses.at("carry"), 1);
    for (int k = 0; k < 100; ++k) plant.step(twist(plant.state().t, 0.0, 0.0), 0.02);
    sag[ff] = (plant.state().q - p.poses.at("carry")).cwiseAbs().maxCoeff();
  }
  EXPECT_GT(sag[0], 2.0 * sag[1]);
}

TEST(PlantRealistic, ArmFollowsAStream)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::PlantCommand c = twist(0.0, 0.0, 0.0);
  c.arm.joint_velocity.reset();
  c.arm.start_time = 0.0;
  const tb::Vec6 q0 = p.poses.at("carry");
  tb::Vec6 q1 = q0;
  q1(0) += 0.5;  // the pan 0.5 rad in 1 s, from rest to rest
  c.arm.points = {{0.0, q0, tb::Vec6::Zero()}, {1.0, q1, tb::Vec6::Zero()}};
  for (int k = 0; k < 100; ++k) plant.step(c, 0.02);  // 2 s: the move and a second at rest
  EXPECT_NEAR(plant.state().q(0), q1(0), 2e-3);
}

TEST(PlantRealistic, SideslipUnderArmSwingIsSmall)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  for (int k = 0; k < 150; ++k) {  // the pan swings at full speed while the base is told to stand
    tb::Vec6 qd = tb::Vec6::Zero();
    qd(0) = (k / 25) % 2 ? -1.5 : 1.5;
    plant.step(twist(plant.state().t, 0.0, 0.0, qd), 0.02);
  }
  EXPECT_LT(std::hypot(plant.state().base.x - kYard.x, plant.state().base.y - kYard.y), 0.02);
}

TEST(PlantRealistic, ContactsPushBack)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  tb::ScenarioSetup s;
  s.name = "wall";
  s.boxes.push_back({"wall", Eigen::Vector3d(-4.2, -5.5, 0.2), Eigen::Vector3d(0.2, 4.0, 0.4), 0.0});  // face at x -4.3
  plant.reset(s, kYard, p.poses.at("home"), 1);
  for (int k = 0; k < 200; ++k) plant.step(twist(plant.state().t, 0.3, 0.0), 0.02);  // 4 s at 0.3 m/s into the wall
  EXPECT_LT(plant.state().base.x, -4.3 - 0.425 + 0.03);  // the chassis front (x + 0.425) stops at the wall
  EXPECT_FALSE(plant.ground_truth().contacts.empty());
}

TEST(PlantRealistic, SameSeedSameRun)
{
  const auto p = profile();
  tb::Plant a(p, SITE_MODEL, tb::PlantMode::Realistic), b(p, SITE_MODEL, tb::PlantMode::Realistic);
  a.reset({}, kYard, p.poses.at("carry"), 9);
  b.reset({}, kYard, p.poses.at("carry"), 9);
  tb::Vec6 qd;
  qd << 0.2, -0.1, 0.2, 0.0, 0.1, -0.2;
  for (int k = 0; k < 250; ++k) {
    const auto c = twist(a.state().t, 0.2 + 0.1 * std::sin(0.02 * k), 0.3 * std::cos(0.03 * k), qd * std::sin(0.05 * k));
    a.step(c, 0.02);
    b.step(c, 0.02);
  }
  EXPECT_EQ(std::memcmp(a.data()->qpos, b.data()->qpos, sizeof(mjtNum) * a.model()->nq), 0);
  EXPECT_EQ(std::memcmp(a.data()->qvel, b.data()->qvel, sizeof(mjtNum) * a.model()->nv), 0);
}

TEST(PlantRealistic, StaleCommandRampsToZero)
{
  // a command sent once (stamp 0) and not renewed: after the 0.5 s watchdog the base brakes to a stop
  auto p = profile();
  p.base_command_delay_s = 0.0;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  const auto once = twist(0.0, 0.3, 0.0);
  for (int k = 0; k < 25; ++k) plant.step(once, 0.02);  // 0.5 s: driving
  EXPECT_GT(plant.state().v, 0.2);
  for (int k = 0; k < 50; ++k) plant.step(once, 0.02);  // 1.5 s: stale since 0.5 s, braked at 0.8 m/s^2
  EXPECT_NEAR(plant.state().v, 0.0, 0.01);
}

TEST(PlantRealistic, StateDelayIsQuantizedToThePhysicsStep)
{
  // a 30 ms state delay read at the closed loop's 20 ms step: the truth 30 ms ago, not 40
  auto p = profile();
  p.base_state_delay_s = 0.03;
  tb::Plant coarse(p, SITE_MODEL, tb::PlantMode::Realistic), fine(p, SITE_MODEL, tb::PlantMode::Realistic);
  coarse.reset({}, kYard, p.poses.at("carry"), 1);
  fine.reset({}, kYard, p.poses.at("carry"), 1);
  std::vector<double> truth{true_x(fine)};
  for (int k = 0; k < 500; ++k) {
    fine.step(twist(0.0, 0.3, 0.0), 0.002);
    truth.push_back(true_x(fine));
  }
  for (int k = 0; k < 50; ++k) coarse.step(twist(0.0, 0.3, 0.0), 0.02);
  EXPECT_DOUBLE_EQ(coarse.state().base.x, truth[500 - 15]);  // 1.0 s - 0.03 s
}

TEST(PlantRealistic, ReportsTheStartUntilTheStateDelayElapses)
{
  auto p = profile();
  p.base_state_delay_s = 0.04;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  plant.step(twist(0.0, 0.3, 0.0), 0.02);
  EXPECT_DOUBLE_EQ(plant.state().t, 0.02);  // the time it is reported
  EXPECT_EQ(plant.state().base.x, kYard.x);
}

TEST(PlantRealistic, BaseAndArmStatesHaveTheirOwnDelays)
{
  // odometry and joint states reach the driver through different paths
  auto p = profile();
  p.base_state_delay_s = 0.0;
  p.arm_state_delay_s = 0.04;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(0) = 0.5;
  std::vector<double> pan;
  for (int k = 0; k < 300; ++k) {
    plant.step(twist(plant.state().t, 0.3, 0.0, qd), 0.002);
    pan.push_back(plant.data()->qpos[plant.model()->jnt_qposadr[mj_name2id(plant.model(), mjOBJ_JOINT, "shoulder_pan_joint")]]);
  }
  EXPECT_DOUBLE_EQ(plant.state().base.x, true_x(plant));        // the base now
  EXPECT_DOUBLE_EQ(plant.state().q(0), pan[pan.size() - 21]);   // the arm 40 ms ago
}

TEST(PlantRealistic, ArmAndBaseDelaysAreSeparate)
{
  auto p = profile();
  p.base_command_delay_s = 0.02;
  p.arm_command_delay_s = 0.06;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(0) = 1.0;
  double base_start = -1, arm_start = -1;
  const double q0 = plant.state().q(0);
  for (int k = 0; k < 60; ++k) {
    plant.step(twist(plant.state().t, 0.3, 0.0, qd), 0.002);
    if (base_start < 0 && true_x(plant) > kYard.x + 1e-6) base_start = plant.state().t;
    if (arm_start < 0 && plant.state().q(0) > q0 + 1e-6) arm_start = plant.state().t;
  }
  EXPECT_NEAR(base_start, 0.02 + 0.002, 0.0021);
  EXPECT_NEAR(arm_start, 0.06 + 0.002, 0.0041);  // the servo's first response
}

TEST(PlantRealistic, NoPushAgainstAJointLimit)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(1) = 1.0;  // the shoulder lift into its 1.745 rad limit and held there by the command
  for (int k = 0; k < 150; ++k) plant.step(twist(plant.state().t, 0.0, 0.0, qd), 0.02);
  const int a = mj_name2id(plant.model(), mjOBJ_ACTUATOR, "servo/shoulder_lift_joint");
  // a velocity target past the limit would add kd * 1 rad/s = 360 N m (capped at 160): only the hold torque remains
  EXPECT_LT(std::abs(plant.data()->actuator_force[a]), 120.0);
}

TEST(PlantRealistic, TheReferenceIsNotDelayedLikeTheJoints)
{
  // the controller's own reference is current; only the measured joints arrive after the state delay (a JTC
  // compares its reference with joint states that came through the transport)
  auto p = profile();
  p.arm_state_delay_s = 0.04;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(0) = 0.5;
  for (int k = 0; k < 50; ++k) plant.step(twist(plant.state().t, 0.0, 0.0, qd), 0.02);  // 1 s
  const double start = p.poses.at("carry")(0);
  EXPECT_NEAR(plant.state().q_ref(0), start + 0.5 * 1.0, 0.002);  // now
  EXPECT_LT(plant.state().q(0), plant.state().q_ref(0) - 0.5 * 0.03);                        // 40 ms behind and more
}

TEST(PlantRealistic, TheJtcSamplesOnReceiptAndItsOutputCrossesTheTransport)
{
  // the JTC runs on the ROS side: it samples the stream when it arrives, and only its output reaches the drives after
  // the command delay, so the reported reference leads the joints by the command delay
  auto p = profile();
  p.arm_command_delay_s = 0.06;
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(0) = 0.5;
  for (int k = 0; k < 50; ++k) plant.step(twist(plant.state().t, 0.0, 0.0, qd), 0.02);  // 1 s
  const double start = p.poses.at("carry")(0);
  EXPECT_NEAR(plant.state().q_ref(0), start + 0.5 * 1.0, 0.002);       // integrated from receipt
  EXPECT_LT(plant.state().q(0), plant.state().q_ref(0) - 0.5 * 0.05);  // the drives 60 ms behind and more
}

// The ROS bridge's arm input: a direct joint target (the real JTC's command through the ros2_control
// plugin) is the servo's target and the reference, without the plant's own JTC sampler.
TEST(PlantRealistic, RealisticModeFollowsADirectJointTarget)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  const tb::Vec6 q0 = p.poses.at("carry");
  plant.reset({}, kYard, q0, 1);
  tb::Vec6 q1 = q0;
  q1(1) += 0.1;  // the shoulder lift
  tb::PlantCommand c = twist(0.0, 0.0, 0.0);
  c.arm.joint_velocity.reset();
  c.arm.target = tb::JointTarget{q1, tb::Vec6::Zero(), tb::Vec6::Zero()};
  plant.step(c, 0.02);
  EXPECT_EQ(plant.state().q_ref, q1);
  for (int k = 1; k < 25; ++k) plant.step(c, 0.02);  // 0.5 s
  EXPECT_LT((plant.state().q - q1).cwiseAbs().maxCoeff(), 0.02);
}

TEST(PlantRealistic, RealisticModeRefusesAVelocityAndATargetTogether)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::PlantCommand c = twist(0.0, 0.0, 0.0);  // joint velocities zero
  c.arm.target = tb::JointTarget{p.poses.at("carry"), tb::Vec6::Zero(), tb::Vec6::Zero()};
  EXPECT_THROW(plant.step(c, 0.02), std::invalid_argument);
}

TEST(PlantRealistic, RealisticModeRefusesAStreamAndATargetTogetherOrANonFiniteTarget)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::PlantCommand c = twist(0.0, 0.0, 0.0);
  c.arm.joint_velocity.reset();
  c.arm.target = tb::JointTarget{p.poses.at("carry"), tb::Vec6::Zero(), tb::Vec6::Zero()};
  c.arm.points = {{0.0, p.poses.at("carry"), tb::Vec6::Zero()}};
  EXPECT_THROW(plant.step(c, 0.02), std::invalid_argument);  // a stream and a target
  c.arm.points.clear();
  c.arm.target->v(2) = std::nan("");
  EXPECT_THROW(plant.step(c, 0.02), std::invalid_argument);  // a non-finite target
}

TEST(PlantRealistic, IdealModeRefusesAJointTarget)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::PlantCommand c = twist(0.0, 0.0, 0.0);
  c.arm.target = tb::JointTarget{p.poses.at("carry"), tb::Vec6::Zero(), tb::Vec6::Zero()};
  EXPECT_THROW(plant.step(c, 0.02), std::invalid_argument);
}
