// The default realistic mode: the base stands on its wheels
// (free body, driven wheel hinges, ground friction), the arm's gains by the bandwidth rule with the URDF's passive terms.
#include <gtest/gtest.h>

#include <cmath>

#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

namespace tb = site_testbed;

namespace
{
// The default profile without delays: these tests check mechanisms
tb::RobotProfile profile()
{
  auto p = tb::load_profile(PROFILE_YAML);
  p.base_command_delay_s = p.arm_command_delay_s = p.base_state_delay_s = p.arm_state_delay_s = 0.0;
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

void run(tb::Plant & plant, double seconds, double v, double w, const tb::Vec6 & qd = tb::Vec6::Zero())
{
  for (int k = 0; k < static_cast<int>(std::lround(seconds / 0.02)); ++k) plant.step(twist(plant.state().t, v, w, qd), 0.02);
}
}  // namespace

TEST(PlantWheels, StandsStill)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 5.0, 0.0, 0.0);
  EXPECT_NEAR(plant.state().base.x, kYard.x, 0.001);
  EXPECT_NEAR(plant.state().base.y, kYard.y, 0.001);
  EXPECT_NEAR(plant.state().base.yaw, kYard.yaw, 0.001);
}

TEST(PlantWheels, DrivesStraight)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 4.0, 0.3, 0.0);
  EXPECT_NEAR(plant.state().v, 0.3, 0.009);
  EXPECT_NEAR(plant.state().base.y, kYard.y, 0.01);
  EXPECT_GT(plant.state().base.x, kYard.x + 0.8);
}

TEST(PlantWheels, TurnsInPlace)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 6.0, 0.0, 0.4);
  EXPECT_GT(plant.state().omega, 0.25);
  EXPECT_LT(std::abs(plant.state().v), 0.03);
}

TEST(PlantWheels, StopsWithinTheDecelerationLimit)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 3.0, 0.3, 0.0);
  run(plant, 0.3 / p.base_limits.decel + 0.2, 0.0, 0.0);
  EXPECT_LT(std::abs(plant.state().v), 0.01);
}

TEST(PlantWheels, WheelGroundContactIsNotACollision)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 0.5, 0.0, 0.0);
  ASSERT_GT(plant.data()->ncon, 0);  // the wheels stand on the ground
  EXPECT_TRUE(plant.ground_truth().contacts.empty());
}

TEST(PlantWheels, ReportsPoseAndTwistFromTheFreeBase)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  const tb::Pose2 start{-5.0, -5.5, 0.5};
  plant.reset({}, start, p.poses.at("carry"), 1);
  EXPECT_NEAR(plant.state().base.yaw, 0.5, 1e-9);
  run(plant, 3.0, 0.3, 0.0);
  const double dx = plant.state().base.x - start.x, dy = plant.state().base.y - start.y;
  EXPECT_NEAR(std::atan2(dy, dx), 0.5, 0.02);  // it drove along its heading
  EXPECT_NEAR(plant.state().v, 0.3, 0.009);    // in the body frame
}

TEST(PlantWheels, IdealModeStaysPlanar)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  EXPECT_GE(mj_name2id(plant.model(), mjOBJ_JOINT, "base_x"), 0);
  EXPECT_LT(mj_name2id(plant.model(), mjOBJ_JOINT, "base_free"), 0);
}

TEST(ArmGains, FromTheBandwidthRule)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  // the joint-space inertia's diagonal at the rule's pose, armature included
  const mjModel * m = plant.model();
  mjData * d = mj_makeData(m);
  for (int i = 0; i < 6; ++i) d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, p.arm_joints[i].c_str())]] = p.poses.at(p.gain_rule.pose)(i);
  mj_fwdPosition(m, d);
  std::vector<mjtNum> M(static_cast<size_t>(m->nv) * m->nv);
  mj_fullM(m, d, M.data());
  const double w = 2.0 * M_PI * p.gain_rule.bandwidth_hz;
  for (int i = 0; i < 6; ++i) {
    const int dof = m->jnt_dofadr[mj_name2id(m, mjOBJ_JOINT, p.arm_joints[i].c_str())];
    const double inertia = M[static_cast<size_t>(dof) * m->nv + dof];
    EXPECT_NEAR(plant.profile().kp(i), inertia * w * w, 1e-6 * inertia * w * w) << p.arm_joints[i];
    EXPECT_NEAR(plant.profile().kd(i), 2.0 * p.gain_rule.zeta * inertia * w, 1e-6 * inertia * w) << p.arm_joints[i];
    const int a = mj_name2id(m, mjOBJ_ACTUATOR, ("servo/" + p.arm_joints[i]).c_str());
    EXPECT_DOUBLE_EQ(m->actuator_gainprm[a * mjNGAIN], plant.profile().kp(i));
  }
  mj_deleteData(d);
}

TEST(PlantWheels, ArmHoldsAndTracksWithTheUrdfFriction)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  run(plant, 2.0, 0.0, 0.0);
  EXPECT_LT((plant.state().q - plant.state().q_ref).cwiseAbs().maxCoeff(), 0.002);  // holds carry
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(0) = 0.3;
  double worst = 0.0;
  for (int k = 0; k < 50; ++k) {
    plant.step(twist(plant.state().t, 0.0, 0.0, qd), 0.02);
    worst = std::max(worst, std::abs(plant.state().q(0) - plant.state().q_ref(0)));
  }
  EXPECT_LT(worst, 0.01);  // tracks a 0.3 rad/s pan ramp
}

TEST(PlantWheels, FollowsTheAccelerationLimit)
{
  // the base follows the limiter's ramp (0.5 m/s^2 to 0.3 m/s) within 0.02 m/s: a wheel loop stiffer than MuJoCo's soft
  // contact overshoots it (the wheel loop's kv is the stiffest that doesn't)
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  double worst = 0.0;
  for (int k = 0; k < 75; ++k) {
    plant.step(twist(plant.state().t, 0.3, 0.0), 0.02);
    worst = std::max(worst, std::abs(plant.state().v - std::min(0.3, plant.state().t * p.base_limits.accel)));
  }
  EXPECT_LT(worst, 0.02);
}

// The watchdog, delays and limits on the wheels base (the planar tests do not cover it)
TEST(PlantWheels, StaleCommandRampsToZero)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  const auto once = twist(0.0, 0.3, 0.0);  // sent once, never renewed
  for (int k = 0; k < 25; ++k) plant.step(once, 0.02);
  EXPECT_GT(plant.state().v, 0.2);
  for (int k = 0; k < 50; ++k) plant.step(once, 0.02);  // stale since 0.5 s: braked to a stop
  EXPECT_NEAR(plant.state().v, 0.0, 0.01);
}

TEST(PlantWheels, ArmStaysWithinItsLimitsAndFinite)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  plant.reset({}, kYard, p.poses.at("carry"), 1);
  tb::Vec6 qd = tb::Vec6::Zero();
  qd(1) = 1.0;  // the reference runs a radian past the shoulder lift's 1.745 rad limit
  run(plant, 3.0, 0.0, 0.0, qd);
  const mjData * d = plant.data();
  for (int i = 0; i < plant.model()->nq; ++i) ASSERT_TRUE(std::isfinite(d->qpos[i]));
  EXPECT_LE(plant.true_state().q(1), 1.74532925199 + 0.05);
}

TEST(PlantWheels, MoverWaitsForTheRobot)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  tb::ScenarioSetup s;
  s.name = "blocked";
  tb::MoverSpec mover;
  mover.name = "worker";
  mover.start = {-4.0, -3.0};
  mover.end = {-4.0, -9.0};
  mover.size = {0.5, 0.5, 1.8};
  mover.speed_mps = 0.8;
  mover.trigger_distance_m = 5.0;
  s.movers.push_back(mover);
  plant.reset(s, {-4.0, -5.5, 0.0}, p.poses.at("carry"), 1);
  run(plant, 5.0, 0.0, 0.0);
  const double gap = plant.mover_robot_distance("worker");
  EXPECT_GE(gap, tb::kMoverStandOffM - 1e-9);
  EXPECT_LE(gap, tb::kMoverStandOffM + 0.8 * 0.002 + 1e-9);
  EXPECT_LT(plant.mover_status().front().walked, 2.5);
}

TEST(PlantWheels, AWheelTouchingABoxIsAContact)
{
  // the contact filter drops only wheel-ground contacts: a wheel against an obstacle is reported
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
  tb::ScenarioSetup s;
  s.name = "kerb";
  s.boxes.push_back({"kerb", {kYard.x + 0.3, kYard.y + 0.355 + 0.1, 0.04}, {0.2, 0.2, 0.08}, 0.0});  // 1 cm into the wheel
  plant.reset(s, kYard, p.poses.at("carry"), 1);
  plant.step(twist(0.0, 0.0, 0.0), 0.02);
  bool wheel = false;
  for (const auto & c : plant.ground_truth().contacts)
    wheel = wheel || (c.robot_geom == "robot/front_left_wheel_collision" && c.other_geom == "scenario/kerb");
  EXPECT_TRUE(wheel);
}

TEST(ArmGains, IncludeTheArmature)
{
  // kp = I w^2 with I the inertia's diagonal armature included: one more unit of armature adds w^2 to kp
  auto p = profile();
  tb::Plant a(p, SITE_MODEL, tb::PlantMode::Realistic);
  a.reset({}, kYard, p.poses.at("carry"), 1);
  p.armature(0) += 1.0;
  tb::Plant b(p, SITE_MODEL, tb::PlantMode::Realistic);
  b.reset({}, kYard, p.poses.at("carry"), 1);
  const double w = 2.0 * M_PI * p.gain_rule.bandwidth_hz;
  EXPECT_NEAR(b.profile().kp(0) - a.profile().kp(0), w * w, 1e-6 * w * w);
}

TEST(ArmServoWheels, FrictionFeedforwardCarriesAConstantVelocity)
{
  // the URDF's damping and friction, compensated by the motion feedforward: a constant-velocity move tracks closer
  double err[2];
  for (const bool ff : {false, true}) {
    auto p = profile();
    p.damping(0) = 200.0;  // exaggerated, so the passive term (200 x 0.3 / kp) dominates the 2 ms sampling offset (0.6 mrad)
    p.motion_ff = ff;
    tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Realistic);
    plant.reset({}, kYard, p.poses.at("carry"), 1);
    tb::Vec6 qd = tb::Vec6::Zero();
    qd(0) = 0.3;
    run(plant, 1.5, 0.0, 0.0, qd);
    err[ff] = std::abs(plant.true_state().q(0) - plant.true_state().q_ref(0));
  }
  EXPECT_LT(err[1], 0.5 * err[0]);
}

// Repeatable runs: the same scenario, seed and commands give bit-equal states and scans, on the wheels base, with a
// worker walking and the lidar on.
TEST(PlantWheels, SameSeedSameRunWithAWorkerAndTheLidar)
{
  const auto p = profile();
  const tb::Scenario s = tb::ScenarioCatalog().get("v2_worker_crossing_nav");
  tb::Plant a(p, tb::site_model_path(s), tb::PlantMode::Realistic), b(p, tb::site_model_path(s), tb::PlantMode::Realistic);
  for (tb::Plant * plant : {&a, &b}) {
    plant->reset(tb::to_setup(s), s.start, tb::start_joints(s, p), 7);
    plant->enable_lidar();
  }
  tb::PlantCommand command;
  command.v = 0.6;
  int scans = 0;
  for (int k = 0; k < 300; ++k) {  // 6 s: the robot comes within the worker's trigger distance after about 4.5 s
    command.stamp = a.state().t;
    const tb::PlantState & sa = a.step(command, 0.02);
    const tb::PlantState & sb = b.step(command, 0.02);
    ASSERT_EQ(sa.base.x, sb.base.x) << k;
    ASSERT_EQ(sa.base.y, sb.base.y) << k;
    ASSERT_EQ(sa.q, sb.q) << k;
    while (auto scan_a = a.scan()) {
      const auto scan_b = b.scan();
      ASSERT_TRUE(scan_b.has_value());
      ASSERT_EQ(scan_a->points, scan_b->points);
      ASSERT_EQ(scan_a->geom, scan_b->geom);
      ++scans;
    }
  }
  EXPECT_GE(scans, 55);
  EXPECT_EQ(a.mover_status().front().position, b.mover_status().front().position);
  EXPECT_TRUE(a.mover_status().front().triggered);
}
