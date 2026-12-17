// The realistic arm: the streamed reference sampled as the JTC samples it (cubic Hermite,
// at the controller rate, held between samples, realized acceleration capped), and the servo's control with MuJoCo's
// feedforward.
#include <gtest/gtest.h>

#include "site_testbed/arm_servo.hpp"
#include "site_testbed/model_builder.hpp"

namespace tb = site_testbed;

namespace
{

tb::ArmReference stream()
{
  tb::ArmReference r;
  r.start_time = 1.0;
  tb::Vec6 q0 = tb::Vec6::Zero(), q1 = tb::Vec6::Constant(0.2), q2 = tb::Vec6::Constant(0.3);
  r.points = {{0.0, q0, tb::Vec6::Constant(0.5)}, {0.4, q1, tb::Vec6::Constant(0.25)}, {1.0, q2, tb::Vec6::Zero()}};
  return r;
}
}  // namespace

TEST(StreamSampler, HermiteBetweenPointsAndHeldAfter)
{
  const auto r = stream();
  tb::Vec6 q, v;
  tb::sample_stream(r, tb::Vec6::Zero(), 1.0, q, v);
  EXPECT_NEAR(q(0), 0.0, 1e-12);
  EXPECT_NEAR(v(0), 0.5, 1e-12);
  tb::sample_stream(r, tb::Vec6::Zero(), 1.4, q, v);
  EXPECT_NEAR(q(0), 0.2, 1e-12);
  EXPECT_NEAR(v(0), 0.25, 1e-12);
  tb::sample_stream(r, tb::Vec6::Zero(), 5.0, q, v);  // after the last point: at rest there
  EXPECT_NEAR(q(0), 0.3, 1e-12);
  EXPECT_EQ(v(0), 0.0);
  tb::sample_stream(r, tb::Vec6::Constant(0.7), 0.5, q, v);  // before the start: the first point
  EXPECT_NEAR(q(0), 0.0, 1e-12);
}

TEST(StreamSampler, EmptyStreamHolds)
{
  tb::ArmReference r;
  tb::Vec6 q, v;
  tb::sample_stream(r, tb::Vec6::Constant(0.4), 2.0, q, v);
  EXPECT_EQ(q, tb::Vec6::Constant(0.4));
  EXPECT_EQ(v, tb::Vec6::Zero());
}

TEST(JtcSampler, HoldsBetweenTicksAndCapsTheAcceleration)
{
  tb::JtcSampler jtc(50.0, tb::Vec6::Constant(4.0));
  jtc.reset(tb::Vec6::Zero());
  tb::ArmReference r;
  r.points = {{0.0, tb::Vec6::Zero(), tb::Vec6::Zero()}, {0.02, tb::Vec6::Constant(0.01), tb::Vec6::Constant(1.0)}};
  const auto a = jtc.sample(r, 0.0, tb::Vec6::Zero());
  EXPECT_EQ(a.q, tb::Vec6::Zero());
  const auto b = jtc.sample(r, 0.01, tb::Vec6::Zero());  // between ticks: the tick at 0 holds
  EXPECT_EQ(b.q, a.q);
  const auto c = jtc.sample(r, 0.02, tb::Vec6::Zero());  // the tick at 0.02: velocity 1.0, realized acceleration 50 rad/s^2 capped at 4
  EXPECT_NEAR(c.v(0), 1.0, 1e-12);
  EXPECT_NEAR(c.a(0), 4.0, 1e-12);
}

TEST(JtcSampler, CapsPerJointAndZeroesAStillCommand)
{
  tb::Vec6 caps;
  caps << 2.0, 1.5, 2.0, 3.0, 3.0, 4.0;  // the profile's ff_accel_limit
  tb::JtcSampler jtc(50.0, caps);
  jtc.reset(tb::Vec6::Zero());
  tb::ArmReference r;
  r.points = {{0.0, tb::Vec6::Zero(), tb::Vec6::Zero()}, {0.02, tb::Vec6::Constant(0.01), tb::Vec6::Constant(1.0)},
              {0.04, tb::Vec6::Constant(0.02), tb::Vec6::Zero()}};
  jtc.sample(r, 0.0, tb::Vec6::Zero());
  const auto up = jtc.sample(r, 0.02, tb::Vec6::Zero());
  for (int i = 0; i < 6; ++i) EXPECT_NEAR(up.a(i), caps(i), 1e-12) << i;
  const auto still = jtc.sample(r, 0.04, tb::Vec6::Zero());  // every velocity zero: no acceleration
  EXPECT_EQ(still.a, tb::Vec6::Zero());
}

TEST(JtcSampler, AnEmptyStreamHoldsWhereTheArmWasCommanded)
{
  tb::JtcSampler jtc(50.0, tb::Vec6::Constant(4.0));
  jtc.reset(tb::Vec6::Zero());
  const auto s = jtc.sample(tb::ArmReference{}, 0.0, tb::Vec6::Constant(0.3));
  EXPECT_EQ(s.q, tb::Vec6::Constant(0.3));
}

class ArmServoTest : public ::testing::Test
{
protected:
  tb::RobotProfile p = tb::load_profile(PLANAR_PROFILE_YAML);
  mjModel * m = tb::build_model(p, SITE_MODEL, {});
  mjData * d = mj_makeData(m);
  void TearDown() override
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
};

TEST_F(ArmServoTest, GravityFeedforwardHoldsCarry)
{
  // with Kp at 10 % of the profile the static sag is large without feedforward, small with it
  auto weak = p;
  weak.kp *= 0.1;
  weak.kd *= 0.1;
  mjModel * mw = tb::build_model(weak, SITE_MODEL, {});
  for (const bool ff : {false, true}) {
    mjData * dw = mj_makeData(mw);
    tb::ArmServo servo(mw, weak, ff, false);
    const tb::Vec6 q_r = p.poses.at("carry");
    for (int i = 0; i < 6; ++i) dw->qpos[servo.qadr(i)] = q_r(i);
    for (int k = 0; k < 1000; ++k) {  // 2 s
      servo.apply(dw, {q_r, tb::Vec6::Zero(), tb::Vec6::Zero()}, {});
      mj_step(mw, dw);
    }
    double sag = 0.0;
    for (int i = 0; i < 6; ++i) sag = std::max(sag, std::abs(dw->qpos[servo.qadr(i)] - q_r(i)));
    if (ff) EXPECT_LT(sag, 1e-3);
    else EXPECT_GT(sag, 5e-3);
    mj_deleteData(dw);
  }
  mj_deleteModel(mw);
}

TEST_F(ArmServoTest, ClampsToEffortAndLimits)
{
  tb::ArmServo servo(m, p, true, true);
  tb::Vec6 q_r = p.poses.at("carry");
  q_r(1) = 2.75;  // a radian beyond the shoulder lift's 1.745 rad limit
  for (int k = 0; k < 1000; ++k) {
    servo.apply(d, {q_r, tb::Vec6::Zero(), tb::Vec6::Zero()}, {});
    mj_step(m, d);
  }
  const int a = mj_name2id(m, mjOBJ_ACTUATOR, "servo/shoulder_lift_joint");
  EXPECT_LE(std::abs(d->actuator_force[a]), 160.0 + 1e-9);
  for (int i = 0; i < m->nq; ++i) ASSERT_TRUE(std::isfinite(d->qpos[i]));
  EXPECT_LE(d->qpos[servo.qadr(1)], 1.74532925199 + 0.05);
}

TEST_F(ArmServoTest, TracksAMovingReferenceBetterWithMotionFeedforward)
{
  double err[2];
  for (const bool motion : {false, true}) {
    mjData * dd = mj_makeData(m);
    tb::ArmServo servo(m, p, true, motion);
    const tb::Vec6 c = p.poses.at("carry");
    for (int i = 0; i < 6; ++i) dd->qpos[servo.qadr(i)] = c(i);
    double worst = 0.0;
    for (int k = 0; k < 1000; ++k) {  // the pan swings at 1 rad/s amplitude, 0.5 Hz
      const double t = 0.002 * k, w = M_PI;
      tb::Vec6 q = c, v = tb::Vec6::Zero(), acc = tb::Vec6::Zero();
      q(0) += std::sin(w * t) / w;
      v(0) = std::cos(w * t);
      acc(0) = -w * std::sin(w * t);
      servo.apply(dd, {q, v, acc}, {});
      mj_step(m, dd);
      if (k > 250) worst = std::max(worst, std::abs(dd->qpos[servo.qadr(0)] - (c(0) + std::sin(w * (t + 0.002)) / w)));
    }
    err[motion] = worst;
    mj_deleteData(dd);
  }
  EXPECT_LT(err[1], err[0]);
}

TEST_F(ArmServoTest, FeedforwardIncludesTheBaseMotion)
{
  // the motion feedforward carries the base's reference motion: a yaw acceleration
  // asks the pan for the arm's inertia times it
  tb::ArmServo servo(m, p, true, true);
  const tb::Vec6 q = p.poses.at("carry");
  for (int i = 0; i < 6; ++i) d->qpos[servo.qadr(i)] = q(i);
  servo.apply(d, {q, tb::Vec6::Zero(), tb::Vec6::Zero()}, {});
  const int pan = mj_name2id(m, mjOBJ_ACTUATOR, "servo/shoulder_pan_joint");
  const double still = d->ctrl[pan];
  tb::BaseMotion turning;
  turning.yaw_acceleration = 1.2;
  servo.apply(d, {q, tb::Vec6::Zero(), tb::Vec6::Zero()}, turning);
  EXPECT_GT((d->ctrl[pan] - still) * p.kp(0), 1.0);  // more than 1 N m
}

// A real JTC's command into the plant is limited as the plant's own JTC model
// limits its samples: the feedforward acceleration capped per joint and zero for a still command, the position within
// the joint limits.
TEST(LimitedTarget, CapsTheAccelerationAndClampsThePosition)
{
  tb::Vec6 lo = tb::Vec6::Constant(-1.0), hi = tb::Vec6::Constant(1.0), cap = tb::Vec6::Constant(4.0);
  tb::JointTarget t;
  t.q << 0.5, 2.0, -3.0, 0.0, 0.0, 0.0;
  t.v = tb::Vec6::Constant(0.2);
  t.a << 10.0, -10.0, 1.0, 0.0, 0.0, 0.0;
  const tb::ArmTarget r = tb::limited_target(t, cap, lo, hi);
  EXPECT_DOUBLE_EQ(r.q(0), 0.5);
  EXPECT_DOUBLE_EQ(r.q(1), 1.0);
  EXPECT_DOUBLE_EQ(r.q(2), -1.0);
  EXPECT_DOUBLE_EQ(r.a(0), 4.0);
  EXPECT_DOUBLE_EQ(r.a(1), -4.0);
  EXPECT_DOUBLE_EQ(r.a(2), 1.0);
  EXPECT_EQ(r.v, t.v);
}

TEST(LimitedTarget, HasNoAccelerationWhenStill)
{
  tb::JointTarget t;
  t.a = tb::Vec6::Constant(2.0);  // v zero: a hold
  const tb::ArmTarget r = tb::limited_target(t, tb::Vec6::Constant(4.0), tb::Vec6::Constant(-1.0), tb::Vec6::Constant(1.0));
  EXPECT_EQ(r.a, tb::Vec6::Zero());
}
