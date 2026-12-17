// The scenario mover's motion: a box walking between two points on the ground, triggered by the robot's approach,
// waiting while the robot is near, with its validation ranges.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "site_testbed/movers.hpp"

namespace tb = site_testbed;

namespace
{
// Worker crossing the open band: (11, 2.5) -> (11, -2.5) at 0.8 m/s, trigger at 2.5 m.
tb::MoverSpec worker_spec(int crossings = 1)
{
  tb::MoverSpec s;
  s.name = "worker";
  s.start = {11.0, 2.5};
  s.end = {11.0, -2.5};
  s.size = {0.5, 0.5, 1.8};
  s.speed_mps = 0.8;
  s.trigger_distance_m = 2.5;
  s.crossings = crossings;
  return s;
}

void step(tb::MoverMotion & motion, double t, double rx, double ry)
{
  const Eigen::Vector2d p = motion.next(t, {rx, ry});
  motion.commit(t, p);
}
}  // namespace

TEST(Movers, WaitsUntilTriggered)
{
  tb::MoverMotion motion(worker_spec());
  for (int k = 0; k < 250; ++k) step(motion, 0.02 * k, 16.0 - 0.3 * 0.02 * k, 0.0);
  EXPECT_FALSE(motion.trigger_time().has_value());
  EXPECT_EQ(motion.position(), Eigen::Vector2d(11.0, 2.5));
}

TEST(Movers, WalksAtSpeedAfterTrigger)
{
  tb::MoverMotion motion(worker_spec());
  step(motion, 10.0, 13.4, 0.0);  // triggers
  ASSERT_TRUE(motion.trigger_time().has_value());
  EXPECT_DOUBLE_EQ(*motion.trigger_time(), 10.0);
  step(motion, 12.5, 13.0, 0.0);  // 2.0 m walked
  EXPECT_NEAR(motion.position().y(), 0.5, 1e-9);
}

TEST(Movers, StaysAtLastEnd)
{
  tb::MoverMotion motion(worker_spec());
  step(motion, 10.0, 13.4, 0.0);
  step(motion, 20.0, 12.0, 0.0);  // 8.0 m would exceed the 5.0 m crossing
  EXPECT_TRUE(motion.finished());
  EXPECT_NEAR(motion.position().y(), -2.5, 1e-9);
  EXPECT_NEAR(motion.walked(), 5.0, 1e-9);
}

TEST(Movers, AlternatesCrossings)
{
  const tb::MoverMotion motion(worker_spec(2));
  EXPECT_NEAR(motion.position_at(7.5).y(), 0.0, 1e-9);  // halfway back
  EXPECT_NEAR(motion.position_at(10.0).y(), 2.5, 1e-9);
  EXPECT_NEAR(motion.position_at(99.0).y(), 2.5, 1e-9);
}

TEST(Movers, HeldTimeCountsAsBlockedNotWalking)
{
  tb::MoverMotion motion(worker_spec());
  step(motion, 10.0, 13.0, 0.0);
  motion.next(11.0, {13.0, 0.0});
  motion.hold(11.0);  // robot in the way for 1 s
  EXPECT_NEAR(motion.blocked_s(), 1.0, 1e-9);
  EXPECT_EQ(motion.walked(), 0.0);
  step(motion, 11.5, 13.0, 0.0);
  EXPECT_NEAR(motion.walked(), 0.4, 1e-9);
}

// A worker who stands between crossings (pauses, then walks on).
TEST(MoverMotion, DwellsBetweenCrossings)
{
  tb::MoverSpec s;
  s.name = "worker";
  s.start = {0.0, 0.0};
  s.end = {2.0, 0.0};
  s.size = {0.5, 0.5, 1.8};
  s.speed_mps = 1.0;
  s.trigger_distance_m = 10.0;
  s.crossings = 2;
  s.dwell_s = 3.0;
  tb::MoverMotion motion(s);
  const double t0 = 1.0;
  for (int k = 0; k <= 400; ++k) {  // 50 Hz from the trigger
    const double t = t0 + 0.02 * k;
    step(motion, t, 1.0, 5.0);
    const double since = t - t0;
    if (std::abs(since - 2.0) < 1e-9 || std::abs(since - 4.9) < 1e-9) EXPECT_NEAR(motion.position().x(), 2.0, 1e-9) << since;
    if (std::abs(since - 5.5) < 1e-9) EXPECT_NEAR(motion.position().x(), 1.5, 1e-9);
    if (since < 6.99) EXPECT_FALSE(motion.finished()) << since;
    EXPECT_EQ(motion.blocked_s(), 0.0);
  }
  EXPECT_TRUE(motion.finished());
  EXPECT_NEAR(motion.position().x(), 0.0, 1e-9);
  EXPECT_NEAR(motion.walked(), 4.0, 1e-9);
}

TEST(MoverMotion, NoDwellIsToday)
{
  // dwell 0: the walk of the crossings back to back, as before the dwell existed
  tb::MoverMotion motion(worker_spec(2));
  step(motion, 10.0, 13.0, 0.0);  // triggers
  for (int k = 1; k <= 20; ++k) {
    const double t = 10.0 + 0.7 * k;
    step(motion, t, 13.0, 0.0);
    EXPECT_NEAR((motion.position() - motion.position_at(0.8 * 0.7 * k)).norm(), 0.0, 1e-9) << k;
  }
  EXPECT_EQ(motion.blocked_s(), 0.0);
}

TEST(MoverMotion, HoldWhileStandingIsDwellNotBlocked)
{
  // the robot within the stand-off while the worker stands: the dwell runs on, nothing counts as held
  tb::MoverSpec s = worker_spec(2);
  s.dwell_s = 2.0;
  tb::MoverMotion motion(s);
  step(motion, 10.0, 13.0, 0.0);
  step(motion, 16.25, 13.0, 0.0);  // 5.0 m: at the end, dwelling
  motion.next(17.25, {13.0, 0.0});
  motion.hold(17.25);
  EXPECT_EQ(motion.blocked_s(), 0.0);
  step(motion, 18.75, 13.0, 0.0);  // dwell over at 18.25: 0.5 s walked back
  EXPECT_NEAR(motion.walked(), 5.4, 1e-9);
}

TEST(MoverMotion, AStepEndingJustShortOfAnEndStillDwellsThere)
{
  // A walk that ends within rounding of an end (3 nm short of 5 m) counts as having reached it: the
  // mover dwells there, once, and the next end gets its own dwell. Mutant: the end's test with another tolerance than
  // the count of crossings done (the dwell skipped here and doubled at the next end)
  tb::MoverSpec s = worker_spec(3);
  s.dwell_s = 2.0;
  tb::MoverMotion motion(s);
  step(motion, 10.0, 13.0, 0.0);
  const double t1 = 10.0 + 6.25 - 3.75e-9;  // 0.8 m/s: 5 m - 3 nm
  step(motion, t1, 13.0, 0.0);
  EXPECT_NEAR(motion.walked(), 5.0, 1e-8);
  step(motion, t1 + 1.9, 13.0, 0.0);  // dwelling
  EXPECT_NEAR(motion.walked(), 5.0, 1e-8);
  step(motion, t1 + 2.0 + 1.25, 13.0, 0.0);  // 1.25 s of walking back: 1.0 m
  EXPECT_NEAR(motion.walked(), 6.0, 1e-6);
  step(motion, t1 + 2.0 + 6.25 + 1.9, 13.0, 0.0);  // at the start again, dwelling 2 s (not 4)
  EXPECT_NEAR(motion.walked(), 10.0, 1e-6);
  step(motion, t1 + 2.0 + 6.25 + 2.0 + 1.25, 13.0, 0.0);
  EXPECT_NEAR(motion.walked(), 11.0, 1e-6);
  EXPECT_EQ(motion.blocked_s(), 0.0);
}

TEST(Movers, RejectsInvalidSpecs)
{
  auto with = [](auto change) {
    tb::MoverSpec s = worker_spec();
    change(s);
    return s;
  };
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.end = {11.0, 2.45}; })), std::out_of_range);  // < 0.1 m
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.speed_mps = 0.0; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.speed_mps = 2.1; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.trigger_distance_m = 0.0; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.trigger_distance_m = 21.0; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.crossings = 0; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.crossings = 11; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.start.x() = std::nan(""); })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.dwell_s = -0.1; })), std::out_of_range);
  EXPECT_THROW(tb::MoverMotion(with([](auto & s) { s.dwell_s = 601.0; })), std::out_of_range);
}
