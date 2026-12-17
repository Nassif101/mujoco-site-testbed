// The bridge's pacing, its base-command latch and its ground-truth record.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <limits>
#include <filesystem>
#include <fstream>
#include <vector>

#include "site_testbed_ros/base_command_latch.hpp"
#include "site_testbed/pacer.hpp"
#include "site_testbed_ros/truth_recorder.hpp"

namespace tb = site_testbed;
namespace str = site_testbed_ros;

namespace
{
struct FakeWall
{
  double now = 0.0;
  std::vector<double> sleeps;
  site_testbed::Pacer pacer(double factor)
  {
    return site_testbed::Pacer(factor, [this] { return now; }, [this](double until) {
      sleeps.push_back(until);
      now = until;
    });
  }
};

nlohmann::json read_json(const std::string & path)
{
  std::ifstream in(path);
  return nlohmann::json::parse(in);
}

std::string temp_path(const std::string & name)
{
  return (std::filesystem::temp_directory_path() / name).string();
}
}  // namespace

TEST(Pacer, NeverReturnsBeforeItsWallTime)
{
  FakeWall wall;
  auto pacer = wall.pacer(0.5);
  pacer.wait_for(1.0);
  ASSERT_EQ(wall.sleeps.size(), 1u);
  EXPECT_DOUBLE_EQ(wall.sleeps[0], 2.0);
  EXPECT_DOUBLE_EQ(pacer.max_lag_s(), 0.0);
  EXPECT_DOUBLE_EQ(pacer.achieved_factor(1.0), 0.5);
}

TEST(Pacer, RecordsTheLagWhenWallTimeRunsAhead)
{
  FakeWall wall;
  auto pacer = wall.pacer(1.0);
  wall.now = 3.0;  // the step took 3 s of wall time for 1 s of sim time
  pacer.wait_for(1.0);
  EXPECT_TRUE(wall.sleeps.empty());
  EXPECT_DOUBLE_EQ(pacer.max_lag_s(), 2.0);
  // a 2 s stall: the schedule restarts from now instead of sprinting 2 s of sim time to catch up
  EXPECT_EQ(pacer.stalls(), 1);
  wall.now = 3.5;
  pacer.wait_for(3.4);  // due at 3.0 + 2.4: sleeps until 5.4
  ASSERT_EQ(wall.sleeps.size(), 1u);
  EXPECT_DOUBLE_EQ(wall.sleeps[0], 5.4);
  EXPECT_DOUBLE_EQ(pacer.max_lag_s(), 2.0);
  EXPECT_NEAR(pacer.achieved_factor(3.4), 3.4 / 5.4, 1e-12);
}

TEST(Pacer, CountsTheLateSteps)
{
  FakeWall wall;
  auto pacer = wall.pacer(1.0);
  wall.now = 1.03;  // 30 ms late: a late step
  pacer.wait_for(1.0);
  wall.now = 2.01;  // 10 ms late: within the 20 ms threshold
  pacer.wait_for(2.0);
  pacer.wait_for(3.0);  // on time
  EXPECT_EQ(pacer.steps(), 3);
  EXPECT_EQ(pacer.late_steps(), 1);
  EXPECT_EQ(pacer.stalls(), 0);
  EXPECT_NEAR(pacer.max_lag_s(), 0.03, 1e-12);
}

TEST(Pacer, RebasesAfterALongStallInsteadOfSprinting)
{
  FakeWall wall;
  auto pacer = wall.pacer(1.0);
  wall.now = 1.5;  // a 0.5 s stall
  pacer.wait_for(1.0);
  EXPECT_EQ(pacer.stalls(), 1);
  pacer.wait_for(1.1);  // 0.1 s of sim time takes 0.1 s of wall time again
  ASSERT_EQ(wall.sleeps.size(), 1u);
  EXPECT_NEAR(wall.sleeps[0], 1.6, 1e-12);
}

TEST(BaseCommandLatch, KeepsTheReceiptStamp)
{
  str::BaseCommandLatch latch;
  EXPECT_DOUBLE_EQ(latch.command().stamp, 0.0);
  EXPECT_DOUBLE_EQ(latch.command().v, 0.0);
  latch.receive(0.3, 0.1, 2.0);
  for (int k = 0; k < 3; ++k) {  // asked again at later steps: never restamped
    const auto c = latch.command();
    EXPECT_DOUBLE_EQ(c.stamp, 2.0);
    EXPECT_DOUBLE_EQ(c.v, 0.3);
    EXPECT_DOUBLE_EQ(c.omega, 0.1);
    EXPECT_FALSE(c.arm.joint_velocity.has_value());
    EXPECT_FALSE(c.arm.target.has_value());
    EXPECT_TRUE(c.arm.points.empty());
  }
}

TEST(TruthRecorder, CountsContactTicksAndTheSmallestClearance)
{
  const std::string path = temp_path("spec3_truth_counts.json");
  std::remove(path.c_str());
  {
    str::TruthRecorder truth(path, {{"scenario", "v2_open_yard_nav"}, {"seed", 1}});
    tb::GroundTruth a, b, c;
    a.min_clearance_m = 0.2;
    b.min_clearance_m = 0.05;
    b.contacts.resize(2);
    c.min_clearance_m = 0.1;
    c.contacts.resize(1);
    c.min_self_clearance_m = 0.3;
    truth.tick(a, 1.0);
    truth.tick(b, 1.02);
    truth.tick(c, 1.04);
    truth.finish(7, {{"real_time_factor", 0.98}, {"movers", nlohmann::json::array()}});
  }
  const auto r = read_json(path);
  EXPECT_EQ(r.at("scenario"), "v2_open_yard_nav");
  EXPECT_EQ(r.at("plant_contacts"), 2);
  EXPECT_EQ(r.at("plant_substep_contacts"), 7);
  EXPECT_DOUBLE_EQ(r.at("plant_min_clearance_m").get<double>(), 0.05);
  EXPECT_DOUBLE_EQ(r.at("plant_min_self_clearance_m").get<double>(), 0.3);
  EXPECT_DOUBLE_EQ(r.at("real_time_factor").get<double>(), 0.98);
  EXPECT_TRUE(r.at("movers").is_array());
  EXPECT_TRUE(r.at("finished").get<bool>());
  // when: the first tick with a contact and the tick of the smallest clearance (sim time)
  EXPECT_DOUBLE_EQ(r.at("first_contact_t").get<double>(), 1.02);
  EXPECT_DOUBLE_EQ(r.at("plant_min_clearance_t").get<double>(), 1.02);
}

TEST(TruthRecorder, WritesItsFileWhenDestroyedUnfinished)
{
  const std::string path = temp_path("spec3_truth_unfinished.json");
  std::remove(path.c_str());
  {
    str::TruthRecorder truth(path, {{"scenario", "v2_chicane_nav"}});
    truth.tick(tb::GroundTruth{}, 0.02);  // infinite clearances
  }
  ASSERT_TRUE(std::filesystem::exists(path));
  const auto r = read_json(path);
  EXPECT_FALSE(r.at("finished").get<bool>());
  EXPECT_EQ(r.at("plant_contacts"), 0);
  EXPECT_TRUE(r.at("plant_min_clearance_m").is_null());
  EXPECT_TRUE(r.at("plant_min_self_clearance_m").is_null());
  EXPECT_TRUE(r.at("plant_substep_contacts").is_null());
  EXPECT_TRUE(r.at("first_contact_t").is_null());
  EXPECT_TRUE(r.at("plant_min_clearance_t").is_null());
}

// A non-finite /cmd_vel is ignored, so it never
// reaches MuJoCo; the previous command and its stamp stay.
TEST(BaseCommandLatch, IgnoresANonFiniteCommand)
{
  str::BaseCommandLatch latch;
  latch.receive(0.3, 0.1, 2.0);
  latch.receive(std::nan(""), 0.0, 3.0);
  latch.receive(0.2, std::numeric_limits<double>::infinity(), 4.0);
  const auto c = latch.command();
  EXPECT_DOUBLE_EQ(c.stamp, 2.0);
  EXPECT_DOUBLE_EQ(c.v, 0.3);
  EXPECT_DOUBLE_EQ(c.omega, 0.1);
}

// A stale plant_truth.json from an earlier run is removed at the start, and the record is
// written through a .partial and a rename.
TEST(TruthRecorder, RemovesAStaleFileAtStartAndWritesAtomically)
{
  const std::string path = temp_path("spec3_truth_stale.json");
  std::ofstream(path) << R"({"finished": true, "plant_contacts": 0})";
  {
    str::TruthRecorder truth(path, {{"scenario", "c"}});
    EXPECT_FALSE(std::filesystem::exists(path));  // the earlier run's record is gone before this run writes
    truth.finish(0, {});
  }
  EXPECT_TRUE(std::filesystem::exists(path));
  EXPECT_FALSE(std::filesystem::exists(path + ".partial"));
  EXPECT_TRUE(read_json(path).at("finished").get<bool>());
}
