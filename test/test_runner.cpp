// The scenario runner: any controller on a scenario, its goals judged from the ground truth, the run's summary and log.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <unistd.h>

#include "site_testbed/frames.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/replay.hpp"
#include "site_testbed/run_log.hpp"
#include "site_testbed/runner.hpp"

#include "turn_and_drive.hpp"

namespace tb = site_testbed;
using test_support::TurnAndDrive;
namespace fs = std::filesystem;
using nlohmann::json;

namespace
{
std::string temp_path(const std::string & name)
{
  return (fs::temp_directory_path() / ("site_testbed_runner_" + std::to_string(::getpid()) + "_" + name)).string();
}

// The open yard with a crate on the way east: `goals` in YAML; a catalog file of its own, removed with the object.
struct CrateCatalog
{
  explicit CrateCatalog(const std::string & goals) : path(temp_path("crate.yaml"))
  {
    std::ofstream(path) << "format: 1\nsite: construction_site_v2\nscenarios:\n  crate:\n"
                           "    description: the open yard with a crate east of the start\n"
                           "    start: [-6.0, -3.5, 0.0]\n    arm_pose: carry\n    goals: " << goals << "\n"
                           "    timeout_s: 30\n"
                           "    obstacles:\n    - {name: crate, x: -3.0, y: -3.5, size_x: 0.6, size_y: 1.2, height: 0.8}\n";
  }
  ~CrateCatalog() { fs::remove(path); }
  std::string path;
};

}  // namespace

TEST(Runner, StartPerturbationIsTheSeeds)
{
  // std::mt19937_64 and std::uniform_real_distribution in +-1e-3: libstdc++'s draws as GCC computes them on aarch64
  // (x86-64, without fused multiply-adds, differs in the last bit of some draws, which the additions here round away)
  const double kSeed1[3] = {-0.0007322467119749345, -0.00072718592726760557, -9.7570192310923672e-05};
  const double kSeed7[3] = {0.00050877060830571599, 0.00089860240578528837, -0.00076517143793096377};
  const tb::Pose2 start{1.0, 2.0, 0.5};
  const tb::Pose2 a = tb::perturbed_start(start, 1), b = tb::perturbed_start(start, 7);
  EXPECT_EQ(a.x, 1.0 + kSeed1[0]);
  EXPECT_EQ(a.y, 2.0 + kSeed1[1]);
  EXPECT_EQ(a.yaw, 0.5 + kSeed1[2]);
  EXPECT_EQ(b.x, 1.0 + kSeed7[0]);
  EXPECT_EQ(b.y, 2.0 + kSeed7[1]);
  EXPECT_EQ(b.yaw, 0.5 + kSeed7[2]);
}

TEST(Runner, SimpleControllerReachesTheOpenYardGoal)
{
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.mode = tb::PlantMode::Ideal;
  TurnAndDrive controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(controller.mode, tb::PlantMode::Ideal) << "the robot's mode, as the controller sees it";
  EXPECT_EQ(r.end, "finished");
  ASSERT_EQ(r.goals.size(), 1u);
  EXPECT_TRUE(r.goals[0].reached);
  EXPECT_GT(r.goals[0].time_s, 15.0);  // about 10 m at 0.5 m/s at most
  EXPECT_LT(r.goals[0].time_s, 60.0);
  EXPECT_GT(r.goals[0].min_clearance_m, 0.5) << "nothing near the yard's diagonal";
  EXPECT_EQ(r.goals[0].contact_steps, 0);
}

namespace
{
// Replays base commands as the test bed's replay does: one plant step of 2 ms at a time, a command stamped when it
// changes; the measured states every 20 ms.
class ReplayController : public tb::Controller
{
public:
  ReplayController(std::vector<std::array<double, 3>> commands, double duration_s)
  : commands_(std::move(commands)), steps_(std::lround(duration_s / 0.002))
  {
  }
  std::string name() const override { return "replay"; }
  void start(const tb::Scenario &, tb::SimRobot & robot) override { states.push_back(robot.state()); }
  bool cycle(tb::SimRobot & robot) override
  {
    if (k_ >= steps_) return false;
    const double t = k_ * 0.002;
    while (next_ < commands_.size() && commands_[next_][0] <= t + 1e-9) {
      c_.v = commands_[next_][1];
      c_.omega = commands_[next_][2];
      ++next_;
      c_.stamp = t;
    }
    robot.step(c_, 0.002);
    if (++k_ % 10 == 0) states.push_back(robot.state());
    return true;
  }
  std::vector<tb::PlantState> states;

private:
  std::vector<std::array<double, 3>> commands_;
  long steps_, k_ = 0;
  std::size_t next_ = 0;
  tb::PlantCommand c_;
};
}  // namespace

TEST(Runner, ReplayControllerMatchesTestbedReplay)
{
  const std::vector<std::array<double, 3>> commands = {{0.0, 0.3, 0.0}, {1.0, 0.2, 0.3}, {1.6, 0.0, 0.0}};
  // a scenario with a worker and a run log: the runner's observation (ground truth, the workers, the frames) changes
  // nothing the controller sees
  json input = {{"scenario", "v2_worker_crossing_nav"}, {"duration_s", 2.0}, {"sample_period_s", 0.02}, {"seed", 3},
                {"base_commands", json::array()}};
  for (const auto & c : commands) input["base_commands"].push_back({c[0], c[1], c[2]});
  const tb::RobotProfile profile = tb::load_profile(tb::data_dir() + "/robot/profile.yaml");
  const json replayed = tb::replay(input, profile, "");

  tb::RunOptions o;
  o.scenario = "v2_worker_crossing_nav";
  o.seed = 3;
  o.perturb_start = false;
  o.out_dir = temp_path("replay");
  ReplayController controller(commands, 2.0);
  EXPECT_EQ(tb::run_scenario(o, controller).end, "finished");
  fs::remove_all(o.out_dir);
  ASSERT_EQ(controller.states.size(), replayed["t"].size());
  for (std::size_t i = 0; i < controller.states.size(); ++i) {
    const tb::PlantState & s = controller.states[i];
    ASSERT_EQ(s.t, replayed["t"][i].get<double>()) << i;
    EXPECT_EQ(s.base.x, replayed["base"][i][0].get<double>()) << i;
    EXPECT_EQ(s.base.y, replayed["base"][i][1].get<double>()) << i;
    EXPECT_EQ(s.base.yaw, replayed["base"][i][2].get<double>()) << i;
    for (int j = 0; j < 6; ++j) EXPECT_EQ(s.q(j), replayed["q"][i][j].get<double>()) << i;
  }
  const tb::Pose2 & from = controller.states.front().base, & to = controller.states.back().base;
  EXPECT_GT(std::hypot(to.x - from.x, to.y - from.y), 0.1) << "the base did not move";
}

TEST(Runner, ContactsAndClearanceAreSummedPerGoal)
{
  // the first goal 1.5 m ahead, short of the crate; the second beyond it, so the drive there runs into the crate (the
  // controller gives up after 8 s). The realistic plant: its base stops at the crate.
  const CrateCatalog catalog("[[-4.5, -3.5, 0.0], [-1.0, -3.5, 0.0]]");
  tb::RunOptions o;
  o.scenario = "crate";
  o.catalog = catalog.path;
  TurnAndDrive controller(8.0);
  const tb::RunResult r = tb::run_scenario(o, controller);
  ASSERT_EQ(r.goals.size(), 2u);
  EXPECT_TRUE(r.goals[0].reached);
  EXPECT_FALSE(r.goals[1].reached);
  EXPECT_EQ(r.goals[0].contact_steps, 0);
  EXPECT_GT(r.goals[0].min_clearance_m, 0.5);
  EXPECT_GT(r.goals[1].contact_steps, 0) << "the drive into the crate";
  EXPECT_LT(r.goals[1].min_clearance_m, 0.01);
  EXPECT_EQ(r.contact_steps, r.goals[0].contact_steps + r.goals[1].contact_steps);
  EXPECT_EQ(r.min_clearance_m, r.goals[1].min_clearance_m);
}

TEST(Runner, ContactsAfterTheLastGoalCountForTheRun)
{
  // the one goal reached, then the controller drives on into the crate: the run's totals have the contacts
  const CrateCatalog catalog("[[-4.5, -3.5, 0.0]]");
  tb::RunOptions o;
  o.scenario = "crate";
  o.catalog = catalog.path;
  TurnAndDrive controller(8.0, {{-4.5, -3.5, 0.0}, {-1.0, -3.5, 0.0}});
  const tb::RunResult r = tb::run_scenario(o, controller);
  ASSERT_TRUE(r.goals[0].reached);
  EXPECT_EQ(r.goals[0].contact_steps, 0);
  EXPECT_GT(r.contact_steps, 0);
  EXPECT_LT(r.min_clearance_m, 0.01);
}

TEST(Runner, GoalsAreJudgedInOrder)
{
  // the controller stops at the second goal first: it counts only after the first was reached
  const CrateCatalog catalog("[[-4.5, -5.0, 0.0], [-4.5, -3.5, 0.0]]");
  tb::RunOptions o;
  o.scenario = "crate";
  o.catalog = catalog.path;
  o.mode = tb::PlantMode::Ideal;
  TurnAndDrive controller(1e9, {{-4.5, -3.5, 0.0}, {-4.5, -5.0, 0.0}, {-4.5, -3.5, 0.0}});
  const tb::RunResult r = tb::run_scenario(o, controller);
  ASSERT_TRUE(r.goals[0].reached);
  ASSERT_TRUE(r.goals[1].reached);
  EXPECT_GT(r.goals[1].time_s, r.goals[0].time_s);
}

namespace
{
// Drives straight ahead at 0.3 m/s for 10 s.
class Forward : public tb::Controller
{
public:
  std::string name() const override { return "forward"; }
  void start(const tb::Scenario &, tb::SimRobot &) override {}
  bool cycle(tb::SimRobot & robot) override
  {
    tb::PlantCommand c;
    c.stamp = robot.time();
    c.v = 0.3;
    c.arm.joint_velocity = tb::Vec6::Zero();
    robot.step(c, 0.02);
    return robot.time() < 10.0;
  }
};
}  // namespace

TEST(Runner, AGoalPassedAtSpeedIsNotReached)
{
  const CrateCatalog catalog("[[-4.5, -3.5, 0.0]]");
  tb::RunOptions o;
  o.scenario = "crate";
  o.catalog = catalog.path;
  o.mode = tb::PlantMode::Ideal;
  o.time_limit_s = 6.0;  // through the goal 1.5 m ahead at 5 s, short of the crate
  Forward controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "time limit");
  EXPECT_FALSE(r.goals[0].reached) << "the base never rested there";
}

namespace
{
class Throwing : public TurnAndDrive
{
public:
  std::string name() const override { return "throwing"; }
  bool cycle(tb::SimRobot & robot) override
  {
    if (robot.time() > 1.0) throw std::runtime_error("the planner gave up");
    return TurnAndDrive::cycle(robot);
  }
};
class Idle : public tb::Controller
{
public:
  std::string name() const override { return "idle"; }
  void start(const tb::Scenario &, tb::SimRobot &) override {}
  bool cycle(tb::SimRobot &) override
  {
    ++cycles;
    return true;
  }
  long cycles = 0;
};
}  // namespace

TEST(Runner, ControllerThatThrowsEndsTheRunWithTheReason)
{
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.mode = tb::PlantMode::Ideal;
  o.out_dir = temp_path("throwing");
  Throwing controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "error: the planner gave up");
  ASSERT_EQ(r.goals.size(), 1u);
  EXPECT_FALSE(r.goals[0].reached);
  // the summary has the reason and the log is closed: every frame reads back
  EXPECT_EQ(json::parse(std::ifstream(o.out_dir + "/summary.json")).at("end"), "error: the planner gave up");
  tb::RunLogReader log(o.out_dir + "/run.mmlog");
  long frames = 0;
  std::string frame;
  while (log.next(frame)) {
    tb::FrameType type;
    json header;
    std::vector<std::vector<float>> blocks;
    std::size_t used = 0;
    ASSERT_TRUE(tb::decode(frame, type, header, blocks, used));
    ++frames;
  }
  EXPECT_GT(frames, 40);  // a second of State frames
  fs::remove_all(o.out_dir);
}

namespace
{
// Drives on inside one cycle and never returns from it.
class NeverReturns : public tb::Controller
{
public:
  std::string name() const override { return "never_returns"; }
  void start(const tb::Scenario &, tb::SimRobot & robot) override { realtime = robot.realtime(); }
  bool cycle(tb::SimRobot & robot) override
  {
    for (;;) {
      tb::PlantCommand c;
      c.stamp = robot.now();
      c.omega = 0.3;
      c.arm.joint_velocity = tb::Vec6::Zero();
      robot.step(c, 0.02);
      ++steps;
    }
  }
  long steps = 0;
  bool realtime = true;
};
}  // namespace

TEST(Runner, TimeLimitEndsAControllerThatNeverReturns)
{
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.mode = tb::PlantMode::Ideal;
  o.time_limit_s = 3.0;
  o.out_dir = temp_path("never_returns");
  NeverReturns controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "time limit");
  EXPECT_EQ(controller.steps, 150) << "the step at the limit is refused";
  EXPECT_FALSE(controller.realtime);
  const json summary = json::parse(std::ifstream(o.out_dir + "/summary.json"));
  EXPECT_EQ(summary.at("end"), "time limit");
  EXPECT_NEAR(summary.at("time_s").get<double>(), 3.0, 1e-9);
  fs::remove_all(o.out_dir);
}

TEST(Runner, ControllerThatNeverStepsEndsAtTheTimeLimit)
{
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.mode = tb::PlantMode::Ideal;
  o.time_limit_s = 3.0;
  Idle controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "time limit");
  EXPECT_NEAR(controller.cycles, 150, 1) << "the runner stepped the robot 0.02 s per idle cycle";
  EXPECT_FALSE(r.goals[0].reached);
}

TEST(Runner, EndIsCalledOnceHoweverTheRunEnds)
{
  // end() comes after the last cycle and before record(), with the robot still there: when the controller finishes,
  // at the time limit, and after an error (also one in start())
  class Ending : public tb::Controller
  {
  public:
    explicit Ending(int how) : how_(how) {}
    std::string name() const override { return "ending"; }
    void start(const tb::Scenario &, tb::SimRobot & robot) override
    {
      robot_ = &robot;
      if (how_ == 3) throw std::runtime_error("no start");
    }
    bool cycle(tb::SimRobot & robot) override
    {
      EXPECT_EQ(ends, 0);
      if (how_ == 2 && robot.time() > 0.1) throw std::runtime_error("gave up");
      tb::PlantCommand c;
      c.arm.joint_velocity = tb::Vec6::Zero();
      robot.step(c, 0.02);
      return how_ != 0 || robot.time() < 0.2;
    }
    void end() override
    {
      ++ends;
      time_at_end = robot_->time();  // the robot is still there
      EXPECT_FALSE(recorded);
    }
    json record() const override
    {
      recorded = true;
      return {{"ends", ends}};
    }
    int ends = 0;
    double time_at_end = -1.0;
    mutable bool recorded = false;

  private:
    int how_;
    tb::SimRobot * robot_ = nullptr;
  };
  const char * expected[] = {"finished", "time limit", "error: gave up", "error: no start"};
  for (int how = 0; how < 4; ++how) {
    tb::RunOptions o;
    o.scenario = "v2_open_yard_nav";
    o.mode = tb::PlantMode::Ideal;
    o.time_limit_s = 0.5;
    Ending controller(how);
    const tb::RunResult r = tb::run_scenario(o, controller);
    EXPECT_EQ(r.end, expected[how]);
    EXPECT_EQ(controller.ends, 1) << expected[how];
    EXPECT_GE(controller.time_at_end, 0.0) << expected[how];
    EXPECT_TRUE(controller.recorded) << expected[how];
  }
}

TEST(Runner, SummaryAndRunLogAreWritten)
{
  const std::string dir = temp_path("out");
  fs::create_directories(dir);
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.mode = tb::PlantMode::Ideal;
  o.seed = 5;
  o.out_dir = dir;
  TurnAndDrive controller;
  const tb::RunResult r = tb::run_scenario(o, controller);
  ASSERT_EQ(r.end, "finished");

  const json summary = json::parse(std::ifstream(dir + "/summary.json"));
  EXPECT_EQ(summary.at("scenario"), "v2_open_yard_nav");
  EXPECT_EQ(summary.at("seed"), 5);
  EXPECT_EQ(summary.at("mode"), "ideal");
  EXPECT_EQ(summary.at("end"), "finished");
  EXPECT_EQ(summary.at("controller").at("name"), "turn_and_drive");
  EXPECT_EQ(summary.at("controller").at("goals_driven"), 1);
  ASSERT_EQ(summary.at("goals").size(), 1u);
  EXPECT_EQ(summary.at("goals")[0].at("reached"), true);
  EXPECT_EQ(summary.at("site_checksum").get<std::string>().rfind("sha256:", 0), 0u);
  EXPECT_TRUE(summary.at("workers").empty());
  EXPECT_EQ(summary.at("contact_steps"), 0);
  // what reproduces the run
  EXPECT_EQ(summary.at("catalog"), tb::ScenarioCatalog().path());
  EXPECT_EQ(summary.at("perturb_start"), true);
  EXPECT_EQ(summary.at("lidar"), false);
  EXPECT_EQ(summary.at("goal_xy_m"), 0.15);
  EXPECT_EQ(summary.at("goal_yaw_rad"), 0.15);
  EXPECT_GT(summary.at("time_limit_s").get<double>(), 100.0);

  tb::RunLogReader log(dir + "/run.mmlog");
  EXPECT_EQ(log.header().at("schema"), tb::kSchemaVersion);
  EXPECT_EQ(log.header().at("scenario"), "v2_open_yard_nav");
  EXPECT_EQ(log.header().at("controller"), "turn_and_drive");
  long states = 0;
  std::string frame;
  double last_t = -1.0;
  while (log.next(frame)) {
    tb::FrameType type;
    json header;
    std::vector<std::vector<float>> blocks;
    std::size_t used = 0;
    ASSERT_TRUE(tb::decode(frame, type, header, blocks, used));
    if (type != tb::FrameType::State) continue;
    ++states;
    EXPECT_GT(header.at("t").get<double>(), last_t);
    last_t = header.at("t").get<double>();
    EXPECT_EQ(header.at("goal"), last_t < r.goals[0].time_s - 1e-9 ? 0 : 1) << "the goal's number at " << last_t;
    EXPECT_EQ(header.at("contacts"), 0);
    ASSERT_EQ(blocks.size(), 3u);
    EXPECT_EQ(blocks[0].size(), 9u);  // the true base pose and joints
    EXPECT_EQ(blocks[1].size(), 9u);  // as measured
    EXPECT_EQ(blocks[2].size(), 8u);  // measured: v, omega, joint velocities
  }
  EXPECT_NEAR(states * 0.02, r.goals[0].time_s, 1.0) << "a State frame per step";
  fs::remove_all(dir);
}
