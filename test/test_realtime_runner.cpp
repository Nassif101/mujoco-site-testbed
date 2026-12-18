// The plant on its own thread. First with a wall clock the test moves by hand: on time, the controller's commands give
// the lockstep plant's physics; late, it gets the newest snapshot and the cycles between are skipped, yet observed; a
// stall restarts the schedule; no scan is lost. Then the runner at 1x on the real clock.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include "site_testbed/frames.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/robot_profile.hpp"
#include "site_testbed/run_log.hpp"
#include "site_testbed/runner.hpp"
#include "site_testbed/scenario.hpp"

#include "realtime.hpp"
#include "turn_and_drive.hpp"

namespace tb = site_testbed;
namespace fs = std::filesystem;

namespace
{
// The wall clock, moved by the test; sleep_until blocks until it is reached (or the clock is closed).
struct ManualClock
{
  std::mutex m;
  std::condition_variable cv;
  double now = 100.0;
  bool closed = false;
  tb::RealtimeClock clock()
  {
    return {[this] {
              std::lock_guard<std::mutex> lock(m);
              return now;
            },
            [this](double until) {
              std::unique_lock<std::mutex> lock(m);
              // 1e-9: repeated additions of 0.02 drift by more than 1e-12 after a few hundred cycles
              cv.wait(lock, [&] { return closed || now >= until - 1e-9; });
            }};
  }
  void advance(double dt)
  {
    {
      std::lock_guard<std::mutex> lock(m);
      now += dt;
    }
    cv.notify_all();
  }
  void close()
  {
    {
      std::lock_guard<std::mutex> lock(m);
      closed = true;
    }
    cv.notify_all();
  }
};

// Declared after the real-time plant: closes the clock first, so a simulator waiting on it ends.
struct Closer
{
  ManualClock & clock;
  ~Closer() { clock.close(); }
};

// The open yard with a crate 0.4 m ahead of the robot's nose: a catalog file of its own, removed with the object.
struct CrateCatalog
{
  CrateCatalog()
  : path((fs::temp_directory_path() / ("site_testbed_realtime_" + std::to_string(::getpid()) + "_crate.yaml")).string())
  {
    std::ofstream(path) << "format: 1\nsite: construction_site_v2\nscenarios:\n  crate:\n"
                           "    description: the open yard with a crate just east of the start\n"
                           "    start: [-6.0, -3.5, 0.0]\n    arm_pose: carry\n    goals: [[0.0, -3.5, 0.0]]\n"
                           "    timeout_s: 30\n"
                           "    obstacles:\n"
                           "    - {name: crate, x: -4.7, y: -3.5, size_x: 0.6, size_y: 1.2, height: 0.8}\n";
  }
  ~CrateCatalog() { fs::remove(path); }
  std::string path;
};

// A realistic plant at a scenario's start.
struct Site
{
  explicit Site(const std::string & scenario = "v2_open_yard_nav", bool lidar = false, const std::string & catalog = "")
  : s((catalog.empty() ? tb::ScenarioCatalog() : tb::ScenarioCatalog(catalog)).get(scenario)),
    profile(tb::load_profile(PROFILE_YAML)), plant(profile, tb::site_model_path(s), tb::PlantMode::Realistic)
  {
    plant.reset(tb::to_setup(s), s.start, tb::start_joints(s, profile), 1);
    if (lidar) plant.enable_lidar();
  }
  tb::Scenario s;
  tb::RobotProfile profile;
  tb::Plant plant;
};

// A command stamped `t`: the base twist, the arm held.
tb::PlantCommand command(double t, double v, double omega = 0.0)
{
  tb::PlantCommand c;
  c.stamp = t;
  c.v = v;
  c.omega = omega;
  c.arm.joint_velocity = tb::Vec6::Zero();
  return c;
}
// A drive: forward, then turning.
tb::PlantCommand drive(int k, double t) { return command(t, k < 60 ? 0.3 : 0.1, k < 30 ? 0.0 : 0.2); }

// Until the simulator has stepped to `t` and published what it took there: its step count is set under the lock that
// publishes a snapshot (now() is stored a moment before; a slow host can look in between).
void wait_sim(const tb::RealtimePlant & plant, double t)
{
  const long steps = std::lround(t / 0.002);
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (plant.stats().steps < steps && std::chrono::steady_clock::now() < give_up)
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  ASSERT_GE(plant.stats().steps, steps);
  ASSERT_GE(plant.now(), t - 1e-9);
}

// One cycle: the hand-over now (the clock still), then the clock moved by `after` (a step() that waits returns once it
// is moved).
void cycle(tb::RealtimePlant & plant, ManualClock & clock, const tb::PlantCommand & c, double after)
{
  const long before = plant.stats().cycles;
  auto stepped = std::async(std::launch::async, [&] { plant.step(c, 0.02); });
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (plant.stats().cycles == before && std::chrono::steady_clock::now() < give_up)  // the command is handed over
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  if (after > 0.0) clock.advance(after);
  stepped.get();
}

void expect_on_time_hand_over_matches_lockstep(const std::string & scenario)
{
  Site lockstep(scenario), site(scenario);
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  for (int k = 0; k < 100; ++k) {  // 2 s; every command handed over at exactly its cycle's time
    const double t = 0.02 * k;
    lockstep.plant.step(drive(k, t), 0.02);
    cycle(plant, clock, drive(k, t), 0.02);
    ASSERT_EQ(plant.cycles_advanced(), 1) << "cycle " << k;
    const tb::PlantState & a = lockstep.plant.true_state(), & b = plant.true_state();
    ASSERT_EQ(b.t, a.t) << "cycle " << k;
    EXPECT_EQ(b.base.x, a.base.x) << "cycle " << k;
    EXPECT_EQ(b.base.y, a.base.y) << "cycle " << k;
    EXPECT_EQ(b.base.yaw, a.base.yaw) << "cycle " << k;
    EXPECT_EQ(b.q, a.q) << "cycle " << k;
    const tb::PlantState & ma = lockstep.plant.state(), & mb = plant.state();
    EXPECT_EQ(mb.t, ma.t) << "as measured, cycle " << k;
    EXPECT_EQ(mb.base.x, ma.base.x) << "as measured, cycle " << k;
    EXPECT_EQ(mb.base.y, ma.base.y) << "as measured, cycle " << k;
    EXPECT_EQ(mb.base.yaw, ma.base.yaw) << "as measured, cycle " << k;
    EXPECT_EQ(mb.v, ma.v) << "as measured, cycle " << k;
    EXPECT_EQ(mb.omega, ma.omega) << "as measured, cycle " << k;
    EXPECT_EQ(mb.q, ma.q) << "as measured, cycle " << k;
    EXPECT_EQ(mb.qd, ma.qd) << "as measured, cycle " << k;
    EXPECT_EQ(plant.base_at_rest(), lockstep.plant.base_at_rest()) << "cycle " << k;
  }
  EXPECT_EQ(plant.stats().late_cycles, 0);
  clock.close();
  plant.stop();  // the plant is this thread's again: the world beside the robot went the same way
  EXPECT_EQ(site.plant.substep_contacts(), lockstep.plant.substep_contacts());
  const auto movers = site.plant.mover_positions(), expected = lockstep.plant.mover_positions();
  ASSERT_EQ(movers.size(), expected.size());
  for (std::size_t i = 0; i < movers.size(); ++i) EXPECT_EQ(movers[i].second, expected[i].second) << movers[i].first;
}
}  // namespace

TEST(RealtimePlant, RefusesTheIdealMode)
{
  const tb::Scenario s = tb::ScenarioCatalog().get("v2_open_yard_nav");
  const tb::RobotProfile profile = tb::load_profile(PROFILE_YAML);
  tb::Plant ideal(profile, tb::site_model_path(s), tb::PlantMode::Ideal);
  ideal.reset(tb::to_setup(s), s.start, tb::start_joints(s, profile), 1);
  EXPECT_THROW(tb::RealtimePlant{ideal}, std::invalid_argument);
}

TEST(RealtimePlant, OnTimeHandOverMatchesLockstep) { expect_on_time_hand_over_matches_lockstep("v2_open_yard_nav"); }

TEST(RealtimePlant, OnTimeHandOverMatchesLockstepWithAMover)
{
  expect_on_time_hand_over_matches_lockstep("v2_worker_crossing_nav");
}

TEST(RealtimePlant, PacesToTheClock)
{
  Site site;
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  clock.advance(0.08);
  wait_sim(plant, 0.1);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_NEAR(plant.now(), 0.1, 1e-9) << "the simulator never runs ahead of the clock";
}

TEST(RealtimePlant, OnTimeCycleAdvancesOne)
{
  Site site;
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  clock.advance(0.006);  // the controller works 6 ms before it hands over
  wait_sim(plant, 0.026);
  cycle(plant, clock, drive(1, 0.026), 0.014);
  EXPECT_EQ(plant.cycles_advanced(), 1);
  EXPECT_NEAR(plant.state().t, 0.04, 1e-12);
  const auto stats = plant.stats();
  EXPECT_EQ(stats.late_cycles, 0);
  ASSERT_EQ(stats.hand_over_latency_s.size(), 2u);
  EXPECT_NEAR(stats.hand_over_latency_s.back(), 0.006, 1e-9);
}

TEST(RealtimePlant, LateCycleTakesTheNewest)
{
  Site site;
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  clock.advance(0.065);  // the controller overran: the simulator went on to 0.084
  wait_sim(plant, 0.084);
  cycle(plant, clock, drive(1, 0.084), 0.0);  // returns at once
  EXPECT_EQ(plant.cycles_advanced(), 3);
  EXPECT_NEAR(plant.state().t, 0.08, 1e-12);
  const auto stats = plant.stats();
  EXPECT_EQ(stats.late_cycles, 1);
  EXPECT_EQ(stats.skipped_cycles, 2);
  EXPECT_NEAR(stats.hand_over_latency_s.back(), 0.064, 1e-9);
}

TEST(RealtimePlant, StallIsCountedAndRestarts)
{
  Site site;
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  wait_sim(plant, 0.02);
  clock.advance(0.15);  // the simulator was held 150 ms: a stall, then the schedule restarts from now
  wait_sim(plant, 0.022);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_LE(plant.now(), 0.024 + 1e-9) << "no sprint to catch up";
  EXPECT_EQ(plant.stats().stalls, 1);
}

TEST(RealtimePlant, ScansAreNotLost)
{
  Site lockstep("v2_open_yard_nav", true);
  std::vector<double> expected;
  for (int k = 0; k < 50; ++k) {
    lockstep.plant.step(drive(k, 0.02 * k), 0.02);
    while (auto s = lockstep.plant.scan()) expected.push_back(s->t_end);
  }
  ASSERT_GT(expected.size(), 5u);
  Site site("v2_open_yard_nav", true);
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  std::vector<double> got;
  double t = 0.0;
  while (t < 1.0 - 1e-9) {
    const int k = static_cast<int>(std::lround(t / 0.02));
    if (k == 10 || k == 30) {  // two late cycles
      clock.advance(0.05);
      wait_sim(plant, t + 0.05);
      cycle(plant, clock, drive(k, t), 0.0);
    } else {
      cycle(plant, clock, drive(k, t), 0.02);
    }
    t = plant.state().t;
    while (auto s = plant.scan()) {
      EXPECT_LE(s->t_end, t + 1e-9) << "no scan from the controller's future";
      got.push_back(s->t_end);
    }
  }
  ASSERT_EQ(got.size(), expected.size());
  for (std::size_t i = 0; i < got.size(); ++i) EXPECT_NEAR(got[i], expected[i], 1e-9) << "scan " << i;
}

TEST(RealtimePlant, StopFreezesTheSnapshots)
{
  Site site;
  ManualClock clock;
  tb::RealtimePlant plant(site.plant, clock.clock());
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  clock.close();  // the simulator sleeps on the clock: closed, its sleep ends (a running simulator would then sprint)
  plant.stop();
  const double t = plant.state().t, sim = plant.now();
  clock.advance(0.1);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_EQ(plant.now(), sim);
  EXPECT_EQ(plant.state().t, t);
  EXPECT_THROW(plant.step(drive(1, 0.02), 0.02), std::logic_error);
}

TEST(RealtimePlant, LateHandOverTakesEffectLate)
{
  // the controller's computation delays its command: handed over 6 ms into the cycle, the drive starts 6 ms later than
  // a command handed over at the cycle's time, so the base has gone less far at the cycle's end
  const auto x_at_004 = [](double work_s) {
    Site site;
    ManualClock clock;
    tb::RealtimePlant plant(site.plant, clock.clock());
    Closer closer{clock};
    cycle(plant, clock, command(0.0, 0.0), 0.02);
    if (work_s > 0.0) {
      clock.advance(work_s);
      wait_sim(plant, 0.02 + work_s);
    }
    cycle(plant, clock, command(0.02 + work_s, 0.5), 0.02 - work_s);
    return plant.true_state().base.x;
  };
  const double on_time = x_at_004(0.0), late = x_at_004(0.006);
  EXPECT_GT(on_time - late, 1e-6) << "on time " << on_time << ", handed over 6 ms late " << late;
}

TEST(RealtimePlant, TheObserverSeesTheCyclesALateControllerSkips)
{
  // the robot backs away from a crate under one constant command, in a lockstep plant and in real time (equal
  // physics). A late cycle skips two snapshots; the observer has still seen every cycle, the nearest one among them
  CrateCatalog catalog;
  std::vector<double> expected;
  {
    Site lockstep("crate", false, catalog.path);
    for (int k = 0; k < 13; ++k) {
      lockstep.plant.step(command(0.02 * k, -0.3), 0.02);
      expected.push_back(lockstep.plant.ground_truth().min_clearance_m);
    }
  }
  ASSERT_TRUE(std::isfinite(expected[10]));
  ASSERT_LT(expected[10], expected[12] - 1e-6) << "the clearance grows over the skipped cycles";
  Site site("crate", false, catalog.path);
  ManualClock clock;
  std::vector<double> observed;  // written on the simulator's thread; read once it has stopped
  tb::RealtimePlant plant(site.plant, clock.clock(),
                          [&] { observed.push_back(site.plant.ground_truth().min_clearance_m); });
  Closer closer{clock};
  for (int k = 0; k < 10; ++k) cycle(plant, clock, command(0.02 * k, -0.3), 0.02);
  clock.advance(0.06);  // the simulator runs on to 0.26 while the controller is late
  wait_sim(plant, 0.26);
  cycle(plant, clock, command(0.2, -0.3), 0.0);
  ASSERT_EQ(plant.cycles_advanced(), 3);
  clock.close();
  plant.stop();
  ASSERT_GE(observed.size(), expected.size());
  observed.resize(expected.size());
  EXPECT_EQ(observed, expected);
}

TEST(RealtimePlant, SimulatorErrorReachesTheController)
{
  Site site;
  tb::RealtimeClock failing{[] { return 0.0; },
                            [](double) { throw std::runtime_error("the simulator's clock failed"); }};
  tb::RealtimePlant plant(site.plant, failing);
  EXPECT_THROW(plant.step(drive(0, 0.0), 0.02), std::runtime_error);
  EXPECT_THROW(plant.step(drive(1, 0.02), 0.02), std::runtime_error) << "and again";
  plant.stop();  // returns: the thread has ended
}

TEST(RealtimePlant, AnErrorAfterTheLastStepIsKept)
{
  // the observer fails in the third cycle, which the controller never steps to: stop() ends the thread, and the error
  // is there to read
  Site site;
  ManualClock clock;
  int observed = 0;
  tb::RealtimePlant plant(site.plant, clock.clock(), [&] {
    if (++observed == 3) throw std::runtime_error("the observer failed");
  });
  Closer closer{clock};
  cycle(plant, clock, drive(0, 0.0), 0.02);
  cycle(plant, clock, drive(1, 0.02), 0.02);
  EXPECT_FALSE(plant.error());
  clock.advance(0.02);  // the simulator runs the third cycle by itself
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!plant.error() && std::chrono::steady_clock::now() < give_up)
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  clock.close();
  plant.stop();
  ASSERT_TRUE(plant.error());
  try {
    std::rethrow_exception(plant.error());
    FAIL();
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "the observer failed");
  }
}

TEST(RealtimePlant, TheObserverSeesAContactInASkippedCycle)
{
  // the robot drives into the crate and backs off again. With the lockstep plant: the cycle of the first contact, and
  // the first cycle after it without one. In real time the controller is late from the reverse until the contact has
  // ended: it never holds a snapshot with the contact, and the observer has counted it
  CrateCatalog catalog;
  int reverse_at = -1, clear_at = -1;
  {
    Site lockstep("crate", false, catalog.path);
    for (int k = 0; k < 1000 && clear_at < 0; ++k) {
      lockstep.plant.step(command(0.02 * k, reverse_at < 0 ? 0.4 : -0.4), 0.02);
      const bool contact = !lockstep.plant.ground_truth().contacts.empty();
      if (reverse_at < 0 && contact) reverse_at = k + 1;  // the next cycle hands the reverse over
      else if (reverse_at >= 0 && k + 1 > reverse_at + 1 && !contact) clear_at = k + 1;
    }
  }
  ASSERT_GT(reverse_at, 0);
  ASSERT_GT(clear_at, reverse_at + 2) << "the contact lasts a few cycles after the reverse";
  Site site("crate", false, catalog.path);
  ManualClock clock;
  long contact_cycles = 0;  // written on the simulator's thread; read once it has stopped
  tb::RealtimePlant plant(site.plant, clock.clock(),
                          [&] { contact_cycles += site.plant.ground_truth().contacts.empty() ? 0 : 1; });
  Closer closer{clock};
  for (int k = 0; k < reverse_at; ++k) cycle(plant, clock, command(0.02 * k, 0.4), 0.02);
  cycle(plant, clock, command(0.02 * reverse_at, -0.4), 0.02);
  const double t = 0.02 * (reverse_at + 1);
  // the controller is late until the contact has ended; the wall clock runs on meanwhile in small steps (a jump above
  // the pacer's stall limit would restart the schedule, and the simulator would not catch up)
  for (int i = 1; i <= 2 * (clear_at - reverse_at - 1); ++i) {
    clock.advance(0.01);
    wait_sim(plant, t + 0.01 * i);
  }
  cycle(plant, clock, command(t, -0.4), 0.0);
  ASSERT_GT(plant.cycles_advanced(), 1);
  clock.close();
  plant.stop();
  EXPECT_GT(contact_cycles, 1) << "the skipped cycles' contacts were observed";
}

namespace
{
tb::RunOptions realtime_yard()
{
  tb::RunOptions o;
  o.scenario = "v2_open_yard_nav";
  o.realtime = true;
  return o;
}

// Drives straight on at 0.3 m/s for `drive_s` and works `work_ms` of wall time in every cycle.
class Slow : public tb::Controller
{
public:
  Slow(double drive_s, int work_ms) : drive_s_(drive_s), work_ms_(work_ms) {}
  std::string name() const override { return "slow"; }
  void start(const tb::Scenario &, tb::SimRobot & robot) override
  {
    x0_ = robot.state().base.x;
    realtime = robot.realtime();
  }
  bool cycle(tb::SimRobot & robot) override
  {
    if (robot.time() >= drive_s_) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(work_ms_));
    tb::PlantCommand c;
    c.stamp = robot.now();
    c.v = 0.3;
    c.arm.joint_velocity = tb::Vec6::Zero();
    robot.step(c, 0.02);
    ++steps;
    missed += robot.cycles_advanced() - 1;
    most = std::max(most, robot.cycles_advanced());
    driven = robot.state().base.x - x0_;
    return true;
  }
  long steps = 0, missed = 0, most = 0;
  double driven = 0.0;
  bool realtime = false;

private:
  double drive_s_, x0_ = 0.0;
  int work_ms_;
};
}  // namespace

TEST(RealtimeRunner, RefusesTheIdealMode)
{
  tb::RunOptions o = realtime_yard();
  o.mode = tb::PlantMode::Ideal;
  test_support::TurnAndDrive controller;
  EXPECT_THROW(tb::run_scenario(o, controller), std::runtime_error);
}

TEST(RealtimeRunner, ReachesTheOpenYardGoal)
{
  // the test's turn-and-drive controller at 1x: the run takes as long on the wall clock as on the plant's
  test_support::TurnAndDrive controller;
  const auto wall0 = std::chrono::steady_clock::now();
  const tb::RunResult r = tb::run_scenario(realtime_yard(), controller);
  const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  EXPECT_EQ(r.end, "finished");
  ASSERT_EQ(r.goals.size(), 1u);
  ASSERT_TRUE(r.goals[0].reached);
  EXPECT_EQ(r.contact_steps, 0);
  EXPECT_GE(wall_s, 0.95 * r.goals[0].time_s) << "the plant does not run ahead of the wall clock";
}

TEST(RealtimeRunner, SlowControllerMissesCycles)
{
  // a controller that needs 70 ms a cycle: the world does not wait. The plant keeps the last command meanwhile, as a
  // robot's driver does, so the base drives on; and the run counts the cycles the controller missed
  Slow controller(3.0, 70);
  tb::RunOptions o = realtime_yard();
  o.out_dir = (fs::temp_directory_path() / ("site_testbed_realtime_" + std::to_string(::getpid()))).string();
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "finished");
  EXPECT_TRUE(controller.realtime);
  EXPECT_GE(controller.most, 3) << "70 ms of work spans more than three 20 ms cycles";
  EXPECT_GT(controller.missed, controller.steps) << "more cycles missed than taken";
  EXPECT_EQ(r.missed_cycles, controller.missed);
  // every cycle of the 3 s was taken or missed (the last step can end many cycles past them on a busy host)
  EXPECT_GE(static_cast<double>(controller.steps + controller.missed) * 0.02, 3.0 - 1e-9);
  EXPECT_LT(static_cast<double>(controller.steps + controller.missed) * 0.02, 5.0);
  EXPECT_GT(controller.driven, 0.6) << "the base kept driving through the missed cycles";

  // the run's files: the summary says what was missed, and the log has a State frame for every cycle the plant ran,
  // the missed ones too, up to where the simulator stopped
  const auto summary = nlohmann::json::parse(std::ifstream(o.out_dir + "/summary.json"));
  EXPECT_EQ(summary.at("realtime"), true);
  EXPECT_EQ(summary.at("missed_cycles"), r.missed_cycles);
  const double time_s = summary.at("time_s").get<double>();
  EXPECT_GE(time_s, static_cast<double>(controller.steps + controller.missed) * 0.02 - 1e-9);
  tb::RunLogReader log(o.out_dir + "/run.mmlog");
  long states = 0;
  double last_t = 0.0;
  std::string frame;
  while (log.next(frame)) {
    tb::FrameType type;
    nlohmann::json header;
    std::vector<std::vector<float>> blocks;
    std::size_t used = 0;
    ASSERT_TRUE(tb::decode(frame, type, header, blocks, used));
    if (type != tb::FrameType::State) continue;
    ++states;
    EXPECT_NEAR(header.at("t").get<double>(), last_t + 0.02, 1e-9) << "frame " << states;
    last_t = header.at("t").get<double>();
  }
  EXPECT_EQ(states, std::lround(std::floor(time_s / 0.02 + 1e-6))) << "a State frame per 20 ms cycle of the plant";
  EXPECT_GT(states, controller.steps) << "the missed cycles are in the log";
  fs::remove_all(o.out_dir);
}

TEST(RealtimeRunner, AControllerOnTimeMissesFewCycles)
{
  Slow controller(1.0, 0);
  const tb::RunResult r = tb::run_scenario(realtime_yard(), controller);
  EXPECT_EQ(r.end, "finished");
  EXPECT_LT(r.missed_cycles, 25) << "a busy host may cost some cycles, not most of them";
  EXPECT_GT(controller.steps, 25);
}

TEST(RealtimeRunner, ACycleWithoutAStepStillTakesItsTime)
{
  // a controller that returns without stepping: the runner steps for it, and the plant's clock moves on
  class Idle : public tb::Controller
  {
  public:
    std::string name() const override { return "idle"; }
    void start(const tb::Scenario &, tb::SimRobot &) override {}
    bool cycle(tb::SimRobot & robot) override
    {
      time_s = robot.time();
      return ++cycles <= 25;
    }
    int cycles = 0;
    double time_s = 0.0;
  } controller;
  const auto wall0 = std::chrono::steady_clock::now();
  const tb::RunResult r = tb::run_scenario(realtime_yard(), controller);
  const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
  EXPECT_EQ(r.end, "finished");
  EXPECT_GE(controller.time_s, 25 * 0.02 - 1e-9) << "a cycle of the plant, or more, per cycle of the controller";
  EXPECT_GE(wall_s, 0.45);
}

TEST(RealtimeRunner, TimeLimitEndsTheRun)
{
  tb::RunOptions o = realtime_yard();
  o.time_limit_s = 1.0;
  Slow controller(1e9, 0);
  const tb::RunResult r = tb::run_scenario(o, controller);
  EXPECT_EQ(r.end, "time limit");
  EXPECT_FALSE(r.goals[0].reached);
}
