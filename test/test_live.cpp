// A live session, through its socket.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <unistd.h>

#include "site_testbed/frames.hpp"
#include "site_testbed/live.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/run_log.hpp"
#include "site_testbed/scenario.hpp"

#include "stream_client.hpp"

namespace tb = site_testbed;
using nlohmann::json;
using test_support::Frame;
using test_support::StreamClient;
using Type = tb::FrameType;

namespace
{
// Drives straight on at 0.3 m/s.
class Driver : public tb::Controller
{
public:
  std::string name() const override { return "driver"; }
  void start(const tb::Scenario & scenario, tb::SimRobot &) override
  {
    if (scenario.name == refuses) throw std::runtime_error("not this one");
    ++starts;
    cycles = 0;
    fail = false;
  }
  bool cycle(tb::SimRobot & robot) override
  {
    if (fail) throw std::runtime_error("lost its way");
    if (slow_s > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(slow_s));
    while (robot.scan()) ++scans;
    ++cycles;
    if (idle) return false;
    tb::PlantCommand c;
    c.stamp = robot.now();
    c.v = 0.3;
    robot.step(c, 0.02);
    return true;
  }
  void end() override { ++ends; }

  std::atomic<int> starts{0}, ends{0}, cycles{0}, scans{0};
  std::atomic<bool> fail{false}, idle{false};
  double slow_s = 0.0;
  std::string refuses;
};

// The same, with a part of its own in the stream.
class TalkingDriver : public Driver, public tb::LiveController
{
public:
  json describe() const override
  {
    if (throws == 'd') throw std::runtime_error("no words");
    return {{"capabilities", {"ping"}}};
  }
  json status() const override
  {
    if (throws == 't') throw std::runtime_error("no words");
    if (ended) ++calls_after_end;
    return {{"cycles", cycles.load()}};
  }
  void start(const tb::Scenario & scenario, tb::SimRobot & robot) override
  {
    ended = false;
    Driver::start(scenario, robot);
    if (throws == 's') throw 5;  // not a std::exception
  }
  void end() override
  {
    Driver::end();
    frames.push_back(tb::encode(Type::Goal, {{"last", "words"}}, {}));
    ended = true;
  }
  std::optional<json> command(const json & c, tb::SimRobot & robot) override
  {
    if (c.at("cmd") == "ping") {
      frames.push_back(tb::encode(Type::Goal, {{"pinged", pings++}}, {}));
      return json{{"event", "pong"}, {"t", robot.time()}};
    }
    if (c.at("cmd") == "fail") {
      fail = true;
      return json{{"event", "failing"}};
    }
    if (c.at("cmd") == "refuse") throw std::runtime_error("not now");
    return std::nullopt;
  }
  bool cycle(tb::SimRobot & robot) override
  {
    const bool more = Driver::cycle(robot);
    frames.push_back(tb::encode(Type::Plans, {{"cycle", cycles.load()}}, {std::vector<float>(plan_floats)}));
    return more;
  }
  std::vector<std::string> take_frames() override { return std::exchange(frames, {}); }
  std::vector<std::string> resync_frames() const override
  {
    if (ended) ++calls_after_end;
    return {tb::encode(Type::Route, {{"of", "before"}}, {})};
  }

  std::vector<std::string> frames;
  int pings = 0;
  std::size_t plan_floats = 0;
  std::atomic<char> throws{0};  // 's': start, 'd': describe, 't': status
  bool ended = false;
  mutable std::atomic<int> calls_after_end{0};
};

// The session on a thread of its own, for the test's life.
struct Running
{
  explicit Running(tb::Controller & controller, tb::LiveOptions options = plain())
  : session([&] {
      options.port = 0;
      return options;
    }(), controller), thread([this] {
      try {
        session.serve(stop);
      } catch (const std::exception & e) {
        failure = e.what();
      }
    })
  {
  }
  ~Running() { end(); }
  void end()
  {
    stop = true;
    if (thread.joinable()) thread.join();
  }
  static tb::LiveOptions plain()
  {
    tb::LiveOptions o;
    o.lidar = false;
    return o;
  }
  std::atomic<bool> stop{false};
  std::string failure;  // serve()'s, after end()
  tb::LiveSession session;
  std::thread thread;
};

// A client that has said hello.
struct Client : StreamClient
{
  explicit Client(const Running & r, int receive_buffer = 0) : StreamClient(r.session.port(), receive_buffer)
  {
    Frame f;
    EXPECT_TRUE(next(f));
    EXPECT_EQ(f.type, Type::Hello);
    server = f.header;
    control({{"cmd", "hello"}, {"schema", tb::kSchemaVersion}});
  }
  // Resets and takes the new run's header and first State.
  json reset(const std::string & scenario = "v2_open_yard_nav", int seed = 1)
  {
    control({{"cmd", "reset"}, {"scenario", scenario}, {"seed", seed}});
    Frame f, state;
    EXPECT_TRUE(next_of(Type::Hello, f, 20.0));
    EXPECT_TRUE(next(state));
    EXPECT_EQ(state.type, Type::State);
    EXPECT_EQ(state.header.at("t"), 0.0);
    return f.header;
  }
  // The reason of the next error event.
  std::string error()
  {
    Frame f;
    return next_event("error", f) ? f.header.at("reason").get<std::string>() : "no error came";
  }
  // Nothing more comes for a while.
  bool silent(double s = 0.3)
  {
    Frame f;
    return !next(f, s) && !closed;
  }
  json server;
};

bool contains(const std::string & text, const std::string & part) { return text.find(part) != std::string::npos; }
}  // namespace

TEST(Live, HelloThenScenariosThenReset)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  EXPECT_EQ(client.server.at("scenarios").get<std::vector<std::string>>(), tb::ScenarioCatalog().names());
  client.control({{"cmd", "list_scenarios"}});
  Frame f;
  ASSERT_TRUE(client.next_event("scenarios", f));
  EXPECT_EQ(f.header.at("scenarios"), client.server.at("scenarios"));
  EXPECT_EQ(driver.starts, 0);
  const json hello = client.reset("v2_unknown_pallet_nav", 3);
  EXPECT_EQ(hello.at("scenario"), "v2_unknown_pallet_nav");
  EXPECT_EQ(hello.at("seed"), 3);
  EXPECT_EQ(hello.at("mode"), "realistic");
  EXPECT_EQ(hello.at("lidar"), false);
  EXPECT_EQ(hello.at("controller"), (json{{"name", "driver"}}));
  EXPECT_EQ(hello.at("site_boxes").size(), 604u);
  EXPECT_NE(hello.at("start").at(0), tb::ScenarioCatalog().get("v2_unknown_pallet_nav").start.x) << "the seed's nudge";
  EXPECT_TRUE(client.silent()) << "a new run is paused";
  EXPECT_EQ(driver.starts, 1);
}

TEST(Live, StepAdvancesExactlyNCycles)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "step"}, {"n", 5}});
  Frame f;
  for (int i = 1; i <= 5; ++i) {
    ASSERT_TRUE(client.next(f));
    ASSERT_EQ(f.type, Type::State);
    EXPECT_NEAR(f.header.at("t").get<double>(), 0.02 * i, 1e-9);
  }
  EXPECT_TRUE(client.silent());
  client.control({{"cmd", "step"}});  // one, without a number
  ASSERT_TRUE(client.next(f));
  EXPECT_NEAR(f.header.at("t").get<double>(), 0.12, 1e-9);
  EXPECT_TRUE(client.silent());
  client.control({{"cmd", "step"}, {"n", 500}});  // two at once: both
  client.control({{"cmd", "step"}, {"n", 500}});
  const auto states = [&] {
    int n = 0;
    while (client.next(f, 1.0)) n += f.type == Type::State;
    return n;
  };
  EXPECT_EQ(states(), 1000);
  client.control({{"cmd", "step"}, {"n", 500}});
  client.control({{"cmd", "pause"}});
  EXPECT_LT(states(), 500) << "a pause ends them";
}

TEST(Live, AResetPausesARun)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}});
  Frame f;
  ASSERT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") > 0.1; }, f));
  client.reset();
  EXPECT_TRUE(client.silent());
  // a run begun and paused in one breath
  client.control({{"cmd", "reset"}, {"scenario", "v2_door_105_nav"}});
  client.control({{"cmd", "run"}});
  client.control({{"cmd", "pause"}});
  ASSERT_TRUE(client.next_of(Type::Hello, f));
  EXPECT_EQ(f.header.at("scenario"), "v2_door_105_nav");
  ASSERT_TRUE(client.next_of(Type::State, f));
  EXPECT_EQ(f.header.at("t"), 0.0);
  EXPECT_TRUE(client.silent());
}

TEST(Live, RunIsPacedAndPauseStops)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}, {"speed", 2.0}});
  const auto from = std::chrono::steady_clock::now();
  Frame f;
  ASSERT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") >= 2.0; }, f));
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count();
  EXPECT_GT(wall, 0.9) << "2 s of simulation at twice the speed";
  EXPECT_LT(wall, 1.5);
  client.control({{"cmd", "pause"}});
  while (client.next(f, 0.2)) {
  }
  const int cycles = driver.cycles;
  EXPECT_TRUE(client.silent());
  EXPECT_EQ(driver.cycles, cycles);
}

TEST(Live, RunAtSpeedZeroIsNotPaced)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  const auto from = std::chrono::steady_clock::now();
  client.control({{"cmd", "run"}, {"speed", 0}});
  Frame f;
  ASSERT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") >= 10.0; }, f));
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count(), 5.0);
}

TEST(Live, TheSameCommandsGiveTheSameStates)
{
  const auto run = [](bool paced) {
    Driver driver;
    Running r(driver);
    Client client(r);
    client.reset("v2_worker_crossing_nav", 7);
    if (paced) client.control({{"cmd", "run"}, {"speed", 3.0}});
    else client.control({{"cmd", "step"}, {"n", 100}});
    std::vector<std::vector<std::vector<float>>> states;
    Frame f;
    while (states.size() < 100 && client.next_of(Type::State, f)) states.push_back(f.blocks);
    return states;
  };
  const auto a = run(false), b = run(true);
  ASSERT_EQ(a.size(), 100u);
  EXPECT_EQ(a, b);
}

TEST(Live, ScansArriveWithTheLidarOnAndTheControllerGetsThemToo)
{
  Driver driver;
  tb::LiveOptions o;
  Running r(driver, o);
  Client client(r);
  EXPECT_EQ(client.reset().at("lidar"), true);
  client.control({{"cmd", "step"}, {"n", 101}});
  int scans = 0;
  double t = 0.0;
  Frame f;
  while (t < 2.02 - 1e-9 && client.next(f)) {
    if (f.type == Type::State) t = f.header.at("t");
    if (f.type != Type::Scan) continue;
    ++scans;
    EXPECT_LE(f.header.at("t").get<double>(), t + 1e-9) << "after the State of the cycle it ended in";
    EXPECT_GT(f.blocks.at(1).size(), 1000u);
  }
  EXPECT_NEAR(scans, 20, 1);
  r.end();
  EXPECT_NEAR(driver.scans, scans, 1) << "the last one may wait for the controller's next cycle";
}

TEST(Live, AMovedBodyShowsInTheNextState)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  const json hello = client.reset();
  client.control({{"cmd", "move_body"}, {"name", "reserved/1"}, {"center", {-3.0, 2.0, 0.9}}, {"yaw", 0.4}});
  Frame f;
  ASSERT_TRUE(client.next(f)) << "at once, also while paused";
  ASSERT_EQ(f.type, Type::State);
  EXPECT_EQ(f.header.at("bodies"), (json{{"reserved/1", -3.0, 2.0, 0.9, 0.4}}));
}

TEST(Live, TheControllersPartIsInHelloAndState)
{
  TalkingDriver driver;
  Running r(driver);
  Client client(r);
  EXPECT_EQ(client.reset().at("controller"), (json{{"name", "driver"}, {"capabilities", {"ping"}}}));
  client.control({{"cmd", "step"}, {"n", 2}});
  Frame f;
  for (int i = 1; i <= 2; ++i) {
    ASSERT_TRUE(client.next_of(Type::State, f));
    EXPECT_EQ(f.header.at("controller"), (json{{"cycles", i}}));
    ASSERT_TRUE(client.next(f));
    EXPECT_EQ(f.type, Type::Plans) << "the controller's frames follow the State of their cycle";
    EXPECT_EQ(f.header.at("cycle"), i);
  }
}

TEST(Live, AControllersCommandIsAnsweredAlsoWhilePaused)
{
  TalkingDriver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "ping"}});
  Frame f;
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.header, (json{{"event", "pong"}, {"t", 0.0}}));
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::Goal) << "its frames, right after the answer";
  client.control({{"cmd", "refuse"}});
  EXPECT_TRUE(contains(client.error(), "not now"));
  client.control({{"cmd", "ping"}});
  EXPECT_TRUE(client.next_event("pong", f)) << "a refused command changes nothing";
}

TEST(Live, AWrongCommandIsAnErrorAndChangesNothing)
{
  Driver driver;
  Running r(driver);
  StreamClient early(r.session.port());
  Frame f;
  ASSERT_TRUE(early.next(f));
  early.control({{"cmd", "reset"}, {"scenario", "v2_open_yard_nav"}});
  ASSERT_TRUE(early.next_event("error", f));
  EXPECT_TRUE(contains(f.header.at("reason"), "hello"));
  early.leave();

  Client client(r);
  for (const char * c : {"run", "step", "move_body", "submit_goal"}) {
    client.control({{"cmd", c}});
    EXPECT_TRUE(contains(client.error(), "reset")) << c;
  }
  client.reset();
  client.control({{"cmd", "step"}, {"n", 2}});
  ASSERT_TRUE(client.next_of(Type::State, f));
  ASSERT_TRUE(client.next_of(Type::State, f));
  const std::vector<std::pair<json, std::string>> wrong = {
    {{{"cmd", "fly"}}, "fly"},
    {json::array({1, 2}), "cmd"},
    {{{"cmd", 5}}, "cmd"},
    {{{"cmd", "step"}, {"n", 0}}, "500"},
    {{{"cmd", "step"}, {"n", 1000000}}, "500"},
    {{{"cmd", "step"}, {"n", 2.5}}, "500"},
    {{{"cmd", "run"}, {"speed", -1.0}}, "speed"},
    {{{"cmd", "run"}, {"speed", "fast"}}, "speed"},
    {{{"cmd", "reset"}}, "scenario"},
    {{{"cmd", "reset"}, {"scenario", "nowhere"}}, "nowhere"},
    {{{"cmd", "reset"}, {"scenario", "v2_open_yard_nav"}, {"seed", -4}}, "seed"},
    {{{"cmd", "move_body"}, {"name", "reserved/9"}, {"center", {0, 0, 1}}}, "reserved/9"},
    {{{"cmd", "move_body"}, {"name", "reserved/0"}, {"center", {0, 1}}}, "center"},
    {{{"cmd", "move_body"}, {"name", "reserved/0"}, {"center", {0, "a", 1}}}, "center"},
    {{{"cmd", "move_body"}, {"center", {0, 0, 1}}}, "name"},
  };
  for (const auto & [command, reason] : wrong) {
    client.control(command);
    const std::string got = client.error();
    EXPECT_TRUE(contains(got, reason)) << command << ": " << got;
  }
  EXPECT_EQ(client.skipped, 0) << "nothing but the errors";
  client.control({{"cmd", "step"}});
  ASSERT_TRUE(client.next(f));
  EXPECT_NEAR(f.header.at("t").get<double>(), 0.06, 1e-9) << "the run as it was";
  EXPECT_EQ(driver.starts, 1);
}

TEST(Live, AnotherSchemaIsRefused)
{
  Driver driver;
  Running r(driver);
  for (const json & schema : {json(2), json("3"), json(3.5), json()}) {
    StreamClient client(r.session.port());
    Frame f;
    ASSERT_TRUE(client.next(f));
    client.control({{"cmd", "hello"}, {"schema", schema}});
    ASSERT_TRUE(client.next_event("error", f)) << schema;
    EXPECT_TRUE(contains(f.header.at("reason"), "schema"));
    EXPECT_FALSE(client.next(f, 2.0));
    EXPECT_TRUE(client.closed) << schema;
  }
}

TEST(Live, AClientThatLeavesPausesTheRunAndTheNextOneFindsIt)
{
  TalkingDriver driver;
  Running r(driver);
  double t = 0.0;
  {
    Client client(r);
    client.reset("v2_low_beam_123_nav");
    client.control({{"cmd", "move_body"}, {"name", "reserved/0"}, {"center", {3.0, 2.0, 0.9}}});
    client.control({{"cmd", "run"}, {"speed", 4.0}});
    Frame f;
    ASSERT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") >= 0.5; }, f));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const int cycles = driver.cycles;
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(driver.cycles, cycles) << "paused";

  Client client(r);
  Frame f;
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::Hello);
  EXPECT_EQ(f.header.at("scenario"), "v2_low_beam_123_nav");
  ASSERT_TRUE(client.next(f));
  ASSERT_EQ(f.type, Type::State);
  t = f.header.at("t");
  EXPECT_NEAR(t, 0.02 * cycles, 1e-9);
  EXPECT_EQ(f.header.at("bodies").size(), 1u);
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::Route);
  EXPECT_EQ(f.header.at("of"), "before");
  EXPECT_TRUE(client.silent());
  client.control({{"cmd", "step"}});
  ASSERT_TRUE(client.next_of(Type::State, f));
  EXPECT_NEAR(f.header.at("t").get<double>(), t + 0.02, 1e-9);
  EXPECT_EQ(driver.starts, 1);
}

TEST(Live, ASecondClientWaits)
{
  Driver driver;
  Running r(driver);
  auto first = std::make_unique<Client>(r);
  first->reset();
  StreamClient second(r.session.port());
  Frame f;
  EXPECT_FALSE(second.next(f, 0.3));
  first->control({{"cmd", "step"}});
  EXPECT_TRUE(first->next_of(Type::State, f)) << "undisturbed";
  first.reset();
  ASSERT_TRUE(second.next(f));
  EXPECT_EQ(f.type, Type::Hello);
}

TEST(Live, AClientThatNeverSaysHelloIsSentAway)
{
  Driver driver;
  Running r(driver);
  StreamClient mute(r.session.port());
  Frame f;
  ASSERT_TRUE(mute.next(f));
  EXPECT_FALSE(mute.next(f, 8.0));
  EXPECT_TRUE(mute.closed);
}

TEST(Live, AControllerThatThrowsEndsTheRunNotTheSession)
{
  TalkingDriver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}, {"speed", 0}});
  client.control({{"cmd", "fail"}});
  Frame f;
  ASSERT_TRUE(client.next_event("run_stopped", f));
  EXPECT_TRUE(contains(f.header.at("reason"), "lost its way"));
  EXPECT_GE(f.header.at("t").get<double>(), 0.0);
  EXPECT_EQ(driver.ends, 1) << "ended, as after any run";
  client.control({{"cmd", "run"}});
  EXPECT_TRUE(contains(client.error(), "reset"));
  client.control({{"cmd", "ping"}});
  EXPECT_TRUE(contains(client.error(), "reset"));
  client.reset();
  EXPECT_EQ(driver.starts, 2);
  EXPECT_EQ(driver.ends, 1);
  client.control({{"cmd", "step"}});
  EXPECT_TRUE(client.next_of(Type::State, f));
  client.reset();
  EXPECT_EQ(driver.ends, 2) << "a reset ends the run before it";
  r.end();
  EXPECT_EQ(driver.ends, 3) << "and the server's end the last";
}

TEST(Live, AClientThatComesAfterAFailureIsToldOfIt)
{
  TalkingDriver driver;
  Running r(driver);
  {
    Client client(r);
    client.reset();
    client.control({{"cmd", "step"}, {"n", 3}});
    client.control({{"cmd", "fail"}});
    client.control({{"cmd", "step"}});
    Frame f;
    ASSERT_TRUE(client.next_event("run_stopped", f));
  }
  Client later(r);
  Frame f;
  ASSERT_TRUE(later.next(f));
  EXPECT_EQ(f.type, Type::Hello);
  ASSERT_TRUE(later.next(f));
  EXPECT_EQ(f.type, Type::State);
  EXPECT_FALSE(f.header.contains("controller"));
  ASSERT_TRUE(later.next(f));
  EXPECT_EQ(f.header.at("event"), "run_stopped");
  EXPECT_TRUE(contains(f.header.at("reason"), "lost its way"));
  EXPECT_TRUE(later.silent());
  EXPECT_EQ(driver.calls_after_end, 0) << "the controller is not asked after its end";
}

TEST(Live, TheControllersLastFramesBelongToItsRun)
{
  TalkingDriver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "reset"}, {"scenario", "v2_door_105_nav"}});
  Frame f;
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::Goal) << "what end() made, before the next run's header";
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::Hello);
  ASSERT_TRUE(client.next(f));
  EXPECT_EQ(f.type, Type::State);
  EXPECT_TRUE(client.silent()) << "and nothing of it after";
}

TEST(Live, AControllerThatCannotStartLeavesNoRun)
{
  for (const char what : {'s', 'd', 't'}) {
    TalkingDriver driver;
    Running r(driver);
    {
      Client client(r);
      client.reset();
      driver.throws = what;
      client.control({{"cmd", "reset"}, {"scenario", "v2_door_105_nav"}});
      Frame f;
      ASSERT_TRUE(client.next_event("run_stopped", f)) << what;
      EXPECT_TRUE(contains(f.header.at("reason"), "v2_door_105_nav"));
      client.control({{"cmd", "step"}});
      EXPECT_TRUE(contains(client.error(), "reset")) << what;
    }
    Client later(r);
    EXPECT_TRUE(later.silent()) << what << ": no run to show";
    driver.throws = 0;
    later.reset();
    EXPECT_EQ(driver.starts - driver.ends, 1) << what;
  }
}

TEST(Live, AControllerThatHasFinishedLetsTheRobotStand)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "step"}, {"n", 50}});
  Frame f;
  for (int i = 0; i < 50; ++i) ASSERT_TRUE(client.next_of(Type::State, f));
  driver.idle = true;
  client.control({{"cmd", "step"}, {"n", 100}});
  Frame settled;
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(client.next_of(Type::State, f));
    if (i == 60) settled = f;
  }
  EXPECT_NEAR(f.header.at("t").get<double>(), 3.0, 1e-9) << "time goes on";
  EXPECT_NEAR(f.blocks[0][0], settled.blocks[0][0], 2e-3);
  EXPECT_NEAR(f.blocks[0][1], settled.blocks[0][1], 2e-3);
}

TEST(Live, AContactIsReportedOnce)
{
  Driver driver;
  Running r(driver);
  Client client(r);
  const json hello = client.reset();
  const double x = hello.at("start").at(0), y = hello.at("start").at(1), yaw = hello.at("start").at(2);
  client.control({{"cmd", "move_body"}, {"name", "reserved/0"},
                  {"center", {x + 1.6 * std::cos(yaw), y + 1.6 * std::sin(yaw), 0.9}}, {"yaw", yaw}});
  client.control({{"cmd", "step"}, {"n", 400}});
  Frame f;
  ASSERT_TRUE(client.next_event("contact", f));
  EXPECT_EQ(f.header.at("other_geom"), "reserved/0");
  EXPECT_TRUE(contains(f.header.at("robot_geom"), "robot/"));
  int more = 0;
  while (client.next(f, 0.5))
    if (f.type == Type::Event && f.header.at("event") == "contact") ++more;
  EXPECT_EQ(more, 0) << "pushing on is the same contact";
}

TEST(Live, ASlowControllerIsToldAsBehind)
{
  Driver driver;
  driver.slow_s = 0.03;  // per cycle of 0.02 s
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}});
  Frame f;
  ASSERT_TRUE(client.next_event("behind", f));
  EXPECT_EQ(f.header.at("requested_speed"), 1.0);
  EXPECT_GT(f.header.at("achieved_speed").get<double>(), 0.1);
  EXPECT_LT(f.header.at("achieved_speed").get<double>(), 0.8);
  client.control({{"cmd", "pause"}});
  const auto from = std::chrono::steady_clock::now();
  while (client.next(f, 0.2)) {
  }
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count(), 1.0) << "still answers at once";
}

TEST(Live, ASlowCycleIsMadeUpFor)
{
  struct Hiccups : Driver
  {
    bool cycle(tb::SimRobot & robot) override
    {
      slow_s = cycles % 20 == 19 ? 0.1 : 0.0;  // a quarter of the time, in lumps
      return Driver::cycle(robot);
    }
  } driver;
  Running r(driver);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}});
  const auto from = std::chrono::steady_clock::now();
  Frame f;
  bool behind = false;
  do {
    ASSERT_TRUE(client.next(f));
    behind = behind || (f.type == Type::Event && f.header.at("event") == "behind");
  } while (f.type != Type::State || f.header.at("t") < 4.0);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - from).count(), 4.4);
  EXPECT_FALSE(behind);
}

TEST(Live, ASlowReaderIsToldWhatWasDropped)
{
  TalkingDriver driver;
  driver.plan_floats = 64 * 1024;
  Running r(driver);
  Client client(r, 8192);
  client.reset();
  client.control({{"cmd", "step"}, {"n", 200}});  // 50 MiB of plans
  while (driver.cycles < 200) std::this_thread::sleep_for(std::chrono::milliseconds(20));  // and does not read
  client.control({{"cmd", "ping"}});
  client.control({{"cmd", "pause"}});
  Frame f;
  long came = 0, told = 0;
  bool pinged = false;
  while (client.next(f, 1.5)) {
    if (f.type == Type::State || f.type == Type::Plans) ++came;
    if (f.type == Type::Goal) pinged = true;
    if (f.type == Type::Event && f.header.at("event") == "dropped") told += f.header.at("frames").get<long>();
  }
  EXPECT_FALSE(client.closed);
  EXPECT_TRUE(pinged) << "a goal is never dropped";
  EXPECT_GT(told, 0);
  EXPECT_EQ(told, 2 * driver.cycles - came) << "every lost frame is told in the end (a State and a plan a cycle)";
}

TEST(Live, TheLogHoldsTheFramesThatWereSent)
{
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("site_testbed_live_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  TalkingDriver driver;
  tb::LiveOptions o;
  o.log = (dir / "run.mmlog").string();
  Running r(driver, o);
  Client client(r);
  std::vector<std::string> sent;
  const json hello = client.reset();
  client.control({{"cmd", "ping"}});
  client.control({{"cmd", "step"}, {"n", 30}});
  Frame f;
  int states = 0;
  while (client.next(f, 1.0)) {
    sent.push_back(tb::encode(f.type, f.header, f.blocks));
    states += f.type == Type::State;
  }
  EXPECT_EQ(states, 30);
  tb::RunLogReader first(o.log);  // on the disk at the pause
  EXPECT_EQ(first.header(), hello);
  std::vector<std::string> logged;
  std::string frame;
  while (first.next(frame)) logged.push_back(frame);
  ASSERT_GE(logged.size(), sent.size());
  EXPECT_EQ(std::vector<std::string>(logged.end() - static_cast<long>(sent.size()), logged.end()), sent)
    << "after the header and the first State";
  client.reset("v2_door_105_nav");
  r.end();
  EXPECT_EQ(tb::RunLogReader((dir / "run-2.mmlog").string()).header().at("scenario"), "v2_door_105_nav");
  EXPECT_EQ(tb::RunLogReader(o.log).header(), hello) << "the first run's is kept";
  fs::remove_all(dir);
}

TEST(Live, ALogThatCannotBeWrittenDoesNotHoldTheRun)
{
  Driver driver;
  tb::LiveOptions o = Running::plain();
  o.log = "/no/such/directory/run.mmlog";
  Running r(driver, o);
  Client client(r);
  client.control({{"cmd", "reset"}, {"scenario", "v2_open_yard_nav"}});
  Frame f;
  ASSERT_TRUE(client.next_event("warning", f));
  EXPECT_TRUE(contains(f.header.at("reason"), "log"));
  client.control({{"cmd", "step"}});
  EXPECT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") > 0.0; }, f));
  r.end();
  EXPECT_TRUE(contains(r.failure, "log"));
}

TEST(Live, AnIncompleteLogIsToldAtTheEnd)
{
  if (!std::filesystem::exists("/dev/full")) GTEST_SKIP() << "no /dev/full";
  Driver driver;
  tb::LiveOptions o = Running::plain();
  o.log = "/dev/full";
  Running r(driver, o);
  Client client(r);
  client.reset();
  client.control({{"cmd", "run"}});
  Frame f;
  EXPECT_TRUE(client.next_where([](const Frame & g) { return g.type == Type::State && g.header.at("t") > 0.1; }, f));
  r.end();  // in the middle of the run
  EXPECT_TRUE(contains(r.failure, "log")) << r.failure;
  EXPECT_EQ(driver.ends, 1);
}
