#include "site_testbed/live.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include "site_testbed/frames.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/run_log.hpp"
#include "site_testbed/scenario.hpp"

#include "session_frames.hpp"
#include "stream_server.hpp"

namespace site_testbed
{
namespace
{
using nlohmann::json;

constexpr int kMaxStepCycles = 500;       // 10 s of simulation per step command
constexpr double kHelloTimeoutS = 5.0;    // a client that has not said hello by then makes room for another
constexpr double kMaxWorkS = 0.05;        // wall time spent on cycles before the client is heard again
constexpr double kMaxLagS = 0.5;          // a paced run this far behind the wall clock gives the lag up
constexpr double kLogFlushS = 5.0;        // a running log reaches the disk at least this often
constexpr double kReportS = 1.0;          // "behind" and "dropped" at most this often
constexpr double kContactGapS = 1.0;      // a robot that chatters against something has one contact, not many
constexpr std::size_t kScansKept = 10;    // the controller's unread scans (1 s of them)

double now_s() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

double number(const json & c, const char * key, std::optional<double> fallback)
{
  if (!c.contains(key) && fallback) return *fallback;
  if (!c.contains(key) || !c.at(key).is_number()) throw std::invalid_argument(std::string(key) + " must be a number");
  return c.at(key).get<double>();
}

std::string text(const json & c, const char * key)
{
  if (!c.contains(key) || !c.at(key).is_string()) throw std::invalid_argument(std::string(key) + " must be a string");
  return c.at(key).get<std::string>();
}

// <dir>/run.mmlog, then <dir>/run-2.mmlog, ...
std::string numbered(const std::string & path, int n)
{
  if (n == 1) return path;
  const std::filesystem::path p(path);
  return (p.parent_path() / (p.stem().string() + "-" + std::to_string(n) + p.extension().string())).string();
}
}  // namespace

struct LiveSession::Impl
{
  Impl(const LiveOptions & o, Controller & c)
  : options(o), controller(c), live(dynamic_cast<LiveController *>(&c)),
    catalog(o.catalog.empty() ? ScenarioCatalog() : ScenarioCatalog(o.catalog)),
    profile(load_profile(data_dir() + "/robot/profile.yaml")), server(o.port, 4u << 20, o.any_address)
  {
  }
  ~Impl() { end_controller(); }

  void iterate(int timeout_ms)
  {
    if (server.poll(timeout_ms)) {  // a new client: it says hello before anything else
      halt();
      greeted = false;
      connected_at = now_s();
      dropped_told = server.dropped();
      server.send(connect_hello(options.mode, catalog));
    }
    for (const json & c : server.take_controls()) {
      try {
        handle(c);
      } catch (const std::exception & e) {
        error(e.what());
      } catch (...) {
        error("the controller failed");
      }
      if (!server.connected()) break;
    }
    if (!server.connected()) {
      halt();
      return;
    }
    if (!greeted && now_s() - connected_at > kHelloTimeoutS) {
      server.disconnect();
      return;
    }
    if (running) advance();
    if (server.dropped() > dropped_told && now_s() - dropped_told_at >= kReportS) {
      dropped_told_at = now_s();
      event({{"event", "dropped"}, {"frames", server.dropped() - dropped_told}, {"t", time()}});
      dropped_told = server.dropped();
    }
    if (running && now_s() - log_flushed_at >= kLogFlushS) flush_log();
  }

  // How long the next poll may wait: until the next cycle is due.
  int wait_ms() const
  {
    if (!running) return 20;
    if (steps_left > 0 || speed == 0.0) return 0;
    return static_cast<int>(std::ceil(1000.0 * std::clamp(wall0 + (time() - sim0) / speed - now_s(), 0.0, 0.02)));
  }

  void handle(const json & c)
  {
    if (!c.is_object()) throw std::invalid_argument("a command is an object with \"cmd\"");
    const std::string cmd = text(c, "cmd");
    if (cmd == "hello") {
      if (!c.contains("schema") || !c.at("schema").is_number_integer() || c.at("schema") != kSchemaVersion) {
        error("the server speaks schema " + std::to_string(kSchemaVersion));
        server.disconnect();
        return;
      }
      greeted = true;
      if (!plant) return;
      if (live && started) live->take_frames();  // for the client before
      server.send(hello);
      server.send(state());
      if (live && started)
        for (const std::string & f : live->resync_frames()) server.send(f);
      if (!started) server.send(run_stopped());
      return;
    }
    if (!greeted) throw std::invalid_argument("say hello with the schema first");
    if (cmd == "list_scenarios") {
      event({{"event", "scenarios"}, {"scenarios", catalog.names()}});
      return;
    }
    if (cmd == "reset") {
      reset(c);
      return;
    }
    if (cmd == "pause") {
      halt();
      return;
    }
    if (!started) throw std::invalid_argument(cmd + ": no run to do it in, reset to a scenario first");
    if (cmd == "run") {
      const double wanted = number(c, "speed", 1.0);
      if (!(wanted >= 0.0)) throw std::invalid_argument("speed must not be negative (0: as fast as it goes)");
      speed = wanted;
      steps_left = 0;
      running = true;
      anchor();
    } else if (cmd == "step") {
      const double n = number(c, "n", 1.0);
      if (n != std::floor(n) || n < 1.0 || n > kMaxStepCycles)
        throw std::invalid_argument("n must be a whole number from 1 to " + std::to_string(kMaxStepCycles));
      steps_left += static_cast<long>(n);
      running = true;
    } else if (cmd == "move_body") {
      const std::string name = text(c, "name");
      Eigen::Vector3d center;
      if (!c.contains("center") || !c.at("center").is_array() || c.at("center").size() != 3)
        throw std::invalid_argument("center must be [x, y, z]");
      for (int i = 0; i < 3; ++i) {
        if (!c.at("center").at(static_cast<std::size_t>(i)).is_number()) throw std::invalid_argument("center must be [x, y, z]");
        center(i) = c.at("center").at(static_cast<std::size_t>(i)).get<double>();
      }
      plant->move_body(name, center, number(c, "yaw", 0.0));
      send(state());
    } else {
      const auto answer = live ? live->command(c, *robot) : std::nullopt;
      if (!answer) throw std::invalid_argument("unknown command " + cmd);
      event(*answer);
      forward_controller_frames();
    }
  }

  void reset(const json & c)
  {
    const Scenario scenario = catalog.get(text(c, "scenario"));
    if (c.contains("seed") && !c.at("seed").is_number_unsigned()) throw std::invalid_argument("seed must be a whole number from 0");
    const auto seed = c.value("seed", uint64_t{1});
    const Pose2 start = perturbed_start(scenario.start, seed);
    auto next = std::make_unique<Plant>(profile, site_model_path(scenario), options.mode);
    next->reset(to_setup(scenario), start, start_joints(scenario, profile), seed);
    if (options.lidar) next->enable_lidar();

    // the run before ends only now: a scenario that cannot be set up leaves it as it was
    halt();
    end_controller();
    close_log();
    robot.reset();
    scans.clear();
    fresh_scans.clear();
    contact_at = -1e9;
    plant = std::move(next);
    robot = std::make_unique<SimRobot>(*plant, [this] { take_scans(); });
    robot->scans_ = &scans;
    started = true;
    std::string failure;
    try {
      controller.start(scenario, *robot);
      json about = live ? live->describe() : json::object();
      about["name"] = controller.name();
      const json header = session_header(scenario, *plant, start,
                                         {{"catalog", catalog.path()}, {"seed", seed},
                                          {"mode", options.mode == PlantMode::Realistic ? "realistic" : "ideal"},
                                          {"perturb_start", true}, {"lidar", options.lidar}},
                                         about);
      const std::string first = state();
      hello = encode(FrameType::Hello, header, {});
      server.send(hello);
      open_log(header);
      send(first);
      forward_controller_frames();
      return;
    } catch (const std::exception & e) {
      failure = e.what();
    } catch (...) {
      failure = "the controller failed";
    }
    // no run at all then, neither the one before nor this one
    stop_run("the controller cannot start on " + scenario.name + ": " + failure);
    close_log();
    robot.reset();
    plant.reset();
    hello.clear();
  }

  void advance()
  {
    const double until = now_s() + kMaxWorkS;
    if (steps_left > 0) {
      while (running && steps_left > 0 && now_s() < until) {
        cycle();
        --steps_left;
      }
      if (steps_left <= 0) halt();
      return;
    }
    if (speed == 0.0) {
      while (running && now_s() < until) cycle();
      return;
    }
    const auto due = [&] { return time() - sim0 < speed * (now_s() - wall0); };
    while (running && due() && now_s() < until) cycle();
    // a slow cycle is made up for by the next ones; a lag that has grown all the same is given up
    const double wall = now_s() - wall0;
    if (running && wall - (time() - sim0) / speed > kMaxLagS) {
      if (now_s() - behind_told_at >= kReportS) {
        behind_told_at = now_s();
        event({{"event", "behind"}, {"requested_speed", speed}, {"achieved_speed", (time() - sim0) / wall}, {"t", time()}});
      }
      anchor();
    }
  }

  void cycle()
  {
    std::string failure;
    try {
      const double before = robot->time();
      controller.cycle(*robot);
      if (robot->time() <= before) robot->stand();
      const GroundTruth truth = plant->ground_truth();
      send(state_frame(*plant, truth, controller_status()));
      for (const PlantScan & scan : std::exchange(fresh_scans, {})) send(scan_frame(scan));
      forward_controller_frames();
      if (!truth.contacts.empty()) {
        if (time() - contact_at > kContactGapS) {
          const Contact & contact = truth.contacts.front();
          event({{"event", "contact"}, {"robot_geom", contact.robot_geom}, {"other_geom", contact.other_geom},
                 {"depth", contact.depth}, {"t", time()}});
        }
        contact_at = time();
      }
      return;
    } catch (const std::exception & e) {
      failure = e.what();
    } catch (...) {
      failure = "the controller failed";
    }
    stop_run(failure);
  }

  // The controller has failed: the run is over, for this client and for one that comes later.
  void stop_run(const std::string & reason)
  {
    end_controller();
    stop_reason = reason;
    send(run_stopped());
    halt();
  }
  std::string run_stopped() const
  {
    return encode(FrameType::Event, {{"event", "run_stopped"}, {"reason", stop_reason}, {"t", time()}}, {});
  }

  void take_scans()
  {
    while (auto scan = plant->scan()) {
      fresh_scans.push_back(*scan);
      scans.push_back(std::move(*scan));
      if (scans.size() > kScansKept) scans.pop_front();
    }
  }

  json controller_status() const
  {
    json out = json::object();
    if (live && started) out["controller"] = live->status();
    return out;
  }
  std::string state() const { return state_frame(*plant, plant->ground_truth(), controller_status()); }
  double time() const { return plant ? plant->state().t : 0.0; }
  void anchor()
  {
    wall0 = now_s();
    sim0 = time();
  }

  // To the client and into the log.
  void send(const std::string & frame)
  {
    if (greeted) server.send(frame);
    if (!log) return;
    try {
      log->write(frame);
    } catch (const std::exception & e) {
      drop_log(e.what());
    }
  }
  void event(const json & header) { send(encode(FrameType::Event, header, {})); }
  void warning(const std::string & reason) { server.send(encode(FrameType::Event, {{"event", "warning"}, {"reason", reason}}, {})); }
  void error(const std::string & reason) { server.send(encode(FrameType::Event, {{"event", "error"}, {"reason", reason}}, {})); }
  void forward_controller_frames()
  {
    if (live)
      for (const std::string & f : live->take_frames()) send(f);
  }

  void halt()
  {
    if (running) flush_log();
    running = false;
    steps_left = 0;
  }
  void end_controller()
  {
    if (!std::exchange(started, false)) return;
    try {
      controller.end();
      forward_controller_frames();  // its last ones belong to the run that ends
    } catch (const std::exception & e) {
      warning(std::string("the controller's end: ") + e.what());
    } catch (...) {
      warning("the controller's end failed");
    }
  }

  void open_log(const json & header)
  {
    if (options.log.empty()) return;
    try {
      log = std::make_unique<RunLogWriter>(numbered(options.log, ++logs), header);
    } catch (const std::exception & e) {
      drop_log(e.what());
    }
    log_flushed_at = now_s();
  }
  void flush_log()
  {
    log_flushed_at = now_s();
    if (!log) return;
    try {
      log->flush();
    } catch (const std::exception & e) {
      drop_log(e.what());
    }
  }
  void close_log()
  {
    if (!log) return;
    try {
      log->close();
      log.reset();
    } catch (const std::exception & e) {
      drop_log(e.what());
    }
  }
  // The run goes on without a log; told once.
  void drop_log(const std::string & reason)
  {
    log.reset();
    log_failure = reason;
    warning("the log ends here: " + reason);
  }

  LiveOptions options;
  Controller & controller;
  LiveController * live;
  ScenarioCatalog catalog;
  RobotProfile profile;
  StreamServer server;

  std::unique_ptr<Plant> plant;     // the run's, also after its controller failed (a client can still look at it)
  std::unique_ptr<SimRobot> robot;
  bool started = false;             // the controller: started and not ended
  std::deque<PlantScan> scans;      // for the controller
  std::vector<PlantScan> fresh_scans;  // for the stream
  std::string hello, stop_reason;   // the run's header and, once its controller failed, why: for a client that comes later
  double contact_at = -1e9;         // the simulation time of the last contact

  bool greeted = false, running = false;
  long steps_left = 0;              // running: the cycles of step commands; 0: until paused
  double speed = 1.0, wall0 = 0.0, sim0 = 0.0;
  double connected_at = 0.0, behind_told_at = -1e9, dropped_told_at = -1e9, log_flushed_at = 0.0;
  long dropped_told = 0;
  std::unique_ptr<RunLogWriter> log;
  int logs = 0;
  std::string log_failure;          // the last one's
};

LiveSession::LiveSession(const LiveOptions & options, Controller & controller)
: impl_(std::make_unique<Impl>(options, controller))
{
}
LiveSession::~LiveSession() = default;
int LiveSession::port() const { return impl_->server.port(); }

void LiveSession::serve(const std::atomic<bool> & stop)
{
  while (!stop) impl_->iterate(impl_->wait_ms());
  impl_->halt();
  impl_->end_controller();
  impl_->close_log();
  if (!impl_->log_failure.empty()) throw std::runtime_error("LiveSession: a log is not complete: " + impl_->log_failure);
}
}  // namespace site_testbed
