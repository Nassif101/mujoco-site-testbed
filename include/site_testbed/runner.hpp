#pragma once
// Running a controller on a scenario. The runner makes the plant and starts it at the scenario's start (perturbed by
// the seed), hands the controller a SimRobot to read and drive, judges the scenario's goals in order from the ground
// truth the controller never sees, and writes the run's summary and log. Any controller fits: a navigation stack, a
// motion planner, a scripted test. In lockstep (the default) the plant advances only when the controller steps it; in
// real time (RunOptions::realtime) it runs on a thread of its own at 1x, and a controller that is late misses cycles.
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "site_testbed/lidar.hpp"
#include "site_testbed/robot_profile.hpp"
#include "site_testbed/scenario.hpp"
#include "site_testbed/types.hpp"

namespace site_testbed
{
class Plant;
class RealtimePlant;
class Controller;
struct RunOptions;
struct RunResult;

// Thrown by SimRobot::step at the run's time limit: the runner ends the run with it ("time limit"). Not a
// std::exception, so that a controller's own error handling lets it pass; a controller that catches everything
// (catch (...)) must throw it on.
struct TimeLimitReached
{
};

// What a controller under test reads and drives. The runner makes it; every step it observes.
class SimRobot
{
public:
  SimRobot(Plant & plant, std::function<void()> on_step);
  // The time of state(). In real time state() is the newest 20 ms snapshot the last step() took.
  double time() const;
  // The plant's clock. Lockstep: time(), on the controller's thread. In real time, from any thread: it runs on by
  // itself while the controller works, and a command takes effect when it is handed over: stamp a command with
  // now(), and start an arm trajectory (ArmReference::start_time) at now() too. One that starts at time() is already
  // under way by the controller's latency when the plant gets it.
  double now() const;
  bool realtime() const;  // the run is in real time (RunOptions::realtime)
  // In real time: the 20 ms cycles the last step() moved state() on by (more than 1: the controller was late, and the
  // cycles between were skipped). Lockstep: 1.
  long cycles_advanced() const;
  const PlantState & state() const;  // as measured (the profile's state delays)
  bool base_at_rest() const;
  std::optional<PlantScan> scan();   // the next finished lidar scan (RunOptions::lidar), else nullopt
  const RobotProfile & profile() const;
  // Ideal: the arm takes joint velocities (PlantCommand::arm.joint_velocity); realistic: trajectories or targets.
  PlantMode mode() const;
  // Lockstep: the plant advances by dt (s) under `command`. Real time: hands `command` over (the plant keeps it until
  // the next one, as a robot's driver does) and waits for the next cycle's snapshot, or returns at once with the
  // newest when that exists already; dt is 0.02 (std::invalid_argument otherwise).
  void step(const PlantCommand & command, double dt);
  const PlantCommand & last_command() const { return last_; }

private:
  friend RunResult run_scenario(const RunOptions & options, Controller & controller);
  friend class LiveSession;
  // The runner's: in real time `realtime` runs the plant and observes; step() throws TimeLimitReached from
  // `time_limit_s` on.
  SimRobot(Plant & plant, std::function<void()> on_step, RealtimePlant * realtime, double time_limit_s);
  void stand();  // for a cycle that took no step: 0.02 s under the last command with a zero twist
  Plant & plant_;
  std::function<void()> on_step_;
  RealtimePlant * realtime_ = nullptr;
  double time_limit_s_ = std::numeric_limits<double>::infinity();
  PlantCommand last_;
  std::deque<PlantScan> * scans_ = nullptr;  // a live session's, which reads the plant's scans itself
};

class Controller
{
public:
  virtual ~Controller() = default;
  virtual std::string name() const = 0;
  // Before the first cycle, with the robot at the scenario's start. The scenario has everything, also the obstacles the
  // robot's map lacks and the workers' paths: a controller that plays fair plans on known_boxes(scenario).
  virtual void start(const Scenario & scenario, SimRobot & robot) = 0;
  // One cycle: reads the robot and steps it. False: the controller has finished. A cycle that does not step the robot
  // lets the runner step it 0.02 s under the last command with a zero twist.
  virtual bool cycle(SimRobot & robot) = 0;
  // After the last cycle, however the run ended (also after an error), before record(), with the robot still there.
  // A controller with threads of its own that read the robot stops them here: the robot is gone when the run returns.
  // It must not step the robot (in real time the simulator has stopped: step() throws std::logic_error).
  virtual void end() {}
  virtual nlohmann::json record() const { return nlohmann::json::object(); }  // into summary.json's "controller"
};

struct RunOptions
{
  std::string scenario, catalog;  // catalog empty: the test bed's (data_dir())
  uint64_t seed = 1;              // the start's perturbation and the plant's noise
  PlantMode mode = PlantMode::Realistic;
  bool perturb_start = true, lidar = false;
  // The plant on a thread of its own, paced at 1x by the wall clock (realistic mode only; std::runtime_error
  // otherwise). The run then depends on the host's speed and is not repeatable.
  bool realtime = false;
  // A goal is reached with the true base pose within these of it and the base at rest (its true twist below the
  // profile's rest thresholds).
  double goal_xy_m = 0.15, goal_yaw_rad = 0.15;
  // 0: the scenario's timeout per goal, plus 10 s. On the plant's clock; it also ends a controller that steps the robot
  // without returning from cycle(). No goal counts as reached after it (in real time the plant runs on until the
  // controller's next step).
  double time_limit_s = 0.0;
  std::string out_dir;        // summary.json and run.mmlog there; empty: neither
};

struct GoalResult
{
  bool reached = false;
  double time_s = std::numeric_limits<double>::quiet_NaN();  // when it was reached (the plant's clock)
  // Over the steps while it was the goal: the smallest true distance between the robot and the world, and the steps
  // with a contact (a wheel on the ground is none). The distance is measured up to 2 m: infinity (null in
  // summary.json) when nothing came that close.
  double min_clearance_m = std::numeric_limits<double>::infinity();
  long contact_steps = 0;
};

struct WorkerResult
{
  std::string name;
  // The smallest true distances to the robot and to its panel, measured with the worker within 6 m of the base.
  double min_robot_m = std::numeric_limits<double>::infinity(), min_panel_m = std::numeric_limits<double>::infinity();
  long contact_steps = 0;  // steps with the worker touching the robot
};

struct RunResult
{
  std::vector<GoalResult> goals;  // one per scenario goal
  // Over every step of the run, after the last goal too: as GoalResult's
  double min_clearance_m = std::numeric_limits<double>::infinity();
  long contact_steps = 0;
  std::vector<WorkerResult> workers;
  long missed_cycles = 0;  // real time: the 20 ms cycles the controller missed (SimRobot::cycles_advanced beyond 1)
  std::string end;         // "finished" (the controller's), "time limit", or "error: " and the reason
};

// Runs `controller` on the scenario. Throws std::runtime_error for an unknown scenario or a bad catalog; a controller
// that throws ends the run ("error: ...").
RunResult run_scenario(const RunOptions & options, Controller & controller);

// The start a seed gives: x, y and yaw each moved by a uniform draw in +-1 mm (+-1 mrad), from std::mt19937_64 seeded
// with `seed`.
Pose2 perturbed_start(const Pose2 & start, uint64_t seed);
}  // namespace site_testbed
