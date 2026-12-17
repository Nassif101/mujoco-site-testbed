#include "site_testbed/runner.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>

#include "site_testbed/frames.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/run_log.hpp"

namespace site_testbed
{
namespace
{
using nlohmann::json;

constexpr double kIdleStepS = 0.02;      // the step the runner takes for a cycle that took none
constexpr double kWorkerRangeM = 6.0;    // a worker's distances are measured within this of the base

std::vector<float> floats(std::initializer_list<double> head, const Vec6 & tail)
{
  std::vector<float> out;
  for (const double v : head) out.push_back(static_cast<float>(v));
  for (int i = 0; i < 6; ++i) out.push_back(static_cast<float>(tail(i)));
  return out;
}

std::string site_checksum(const Plant & plant)
{
  const int id = mj_name2id(plant.model(), mjOBJ_TEXT, "site_checksum");
  return id < 0 ? "" : std::string(plant.model()->text_data + plant.model()->text_adr[id]);
}

json pose_json(const Pose2 & p) { return {p.x, p.y, p.yaw}; }

// The run's header: the scenario's world beyond the site, the start and the goals.
json hello(const Scenario & s, const RunOptions & o, const std::string & controller, const Pose2 & start,
           const std::string & checksum)
{
  json boxes = json::array(), movers = json::array(), goals = json::array();
  for (const Obstacle & ob : s.obstacles) {
    const SceneBox & b = ob.box;
    boxes.push_back({{"name", b.name}, {"center", {b.center.x(), b.center.y(), b.center.z()}},
                     {"size", {b.size.x(), b.size.y(), b.size.z()}}, {"rpy", {b.roll, b.pitch, b.yaw}},
                     {"known", ob.known}});
  }
  for (const MoverSpec & m : s.movers) movers.push_back({{"name", m.name}, {"size", {m.size.x(), m.size.y(), m.size.z()}}});
  for (const Pose2 & g : s.goals) goals.push_back(pose_json(g));
  return {{"schema", kSchemaVersion}, {"scenario", s.name}, {"site", s.site}, {"site_checksum", checksum},
          {"seed", o.seed}, {"mode", o.mode == PlantMode::Realistic ? "realistic" : "ideal"},
          {"controller", controller}, {"start", pose_json(start)}, {"goals", goals}, {"boxes", boxes},
          {"movers", movers},
          {"layout", "true x y yaw q; measured x y yaw q; measured v omega qd"}};
}
}  // namespace

SimRobot::SimRobot(Plant & plant, std::function<void()> on_step) : plant_(plant), on_step_(std::move(on_step)) {}
double SimRobot::time() const { return plant_.state().t; }
const PlantState & SimRobot::state() const { return plant_.state(); }
bool SimRobot::base_at_rest() const { return plant_.base_at_rest(); }
std::optional<PlantScan> SimRobot::scan() { return plant_.scan(); }
const RobotProfile & SimRobot::profile() const { return plant_.profile(); }

void SimRobot::step(const PlantCommand & command, double dt)
{
  last_ = command;
  plant_.step(command, dt);
  if (on_step_) on_step_();
}

Pose2 perturbed_start(const Pose2 & start, uint64_t seed)
{
  constexpr double kPerturbation = 1e-3;
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u(-kPerturbation, kPerturbation);
  Pose2 out = start;
  out.x += u(rng);
  out.y += u(rng);
  out.yaw += u(rng);
  return out;
}

RunResult run_scenario(const RunOptions & o, Controller & controller)
{
  const ScenarioCatalog catalog = o.catalog.empty() ? ScenarioCatalog() : ScenarioCatalog(o.catalog);
  const Scenario s = catalog.get(o.scenario);
  const RobotProfile profile = load_profile(data_dir() + "/robot/profile.yaml");
  Plant plant(profile, site_model_path(s), o.mode);
  const Pose2 start = o.perturb_start ? perturbed_start(s.start, o.seed) : s.start;
  plant.reset(to_setup(s), start, start_joints(s, profile), o.seed);
  if (o.lidar) plant.enable_lidar();
  const double limit = o.time_limit_s > 0.0 ? o.time_limit_s
                                            : s.timeout_s * static_cast<double>(std::max<std::size_t>(1, s.goals.size())) + 10.0;
  const std::string checksum = site_checksum(plant);

  RunResult result;
  result.goals.resize(s.goals.size());
  for (const auto & m : plant.mover_status()) result.workers.push_back({m.name});
  std::unique_ptr<RunLogWriter> log;
  if (!o.out_dir.empty()) {
    std::filesystem::create_directories(o.out_dir);
    log = std::make_unique<RunLogWriter>(o.out_dir + "/run.mmlog", hello(s, o, controller.name(), start, checksum));
  }

  // After every step: the ground truth, summed into the goal of the moment; the workers' distances; a State frame.
  std::size_t goal = 0;
  const auto observe = [&]() {
    const GroundTruth truth = plant.ground_truth();
    const PlantState & now = plant.true_state();
    if (goal < result.goals.size()) {
      GoalResult & g = result.goals[goal];
      g.min_clearance_m = std::min(g.min_clearance_m, truth.min_clearance_m);
      if (!truth.contacts.empty()) ++g.contact_steps;
      const Pose2 & target = s.goals[goal];
      if (std::hypot(now.base.x - target.x, now.base.y - target.y) <= o.goal_xy_m &&
          std::abs(std::remainder(now.base.yaw - target.yaw, 2.0 * M_PI)) <= o.goal_yaw_rad && plant.base_at_rest()) {
        g.reached = true;
        g.time_s = now.t;
        ++goal;
      }
    }
    if (!result.workers.empty()) {
      const auto status = plant.mover_status();
      std::vector<MoverClearance> clearances;
      for (std::size_t i = 0; i < status.size() && i < result.workers.size(); ++i) {
        WorkerResult & w = result.workers[i];
        const std::string geom = "mover/" + w.name;
        if (std::any_of(truth.contacts.begin(), truth.contacts.end(), [&](const Contact & c) { return c.other_geom == geom; }))
          ++w.contact_steps;
        if ((status[i].position - Eigen::Vector2d(now.base.x, now.base.y)).norm() > kWorkerRangeM) continue;
        if (clearances.empty()) clearances = plant.mover_clearances();
        w.min_robot_m = std::min(w.min_robot_m, clearances[i].robot_m);
        w.min_panel_m = std::min(w.min_panel_m, clearances[i].panel_m);
      }
    }
    if (log) {
      const PlantState & m = plant.state();
      json movers = json::array();
      for (const auto & [name, p] : plant.mover_positions()) movers.push_back({name, p.x(), p.y()});
      log->write(encode(FrameType::State,
                        {{"t", now.t}, {"goal", goal}, {"contacts", truth.contacts.size()},
                         {"min_clearance_m", std::isfinite(truth.min_clearance_m) ? json(truth.min_clearance_m) : json()},
                         {"movers", movers}},
                        {floats({now.base.x, now.base.y, now.base.yaw}, now.q), floats({m.base.x, m.base.y, m.base.yaw}, m.q),
                         floats({m.v, m.omega}, m.qd)}));
    }
  };

  SimRobot robot(plant, observe);
  try {
    controller.start(s, robot);
    while (true) {
      if (robot.time() >= limit - 1e-9) {
        result.end = "time limit";
        break;
      }
      const double before = robot.time();
      if (!controller.cycle(robot)) {
        result.end = "finished";
        break;
      }
      if (robot.time() <= before) {  // a cycle that took no step: the robot still moves on in time
        PlantCommand idle = robot.last_command();
        idle.v = idle.omega = 0.0;
        idle.stamp = robot.time();
        if (o.mode == PlantMode::Ideal) {
          idle.arm = ArmReference{};
          idle.arm.joint_velocity = Vec6::Zero();
        }
        robot.step(idle, kIdleStepS);
      }
    }
  } catch (const std::exception & e) {
    result.end = std::string("error: ") + e.what();
  }

  if (!o.out_dir.empty()) {
    json goals = json::array(), workers = json::array();
    for (const GoalResult & g : result.goals)
      goals.push_back({{"reached", g.reached}, {"time_s", g.time_s}, {"min_clearance_m", g.min_clearance_m},
                       {"contact_steps", g.contact_steps}});
    for (const WorkerResult & w : result.workers)
      workers.push_back({{"name", w.name}, {"min_robot_m", w.min_robot_m}, {"min_panel_m", w.min_panel_m},
                         {"contact_steps", w.contact_steps}});
    json record = controller.record();
    record["name"] = controller.name();
    const json summary = {{"scenario", s.name}, {"seed", o.seed},
                          {"mode", o.mode == PlantMode::Realistic ? "realistic" : "ideal"}, {"controller", record},
                          {"goals", goals}, {"workers", workers}, {"end", result.end}, {"time_s", robot.time()},
                          {"site_checksum", checksum}};
    std::ofstream(o.out_dir + "/summary.json") << summary.dump(2) << "\n";
    log->close();
  }
  return result;
}
}  // namespace site_testbed
