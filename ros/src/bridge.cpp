// The bridge: the MuJoCo plant on one scenario, stepped on sim time, with its ROS 2 topics.
#include "site_testbed_ros/bridge.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>
#include <fstream>
#include <iterator>
#include <thread>

#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <controller_manager/controller_manager.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"
#include "site_testbed/robot_profile.hpp"
#include "site_testbed_ros/arm_link.hpp"
#include "site_testbed_ros/arm_description.hpp"
#include "site_testbed_ros/base_command_latch.hpp"
#include "site_testbed_ros/box_markers.hpp"
#include "site_testbed_ros/conversions.hpp"
#include "site_testbed/pacer.hpp"
#include "site_testbed_ros/spin_thread.hpp"
#include "site_testbed_ros/truth_recorder.hpp"

namespace tb = site_testbed;

namespace site_testbed_ros
{
namespace
{
constexpr double kStepS = 0.002;   // the plant's physics step
constexpr long kStateEvery = 10;   // 50 Hz: /odom, the transform, /joint_states, the ground truth
constexpr long kMoversEvery = 25;  // 20 Hz: /scenario/movers

std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }

std::string text_of(const mjModel * m, const char * name)
{
  const int id = mj_name2id(m, mjOBJ_TEXT, name);
  return id < 0 ? "" : std::string(m->text_data + m->text_adr[id]);
}

std::string hostname()  // the machine the plant runs on, for the run's record
{
  char name[256] = "";
  return gethostname(name, sizeof(name)) == 0 ? std::string(name) : std::string();
}

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void sleep_until_seconds(double t)
{
  std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(t))));
}
}  // namespace

struct PlantBridge::Impl
{
  rclcpp::Node::SharedPtr node;
  BridgeConfig config;
  std::unique_ptr<tb::Plant> plant;
  tb::ScenarioSetup setup;
  tb::JointTarget arm_target;  // the start joints until the controller manager writes
  std::unique_ptr<TruthRecorder> truth;  // none without a run_dir
  std::unique_ptr<WheelOdometer> wheels;
  std::mutex command_mutex;  // the /cmd_vel callback, the arm link (the controller manager's threads) and the loop
  BaseCommandLatch latch;
  double sim_t = 0.0;
  ArmLinkState arm_measured;  // the plant's measured arm after the last step, for the hardware plugin
  std::array<std::string, 6> arm_joints;  // the profile's, in the plant's order
  std::string urdf_path;                  // the robot's URDF, for the arm's description

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr movers_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr boxes_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr arm_description_pub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;

  // the arm's controller manager in this process, stepped by the loop on sim time; declared last
  // so it goes before the plant
  std::shared_ptr<rclcpp::Executor> cm_executor;
  std::shared_ptr<controller_manager::ControllerManager> cm;
  std::unique_ptr<SpinThread> cm_spin;
  bool arm_linked = false;  // arm_link() holds this bridge's callbacks
  void start_controller_manager();
  void stop_controller_manager();
  // the controller manager stopped and the link cleared however the bridge goes, also
  // when the controller manager failed to start after the link was set
  ~Impl()
  {
    stop_controller_manager();
    if (arm_linked) arm_link() = {};
  }
};

void PlantBridge::Impl::start_controller_manager()
{
  // the link first: the controller manager loads MujocoArmSystem when the robot description arrives
  arm_linked = true;
  arm_link().joint_names = arm_joints;
  arm_link().read = [this] {
    std::lock_guard<std::mutex> lock(command_mutex);
    return arm_measured;
  };
  arm_link().write = [this](const ArmLinkTarget & t) {
    std::lock_guard<std::mutex> lock(command_mutex);
    for (int i = 0; i < 6; ++i) {
      arm_target.q(i) = t.q[i];
      arm_target.v(i) = t.v[i];
      arm_target.a(i) = t.a[i];
    }
  };
  // the arm's description (the URDF with its ros2_control block), kept for the controller manager's subscription
  std::ifstream urdf_file(urdf_path);
  if (!urdf_file) throw std::runtime_error("testbed_bridge: cannot read the URDF " + urdf_path);
  const std::string urdf((std::istreambuf_iterator<char>(urdf_file)), std::istreambuf_iterator<char>());
  arm_description_pub = node->create_publisher<std_msgs::msg::String>(
    "/arm/robot_description", rclcpp::QoS(1).transient_local().reliable());
  std_msgs::msg::String description;
  description.data = arm_description(urdf, arm_joints);
  arm_description_pub->publish(description);
  // the controller manager: config/controllers.yaml, sim time, the arm's description topic; not the bridge's own
  // arguments (its node name, its parameters)
  rclcpp::NodeOptions options = controller_manager::get_cm_node_options();
  options.use_global_arguments(false);
  options.arguments({"--ros-args", "--params-file", share("mujoco_site_testbed") + "/config/controllers.yaml",
                     "-p", "use_sim_time:=true", "-r", "robot_description:=/arm/robot_description"});
  cm_executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  cm = std::make_shared<controller_manager::ControllerManager>(cm_executor, "controller_manager", "", options);
  cm_executor->add_node(cm);
  cm_spin = std::make_unique<SpinThread>(cm_executor);
}

void PlantBridge::Impl::stop_controller_manager()
{
  if (!cm) return;
  cm_spin.reset();  // stopped and joined, even if it had not started spinning yet
  cm_executor->remove_node(cm);
  cm.reset();
  arm_link() = {};
  arm_linked = false;
}

BridgeConfig declare_config(rclcpp::Node & node)
{
  BridgeConfig config;
  config.scenario = node.declare_parameter<std::string>("scenario", "");
  config.catalog = node.declare_parameter<std::string>("catalog", "");
  const int64_t seed = node.declare_parameter<int64_t>("seed", 1);
  if (seed < 0) throw std::invalid_argument("testbed_bridge: seed must be a whole number from 0, not " + std::to_string(seed));
  config.seed = static_cast<uint64_t>(seed);
  config.real_time_factor = node.declare_parameter<double>("real_time_factor", 1.0);
  config.clock_hz = node.declare_parameter<double>("clock_hz", 100.0);
  config.run_dir = node.declare_parameter<std::string>("run_dir", "");
  config.arm_control = node.declare_parameter<bool>("arm_control", false);
  return config;
}

PlantBridge::PlantBridge(rclcpp::Node::SharedPtr node, BridgeConfig config) : impl_(std::make_unique<Impl>())
{
  Impl & s = *impl_;
  s.node = node;
  s.config = config;
  // what it cannot run with, before it loads or publishes anything
  if (config.scenario.empty()) throw std::invalid_argument("testbed_bridge: no scenario");
  if (!(config.real_time_factor > 0.0) || !std::isfinite(config.real_time_factor))
    throw std::invalid_argument("testbed_bridge: real_time_factor must be finite and > 0");
  if (!(config.clock_hz > 0.0) || !std::isfinite(config.clock_hz))
    throw std::invalid_argument("testbed_bridge: clock_hz must be finite and > 0");
  tb::Scenario scenario;
  try {
    scenario = (config.catalog.empty() ? tb::ScenarioCatalog() : tb::ScenarioCatalog(config.catalog)).get(config.scenario);
  } catch (const std::runtime_error & e) {
    throw std::invalid_argument(std::string("testbed_bridge: ") + e.what());
  }
  if (!config.run_dir.empty()) {
    std::error_code error;
    std::filesystem::create_directories(config.run_dir, error);
    if (error || access(config.run_dir.c_str(), W_OK) != 0)
      throw std::invalid_argument("testbed_bridge: cannot write to run_dir " + config.run_dir);
  }

  // the scenario: its obstacles and movers, its start pose and arm pose
  s.setup = tb::to_setup(scenario);
  const std::string profile_path = tb::data_dir() + "/robot/profile.yaml";
  auto profile = tb::load_profile(profile_path);
  profile.lidar.scan_mode = "instant";  // each scan cast at once
  s.plant = std::make_unique<tb::Plant>(profile, tb::site_model_path(scenario), tb::PlantMode::Realistic);
  s.plant->reset(s.setup, scenario.start, tb::start_joints(scenario, profile), config.seed);
  s.plant->enable_lidar();
  s.arm_target = {s.plant->state().q, tb::Vec6::Zero(), tb::Vec6::Zero()};
  for (int i = 0; i < 6; ++i) {
    s.arm_measured.q[i] = s.plant->state().q(i);
    s.arm_measured.qd[i] = s.plant->state().qd(i);
  }
  s.wheels = std::make_unique<WheelOdometer>(profile.effective_track_m, profile.wheel_radius_m);
  s.arm_joints = profile.arm_joints;
  s.urdf_path = profile.urdf_path;

  if (!config.run_dir.empty())
    s.truth = std::make_unique<TruthRecorder>(
      config.run_dir + "/plant_truth.json",
      nlohmann::json{{"scenario", config.scenario}, {"catalog", config.catalog}, {"seed", config.seed},
                     {"profile", profile_path},
                     {"plant_profile", "mujoco-realistic"}, {"scan_mode", "instant"},
                     {"site_checksum", text_of(s.plant->model(), "site_checksum")},
                     {"start", {scenario.start.x, scenario.start.y, scenario.start.yaw}},
                     {"real_time_factor_set", config.real_time_factor}, {"host", hostname()}});

  const rclcpp::QoS qos(10);  // reliable
  s.clock_pub = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", qos);
  s.odom_pub = node->create_publisher<nav_msgs::msg::Odometry>("/odom", qos);
  s.joints_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", qos);
  s.lidar_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", qos);
  s.movers_pub = node->create_publisher<geometry_msgs::msg::PoseArray>("/scenario/movers", qos);
  // the site and the scenario's obstacles for RViz, once, kept for late subscribers
  s.boxes_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>("/testbed/boxes", rclcpp::QoS(1).transient_local());
  s.boxes_pub->publish(box_markers(tb::load_site_boxes(scenario), scenario.obstacles));
  s.tf = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
  s.cmd_sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", qos, [&s](geometry_msgs::msg::Twist::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      s.latch.receive(m->linear.x, m->angular.z, s.sim_t);
    });
  if (config.arm_control) s.start_controller_manager();
}

PlantBridge::~PlantBridge() = default;

void PlantBridge::run(const std::atomic<bool> * also_stop)
{
  Impl & s = *impl_;
  tb::Pacer pacer(s.config.real_time_factor, steady_seconds, sleep_until_seconds);
  const long clock_every = std::max(1L, std::lround(1.0 / (s.config.clock_hz * kStepS)));
  s.clock_pub->publish(to_clock(0.0));
  for (long k = 0; !stop_ && !(also_stop && also_stop->load()) && rclcpp::ok(); ++k) {
    tb::PlantCommand command;
    {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      command = s.latch.command();
      command.arm.target = s.arm_target;
    }
    const tb::PlantState & state = s.plant->step(command, kStepS);
    {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      s.sim_t = state.t;
      for (int i = 0; i < 6; ++i) {
        s.arm_measured.q[i] = state.q(i);
        s.arm_measured.qd[i] = state.qd(i);
      }
    }
    s.wheels->advance(state.v, state.omega, kStepS);
    const long n = k + 1;
    if (n % clock_every == 0) s.clock_pub->publish(to_clock(state.t));
    if (n % kStateEvery == 0) {
      // the JTC at its 50 Hz on sim time, in this loop (the arm loop stays in step with physics at any factor)
      if (s.cm && s.cm->is_resource_manager_initialized()) {
        const rclcpp::Time now(static_cast<int64_t>(std::llround(state.t * 1e9)), RCL_ROS_TIME);
        const auto period = rclcpp::Duration::from_seconds(kStateEvery * kStepS);
        s.cm->read(now, period);
        s.cm->update(now, period);
        s.cm->write(now, period);
      }
      s.odom_pub->publish(to_odometry(state));
      s.tf->sendTransform(to_base_transform(state));
      s.joints_pub->publish(to_joint_state(state.t, s.wheels->angles(), s.wheels->speeds(), state.q, state.qd, s.arm_joints));
      if (s.truth) s.truth->tick(s.plant->ground_truth(), state.t);
    }
    if (n % kMoversEvery == 0) {  // an empty array on scenarios without movers
      std::vector<MoverPose> movers;
      for (const auto & [name, p] : s.plant->mover_positions()) {
        double height = 0.0;
        for (const auto & spec : s.setup.movers)
          if (name == spec.name) height = spec.size.z();
        movers.push_back({name, p.x(), p.y(), height / 2.0});
      }
      s.movers_pub->publish(to_movers(state.t, movers));
    }
    while (auto scan = s.plant->scan()) s.lidar_pub->publish(to_point_cloud(*scan));
    pacer.wait_for(state.t);
  }
  nlohmann::json movers = nlohmann::json::array();
  for (const auto & m : s.plant->mover_status())
    movers.push_back({{"name", m.name}, {"x", m.position.x()}, {"y", m.position.y()}, {"walked_m", m.walked},
                      {"blocked_s", m.blocked_s}, {"triggered", m.triggered}, {"finished", m.finished}});
  if (s.truth) s.truth->finish(s.plant->substep_contacts(), {{"movers", movers},
                                                {"real_time_factor", pacer.achieved_factor(s.sim_t)},
                                                {"max_lag_s", pacer.max_lag_s()},
                                                {"steps", pacer.steps()},
                                                {"late_steps", pacer.late_steps()},
                                                {"stalls", pacer.stalls()},
                                                {"sim_time_s", s.sim_t}});
}
}  // namespace site_testbed_ros
