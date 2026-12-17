#pragma once
// Value types of the plant's interface. No ROS.
#include <Eigen/Geometry>

#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace site_testbed
{
using Vec6 = Eigen::Matrix<double, 6, 1>;

// A planar pose in the map frame: base_footprint's x, y (m) and yaw (rad).
struct Pose2
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

enum class PlantMode { Ideal, Realistic };

// A point of a streamed arm trajectory, as the JTC receives it: time from the trajectory's start (s), positions,
// velocities.
struct StreamPoint
{
  double t;
  Vec6 q, v;
};

// A joint target as a joint trajectory controller commands it (a real one through the bridge's ros2_control plugin):
// position, velocity, acceleration.
struct JointTarget
{
  Vec6 q = Vec6::Zero(), v = Vec6::Zero(), a = Vec6::Zero();
};

// The arm's command: a streamed trajectory (start time on the plant's clock and its points; held at the last point
// after it) or, when `joint_velocity` is set, joint velocities, or a joint target; never two of them.
struct ArmReference
{
  double start_time = 0.0;
  std::vector<StreamPoint> points;
  std::optional<Vec6> joint_velocity;
  // Realistic mode only: the servo's target and the reference, after the arm command delay, in place of the
  // plant's own JTC sampling of `points`; the ideal mode refuses it.
  std::optional<JointTarget> target;
};

// One command to the plant: its stamp on the plant's clock, the base twist (v m/s, omega rad/s) and the arm.
struct PlantCommand
{
  double stamp = 0.0;
  double v = 0.0, omega = 0.0;
  ArmReference arm;
};

// The plant's state as reported to its driver: at time t (now), the base as measured base_state_delay ago, the
// arm as measured arm_state_delay ago (realistic mode), the reference now.
struct PlantState
{
  double t = 0.0;
  Pose2 base;
  double v = 0.0, omega = 0.0;  // body-frame forward speed and yaw rate
  Vec6 q = Vec6::Zero(), qd = Vec6::Zero();
  Vec6 q_ref = Vec6::Zero();  // the arm's reference now, never delayed (realistic: the JTC's sample; ideal: q)
  Eigen::Isometry3d panel = Eigen::Isometry3d::Identity();  // the panel box's centre pose in the map frame
};

// A box of the world: full size, centre in the map frame, yaw about the vertical and, for a tilted box, roll and pitch:
// fixed-axis angles, R = Rz(yaw) Ry(pitch) Rx(roll).
struct SceneBox
{
  std::string name;
  Eigen::Vector3d center = Eigen::Vector3d::Zero(), size = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  double roll = 0.0, pitch = 0.0;
};

// A scenario mover (ScenarioMoverMotion.cs): a box walking start -> end on the ground.
struct MoverSpec
{
  std::string name;
  Eigen::Vector2d start = Eigen::Vector2d::Zero(), end = Eigen::Vector2d::Zero();
  Eigen::Vector3d size = Eigen::Vector3d::Zero();  // size_x, size_y, height
  double speed_mps = 0.0, trigger_distance_m = 0.0;
  int crossings = 1;
  // After each crossing but the last the mover stands this long (s) at the end it reached, then walks the next
  // crossing. Standing is neither walking nor held time. 0: the crossings back to back.
  double dwell_s = 0.0;
};

// What a scenario adds to the site: its obstacle boxes and its movers.
struct ScenarioSetup
{
  std::string name;
  std::vector<SceneBox> boxes;
  std::vector<MoverSpec> movers;
};
// A mover's true smallest distances to the robot's geoms and to the panel's (m).
struct MoverClearance
{
  std::string name;
  double robot_m = std::numeric_limits<double>::infinity(), panel_m = std::numeric_limits<double>::infinity();
};

// A contact between a robot geom and anything else (site, scenario, mover, ground), from MuJoCo's contact list.
struct Contact
{
  std::string robot_geom, other_geom;
  double depth = 0.0;  // penetration (m), positive
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
};

// Ground truth the robot does not see: the smallest distance between a robot geom and a site, scenario or mover geom
// (the ground excluded), its witness points, and the contacts.
struct GroundTruth
{
  double min_clearance_m = std::numeric_limits<double>::infinity();
  std::string robot_geom, other_geom;
  Eigen::Vector3d witness_robot = Eigen::Vector3d::Zero(), witness_other = Eigen::Vector3d::Zero();
  std::vector<Contact> contacts;
  // The smallest distance between two robot geoms that can touch (the model's explicit self pairs: the panel against
  // the base and the arm's links, the arm links that swing down against the base); +inf
  // without such a pair.
  double min_self_clearance_m = std::numeric_limits<double>::infinity();
};
}  // namespace site_testbed
