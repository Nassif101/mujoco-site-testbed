#pragma once
// The Livox Mid-360 lidar in the plant: mujoco-livox-mid360's lidar (Livox's scan pattern, a window of points_per_scan
// directions per scan advancing through it, ray casts against everything in the model, self hits included, range rules,
// seeded per-point noise and dropouts), plus a ground-truth class per point and the robot's configuration per cast.
#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "site_testbed/robot_profile.hpp"

namespace site_testbed
{
// What a point hit, by the geom's name: ground; robot/panel; robot/...; site/...; scenario/...; mover/... and
// reserved/... (both move mid-run); anything else.
enum class HitClass : uint8_t { Site, Scenario, Mover, Ground, Robot, Panel, Other };

// The robot's configuration when a batch of rays was cast. The base pose is the simulator's ground truth and the arm
// joints are MuJoCo's positions; the rigid payload follows the arm. `known` is false when the caller supplied none.
struct AcquisitionState
{
  bool known = false;
  double x = 0.0, y = 0.0, yaw = 0.0;
  Eigen::Matrix<double, 6, 1> q = Eigen::Matrix<double, 6, 1>::Zero();
};

// One physics-time cast of a scan (sweep: one per advance; instant: one per scan). Its points are
// points[first_point, first_point + points), cast at time t from the sensor's world pose; no per-point transforms.
struct CastBatch
{
  double t = 0.0;
  int first_point = 0, points = 0;
  int first_ray = 0, rays = 0;
  Eigen::Vector3d sensor_position = Eigen::Vector3d::Zero();  // the lidar site in the world (map) frame
  Eigen::Quaterniond sensor_rotation = Eigen::Quaterniond::Identity();
  AcquisitionState robot;
};

// One scan: its points in the lidar frame at their cast time, each with its time offset from t_start, the geom hit and
// its class. Rays without a hit or outside the range rules leave no point.
struct PlantScan
{
  uint32_t scan = 0;
  double t_start = 0.0, t_end = 0.0;
  int rays = 0;
  std::vector<CastBatch> batches;  // in cast order; they partition the points
  std::vector<Eigen::Vector3f> points;
  std::vector<float> dt;
  std::vector<int> ray;  // the ray's index within the scan (the noise index)
  std::vector<int> geom;
  std::vector<HitClass> cls;
  double cast_s = 0.0;  // wall time spent casting this scan's rays
};

// sweep: every advance casts the rays due since the last one from the sensor's current pose (a real Mid-360's motion
// distortion); instant: a whole scan at once when it is due.
enum class ScanMode { Sweep, Instant };

// Exported although its source file is built with hidden visibility (which keeps mujoco-livox-mid360's inline
// symbols out of this library's exports).
class
#if defined(__GNUC__)
  __attribute__((visibility("default")))
#endif
  Lidar
{
public:
  // `pattern_path`: a scan pattern mujoco-livox-mid360 reads (pattern_path() for the built one). Throws
  // std::invalid_argument for parameters the lidar cannot run with, std::runtime_error for an unreadable pattern.
  Lidar(const LidarParams & params, const std::string & pattern_path, ScanMode mode);
  ~Lidar();
  Lidar(const Lidar &) = delete;
  Lidar & operator=(const Lidar &) = delete;
  // The model's lidar site and every geom's class; a new run from time `t`: scan 0, the window at the pattern's start,
  // the first scan due at t + 1 / rate. `d` holds the static geoms' poses (kinematics computed): the tree for the
  // static boxes is built from them. Throws std::runtime_error for a model without the site.
  void attach(const mjModel * m, const mjData * d, uint64_t seed, double t = 0.0);
  // The rays due by time `t`, from the sensor's pose in `d` (its kinematics must be current: after mj_step, call
  // mj_kinematics or mj_fwdPosition first, or the origin is one step old). `robot`: the configuration the batches cast
  // in this call record; unknown by default.
  void advance(const mjModel * m, mjData * d, double t, const AcquisitionState & robot = {});
  // The oldest completed scan not yet taken (scans queue: a caller reading less often than the rate loses none).
  std::optional<PlantScan> take_scan();
  ScanMode mode() const { return mode_; }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  ScanMode mode_;
};
}  // namespace site_testbed
