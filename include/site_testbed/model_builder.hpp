#pragma once
#include <Eigen/Core>
// Composes the plant's model at reset: the generated site and robot models, attached
// through mjSpec, plus the scenario's boxes (static geoms scenario/<name>, group 3) and movers (mocap bodies
// mover/<name>, group 4). Physics options are the plant's: 2 ms, implicitfast.
#include <mujoco/mujoco.h>

#include <optional>
#include <string>

#include "site_testbed/robot_profile.hpp"
#include "site_testbed/types.hpp"

namespace site_testbed
{
constexpr double kPhysicsStepS = 0.002;
// Obstacles that appear mid-run: mocap boxes "reserved/0" .. "reserved/<n-1>" of this size (m, a
// standing worker's), parked far outside the site (beyond the lidar's range) until Plant::move_body places them.
constexpr int kReservedBodies = 4;
inline const Eigen::Vector3d kReservedSize{0.6, 0.6, 1.8};
inline Eigen::Vector3d reserved_park(int i) { return {1000.0 + 10.0 * i, 1000.0, kReservedSize.z() / 2.0}; }

// A scenario box whose name is already a site box (a scene may list the site's boxes too) must equal it within 1e-6
// and is not added again; otherwise std::runtime_error. Returns the compiled model (free with mj_deleteModel) or throws
// std::runtime_error with MuJoCo's message.
// `wheels`: the profile's wheels model (the realistic base on its wheels: ground friction mu on the ground and the
// wheels, the elliptic cone with the profile's impratio, the wheel motors' kv); else the planar model.
mjModel * build_model(const RobotProfile & profile, const std::string & site_mjcf, const ScenarioSetup & scenario,
                      bool wheels = false);
// The robot's start for an exported model's keyframe: the base pose and the arm joints (the profile's order).
struct StartState
{
  Pose2 base;
  Vec6 q = Vec6::Zero();
};
// The same model as MJCF, with the profile's gains (resolved by the gain rule), passive terms, drives and contact
// settings written in, for MuJoCo's own tools (simulate); its statistic (extent, centre) covers the site, not the
// parked reserved boxes, so a viewer frames and clips it well; with `start`, a keyframe "start" puts the robot there
// (the arm clamped to its limits), as the plant's reset does. Throws std::runtime_error with MuJoCo's message.
std::string model_xml(RobotProfile profile, const std::string & site_mjcf, const ScenarioSetup & scenario,
                      bool wheels = false, const std::optional<StartState> & start = std::nullopt);

// Under the profile's gain rule: kp = I w^2, kd = 2 zeta I w per arm joint, I the joint-space inertia's diagonal
// (armature included) with the arm at the rule's pose, w = 2 pi bandwidth; written into `profile` and the model's
// servos. Without a rule: nothing.
void resolve_arm_gains(mjModel * m, RobotProfile & profile);
}  // namespace site_testbed
