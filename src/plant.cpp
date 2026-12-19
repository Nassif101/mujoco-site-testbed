#include "site_testbed/plant.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include "site_testbed/model_builder.hpp"

namespace site_testbed
{
namespace
{
bool starts_with(const char * name, const char * prefix) { return name && std::string(name).rfind(prefix, 0) == 0; }

int joint_id(const mjModel * m, const std::string & name)
{
  const int id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
  if (id < 0) throw std::runtime_error("plant: the model has no joint " + name);
  return id;
}
}  // namespace

Plant::Plant(RobotProfile profile, std::string site_mjcf, PlantMode mode)
: profile_(std::move(profile)), site_mjcf_(std::move(site_mjcf)), mode_(mode), ideal_breakaway_(profile_.ideal_breakaway)
{
}

Plant::~Plant()
{
  if (d_) mj_deleteData(d_);
  if (m_) mj_deleteModel(m_);
}

void Plant::reset(const ScenarioSetup & scenario, const Pose2 & start, const Vec6 & q0, uint64_t seed)
{
  // build and index the new model before touching the plant's members: a throw leaves the previous run intact
  const bool wheels = mode_ == PlantMode::Realistic && profile_.base_model == BaseModel::Wheels;
  std::unique_ptr<mjModel, void (*)(mjModel *)> m(build_model(profile_, site_mjcf_, scenario, wheels), mj_deleteModel);
  RobotProfile resolved = profile_;
  resolve_arm_gains(m.get(), resolved);  // the gain rule, if any, on this model
  int qadr_base[3] = {-1, -1, -1}, vadr_base[3] = {-1, -1, -1}, qadr_arm[6], vadr_arm[6], free_qadr = -1, free_vadr = -1;
  Vec6 q_lo, q_hi;
  if (wheels) {
    const int j = joint_id(m.get(), "base_free");
    free_qadr = m->jnt_qposadr[j];
    free_vadr = m->jnt_dofadr[j];
  } else {
    const char * base_joints[3] = {"base_x", "base_y", "base_yaw"};
    for (int i = 0; i < 3; ++i) {
      const int j = joint_id(m.get(), base_joints[i]);
      qadr_base[i] = m->jnt_qposadr[j];
      vadr_base[i] = m->jnt_dofadr[j];
    }
  }
  std::vector<int> wheel_left, wheel_right;
  for (int a = 0; a < m->nu; ++a) {
    const char * name = mj_id2name(m.get(), mjOBJ_ACTUATOR, a);
    if (!starts_with(name, "wheel/")) continue;
    (std::string(name).find("left") != std::string::npos ? wheel_left : wheel_right).push_back(a);
  }
  if (wheels && (wheel_left.empty() || wheel_right.empty())) throw std::runtime_error("plant: the wheels model has no wheel motors on a side");
  for (int i = 0; i < 6; ++i) {
    const int j = joint_id(m.get(), profile_.arm_joints[i]);
    qadr_arm[i] = m->jnt_qposadr[j];
    vadr_arm[i] = m->jnt_dofadr[j];
    q_lo(i) = m->jnt_range[2 * j];
    q_hi(i) = m->jnt_range[2 * j + 1];
  }
  std::vector<int> robot_geoms, world_geoms;
  for (int g = 0; g < m->ngeom; ++g) {
    const char * name = mj_id2name(m.get(), mjOBJ_GEOM, g);
    if (starts_with(name, "robot/")) robot_geoms.push_back(g);
    else if (starts_with(name, "site/") || starts_with(name, "scenario/") || starts_with(name, "mover/") || starts_with(name, "reserved/"))
      world_geoms.push_back(g);
  }
  std::vector<Mover> movers;
  for (const MoverSpec & spec : scenario.movers) {
    const int body = mj_name2id(m.get(), mjOBJ_BODY, ("mover/" + spec.name).c_str());
    movers.push_back({MoverMotion(spec), m->body_mocapid[body], mj_name2id(m.get(), mjOBJ_GEOM, ("mover/" + spec.name).c_str()), spec.size.z()});
  }
  mjData * d = mj_makeData(m.get());
  if (!d) throw std::runtime_error("plant: mj_makeData failed");

  if (d_) mj_deleteData(d_);
  if (m_) mj_deleteModel(m_);
  m_ = m.release();
  d_ = d;
  profile_ = std::move(resolved);
  wheels_ = wheels;
  free_qadr_ = free_qadr;
  free_vadr_ = free_vadr;
  wheel_left_ = std::move(wheel_left);
  wheel_right_ = std::move(wheel_right);
  std::copy(qadr_base, qadr_base + 3, qadr_base_);
  std::copy(vadr_base, vadr_base + 3, vadr_base_);
  std::copy(qadr_arm, qadr_arm + 6, qadr_arm_);
  std::copy(vadr_arm, vadr_arm + 6, vadr_arm_);
  q_lo_ = q_lo;
  q_hi_ = q_hi;
  panel_body_ = mj_name2id(m_, mjOBJ_BODY, "panel");
  robot_geoms_ = std::move(robot_geoms);
  world_geoms_ = std::move(world_geoms);
  movers_ = std::move(movers);

  if (wheels_) {  // standing on the ground: base_footprint at z = 0, the wheels touching
    double * q = d_->qpos + free_qadr_;
    q[0] = start.x;
    q[1] = start.y;
    q[2] = 0.0;
    q[3] = std::cos(start.yaw / 2.0);
    q[4] = q[5] = 0.0;
    q[6] = std::sin(start.yaw / 2.0);
  } else {
    d_->qpos[qadr_base_[0]] = start.x;
    d_->qpos[qadr_base_[1]] = start.y;
    d_->qpos[qadr_base_[2]] = start.yaw;
  }
  for (int i = 0; i < 6; ++i) d_->qpos[qadr_arm_[i]] = std::clamp(q0(i), q_lo_(i), q_hi_(i));
  executed_.setZero();
  steps_ = 0;
  substep_contacts_ = 0;
  moved_.clear();
  seed_ = seed;
  d_->time = 0.0;
  if (mode_ == PlantMode::Realistic) {
    const char * drives[3] = {"drive/base_x", "drive/base_y", "drive/base_yaw"};
    for (int i = 0; i < 3; ++i) drive_act_[i] = wheels_ ? -1 : mj_name2id(m_, mjOBJ_ACTUATOR, drives[i]);
    BaseDriveParams bp;
    bp.limits = profile_.base_limits;
    bp.wheel_radius_m = profile_.wheel_radius_m;
    bp.effective_track_m = profile_.effective_track_m;
    bp.wheel_speed_max = profile_.wheel_speed_max;
    bp.breakaway = profile_.base_breakaway;
    bp.breakaway_linear = profile_.breakaway_linear_mps;
    bp.breakaway_yaw = profile_.breakaway_yaw_radps;
    bp.rest_linear = profile_.rest_linear_mps;
    bp.rest_yaw = profile_.rest_yaw_radps;
    bp.tau_v = profile_.base_lag_s(0);
    bp.tau_w = profile_.base_lag_s(1);
    bp.k_v = profile_.base_slip(0);
    bp.k_w = profile_.base_slip(1);
    bp.skid_share = profile_.skid_share;
    bp.skid_v = profile_.skid_v;
    bp.skid_w = profile_.skid_w;
    bp.skid_w_in_place = profile_.skid_w_in_place;
    if (wheels_) {  // the physics does the lag, slip and skid: only the limiter and the wheel-speed saturation
      bp.breakaway = false;
      bp.tau_v = bp.tau_w = 0.0;
      bp.k_v = bp.k_w = 1.0;
      bp.skid_share = {0.0};
      bp.skid_v = {1.0};
      bp.skid_w = {1.0};
      bp.skid_w_in_place = 1.0;
    }
    drive_ = std::make_unique<BaseDrive>(bp);
    servo_ = std::make_unique<ArmServo>(m_, profile_, profile_.gravity_ff, profile_.motion_ff);
    jtc_ = std::make_unique<JtcSampler>(profile_.jtc_rate_hz, profile_.ff_accel_limit);
    base_commands_ = DelayQueue<BaseCommand>(profile_.base_command_delay_s);
    arm_commands_ = DelayQueue<ArmReference>(0.0);  // on receipt: the JTC is on the ROS side
    arm_targets_ = DelayQueue<ArmTarget>(profile_.arm_command_delay_s);
    base_states_ = DelayQueue<PlantState>(profile_.base_state_delay_s);
    arm_states_ = DelayQueue<PlantState>(profile_.arm_state_delay_s);
    for (int i = 0; i < 6; ++i) q_ref_(i) = d_->qpos[qadr_arm_[i]];
    jtc_->reset(q_ref_);
    start_target_ = {q_ref_, Vec6::Zero(), Vec6::Zero()};
    mj_fwdPosition(m_, d_);
    servo_->apply(d_, {q_ref_, Vec6::Zero(), Vec6::Zero()}, {});  // hold the start pose (with its gravity feedforward)
    for (int i = 0; i < 3; ++i)
      if (drive_act_[i] >= 0) d_->ctrl[drive_act_[i]] = 0.0;
    for (int a : wheel_left_) d_->ctrl[a] = 0.0;
    for (int a : wheel_right_) d_->ctrl[a] = 0.0;
  }
  mj_fwdPosition(m_, d_);
  if (lidar_) lidar_->attach(m_, d_, seed_);
  measure();
  if (mode_ == PlantMode::Realistic) {  // reported until a later one is due
    base_states_.push(-profile_.base_state_delay_s, truth_);
    arm_states_.push(-profile_.arm_state_delay_s, truth_);
  }
  read_state();
}

const PlantState & Plant::step(const PlantCommand & command, double dt)
{
  if (!m_) throw std::logic_error("plant: step before reset");
  const double n = dt / kPhysicsStepS;
  const long substeps = std::lround(n);
  if (substeps < 1 || std::abs(n - static_cast<double>(substeps)) * kPhysicsStepS > 1e-9)
    throw std::invalid_argument("plant: dt " + std::to_string(dt) + " is not a multiple of the 2 ms physics step");
  const auto wall0 = std::chrono::steady_clock::now();  // the step's wall time
  const auto timed = [&]() -> const PlantState & {
    last_step_wall_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    return state_;
  };
  if (mode_ == PlantMode::Realistic) {
    if (command.arm.target && (command.arm.joint_velocity || !command.arm.points.empty()))
      throw std::invalid_argument("plant: an arm command takes joint velocities, a stream or a joint target, one of them");
    if (command.arm.target && !(command.arm.target->q.allFinite() && command.arm.target->v.allFinite() &&
                                command.arm.target->a.allFinite()))
      throw std::invalid_argument("plant: a non-finite joint target");
    // each part arrives after its delay; the base command keeps its stamp (the watchdog ages it from there)
    base_commands_.push(d_->time, {command.stamp, command.v, command.omega});
    arm_commands_.push(d_->time, command.arm);
    for (long k = 0; k < substeps; ++k) realistic_substep();
    read_state();
    return timed();
  }
  if (!command.arm.joint_velocity) throw std::invalid_argument("plant: the ideal mode takes joint velocities");
  if (command.arm.target) throw std::invalid_argument("plant: the ideal mode takes no joint target (realistic mode only)");
  // the base: the commanded twist, or nothing from rest below the breakaway, judged once per command as the
  // kinematic plant does (KinematicPlant::step)
  Eigen::Vector2d u(command.v, command.omega);
  if (ideal_breakaway_ && base_at_rest() && std::abs(u(0)) < profile_.breakaway_linear_mps &&
      std::abs(u(1)) < profile_.breakaway_yaw_radps)
    u.setZero();
  for (long k = 0; k < substeps; ++k) substep(u, *command.arm.joint_velocity);
  read_state();
  return timed();
}

void Plant::substep(const Eigen::Vector2d & u, const Vec6 & qd)
{
  const double h = kPhysicsStepS;
  executed_ = u;
  double & x = d_->qpos[qadr_base_[0]];
  double & y = d_->qpos[qadr_base_[1]];
  double & yaw = d_->qpos[qadr_base_[2]];
  // the exact arc of a constant (v, omega): the chord 2 sin(omega h / 2) / omega along the mid heading
  const double half = 0.5 * u(1) * h;
  const double chord = std::abs(half) > 1e-9 ? u(0) * std::sin(half) / (0.5 * u(1)) : u(0) * h;
  x += chord * std::cos(yaw + half);
  y += chord * std::sin(yaw + half);
  yaw += u(1) * h;
  d_->qvel[vadr_base_[0]] = u(0) * std::cos(yaw);
  d_->qvel[vadr_base_[1]] = u(0) * std::sin(yaw);
  d_->qvel[vadr_base_[2]] = u(1);
  // arm: integrate the joint velocities, stopped at the joint limits (the commanded velocity unless clamped)
  for (int i = 0; i < 6; ++i) {
    double & q = d_->qpos[qadr_arm_[i]];
    const double free = q + qd(i) * h;
    const double next = std::clamp(free, q_lo_(i), q_hi_(i));
    d_->qvel[vadr_arm_[i]] = next == free ? qd(i) : (next - q) / h;
    q = next;
  }
  ++steps_;
  d_->time = steps_ * h;
  finish_substep();
}

void Plant::realistic_substep()
{
  const double h = kPhysicsStepS, t = d_->time;
  const std::optional<BaseCommand> base = base_commands_.at(t);
  // the base: the limiter on the command that has arrived (none yet: stand), aged from its stamp as a controller's
  // watchdog ages the last message received, applied as a world-frame target of the planar velocity servos (zero
  // lateral velocity in the body frame)
  const Eigen::Vector2d wanted = base ? Eigen::Vector2d(base->v, base->omega) : Eigen::Vector2d::Zero();
  const double age = base ? t - (base->stamp + profile_.base_command_delay_s) : 0.0;
  const Eigen::Vector2d u = drive_->target(wanted, age, h);
  if (wheels_) {  // the skid-steer mapping onto the wheel motors
    const Eigen::Vector2d s = wheel_speeds(u, profile_.effective_track_m, profile_.wheel_radius_m);
    for (int a : wheel_left_) d_->ctrl[a] = s(0);
    for (int a : wheel_right_) d_->ctrl[a] = s(1);
  } else {
    const double yaw = d_->qpos[qadr_base_[2]];
    d_->ctrl[drive_act_[0]] = u(0) * std::cos(yaw);
    d_->ctrl[drive_act_[1]] = u(0) * std::sin(yaw);
    d_->ctrl[drive_act_[2]] = u(1);
  }
  // the arm: joint velocities integrated into the reference, or the stream as the JTC samples it, both on receipt;
  // the drives get the result after the arm command delay (the start pose until it is due)
  ArmTarget target{q_ref_, Vec6::Zero(), Vec6::Zero()};
  const std::optional<ArmReference> arm = arm_commands_.at(t);
  if (arm && arm->joint_velocity) {
    // integrated into the reference, the velocity target zero where a joint limit stops it (no push against the limit)
    const Vec6 free = q_ref_ + h * *arm->joint_velocity;
    q_ref_ = free.cwiseMax(q_lo_).cwiseMin(q_hi_);
    Vec6 qd = *arm->joint_velocity;
    for (int i = 0; i < 6; ++i)
      if (q_ref_(i) != free(i)) qd(i) = 0.0;
    target = {q_ref_, qd, Vec6::Zero()};
  } else if (arm && arm->target) {
    // a real JTC's command (the bridge's ros2_control plugin), held until the next one, limited as the JTC
    // model limits its samples
    target = limited_target(*arm->target, profile_.ff_accel_limit, q_lo_, q_hi_);
    q_ref_ = target.q;
  } else if (arm) {
    target = jtc_->sample(*arm, t, q_ref_);
    q_ref_ = target.q;
  }
  arm_targets_.push(t, target);
  servo_->apply(d_, arm_targets_.at(t).value_or(start_target_), drive_->motion());
  mj_step(m_, d_);
  ++steps_;
  d_->time = steps_ * h;
  finish_substep();
}

void Plant::finish_substep()
{
  update_movers(d_->time);
  mj_fwdPosition(m_, d_);  // current kinematics and contacts (ideal: logged only; realistic: mj_step pushed already)
  // a robot contact in this substep (ground_truth()'s filter: a wheel on the ground is none)
  for (int c = 0; c < d_->ncon; ++c) {
    const char * a = mj_id2name(m_, mjOBJ_GEOM, d_->contact[c].geom[0]);
    const char * b = mj_id2name(m_, mjOBJ_GEOM, d_->contact[c].geom[1]);
    const bool ar = starts_with(a, "robot/"), br = starts_with(b, "robot/");
    if (!ar && !br) continue;
    const char * robot = ar ? a : b;
    const char * other = ar ? b : a;
    if (other && std::string(other) == "ground" && std::string(robot).find("_wheel_") != std::string::npos) continue;
    ++substep_contacts_;
    break;
  }
  if (lidar_) {  // each cast batch records the configuration it was cast from
    AcquisitionState robot;
    robot.known = true;
    const Pose2 base = base_pose();
    robot.x = base.x;
    robot.y = base.y;
    robot.yaw = base.yaw;
    for (int i = 0; i < 6; ++i) robot.q(i) = d_->qpos[qadr_arm_[i]];
    lidar_->advance(m_, d_, d_->time, robot);
  }
  if (mode_ == PlantMode::Realistic) {  // the state delays work at the physics step, whatever the caller's step
    measure();
    base_states_.push(d_->time, truth_);
    arm_states_.push(d_->time, truth_);
  }
}

void Plant::update_movers(double t)
{
  if (movers_.empty()) return;
  const Pose2 pose = base_pose();
  const Eigen::Vector2d robot(pose.x, pose.y);
  mj_kinematics(m_, d_);  // the robot's geoms where the base and arm now are
  for (Mover & mover : movers_) {
    const Eigen::Vector2d previous = mover.motion.position();
    const Eigen::Vector2d next = mover.motion.next(t, robot);
    if (next == previous) {
      mover.motion.commit(t, next);
      continue;
    }
    // the mover's box at its next position, held while any robot geom is within the stand-off (an overlap of the
    // box grown by the stand-off)
    double * pos = d_->mocap_pos + 3 * mover.mocap;
    pos[0] = next.x();
    pos[1] = next.y();
    pos[2] = mover.height / 2.0;
    mj_kinematics(m_, d_);
    bool blocked = false;
    for (int g : robot_geoms_) {
      if (!movers_yield_) break;  // told not to yield: it walks on
      if (mj_geomDistance(m_, d_, mover.geom, g, kMoverStandOffM, nullptr) < kMoverStandOffM) {
        blocked = true;
        break;
      }
    }
    if (blocked) {
      pos[0] = previous.x();
      pos[1] = previous.y();
      mover.motion.hold(t);
    } else {
      mover.motion.commit(t, next);
    }
  }
}

bool Plant::base_at_rest() const
{
  // ideal: the twist executed last; realistic: the reported (delayed) one, as the node judges it from odometry
  const Eigen::Vector2d twist = mode_ == PlantMode::Realistic ? Eigen::Vector2d(state_.v, state_.omega) : executed_;
  return std::abs(twist(0)) < profile_.rest_linear_mps && std::abs(twist(1)) < profile_.rest_yaw_radps;
}

void Plant::read_state()
{
  if (mode_ == PlantMode::Realistic) {  // the base and the arm as measured their delays ago (the start until due)
    const auto base = base_states_.at(d_->time), arm = arm_states_.at(d_->time);
    state_ = base ? *base : truth_;
    const PlantState & a = arm ? *arm : truth_;
    state_.q = a.q;
    state_.qd = a.qd;
    state_.panel = a.panel;  // the panel follows the arm's measurement
    state_.t = d_->time;     // reported now
    state_.q_ref = q_ref_;   // the controller's own reference is current; only the measurement is late
    return;
  }
  measure();
  state_ = truth_;
}

void Plant::measure()
{
  PlantState & s = truth_;
  s.t = d_->time;
  s.base = base_pose();
  if (mode_ == PlantMode::Realistic) {  // the measured twist in the body frame
    const Eigen::Vector2d twist = base_twist();
    s.v = twist(0);
    s.omega = twist(1);
  } else {
    s.v = executed_(0);
    s.omega = executed_(1);
  }
  for (int i = 0; i < 6; ++i) {
    s.q(i) = d_->qpos[qadr_arm_[i]];
    s.qd(i) = d_->qvel[vadr_arm_[i]];
  }
  s.q_ref = mode_ == PlantMode::Realistic ? q_ref_ : s.q;
  if (panel_body_ >= 0) {
    s.panel = Eigen::Isometry3d::Identity();
    s.panel.translation() = Eigen::Map<const Eigen::Vector3d>(d_->xpos + 3 * panel_body_);
    s.panel.linear() =
      Eigen::Quaterniond(d_->xquat[4 * panel_body_], d_->xquat[4 * panel_body_ + 1], d_->xquat[4 * panel_body_ + 2],
                         d_->xquat[4 * panel_body_ + 3])
        .toRotationMatrix();
  }
}

Pose2 Plant::base_pose() const
{
  if (!wheels_) return {d_->qpos[qadr_base_[0]], d_->qpos[qadr_base_[1]], d_->qpos[qadr_base_[2]]};
  const double * q = d_->qpos + free_qadr_;
  return {q[0], q[1], std::atan2(2.0 * (q[3] * q[6] + q[4] * q[5]), 1.0 - 2.0 * (q[5] * q[5] + q[6] * q[6]))};
}

Eigen::Vector2d Plant::base_twist() const
{
  const double yaw = base_pose().yaw, c = std::cos(yaw), s = std::sin(yaw);
  if (!wheels_) return {c * d_->qvel[vadr_base_[0]] + s * d_->qvel[vadr_base_[1]], d_->qvel[vadr_base_[2]]};
  // the free joint: world-frame linear velocity, body-frame angular velocity (its z: the yaw rate on level ground)
  const double * v = d_->qvel + free_vadr_;
  return {c * v[0] + s * v[1], v[5]};
}

GroundTruth Plant::ground_truth() const
{
  GroundTruth truth;
  // broad phase: bounding spheres within the reach of the closest pair found so far (at most 2 m)
  constexpr double kReach = 2.0;
  auto * d = const_cast<mjData *>(d_);  // mj_geomDistance reads positions only
  for (int r : robot_geoms_) {
    const Eigen::Map<const Eigen::Vector3d> pr(d_->geom_xpos + 3 * r);
    for (int w : world_geoms_) {
      const Eigen::Map<const Eigen::Vector3d> pw(d_->geom_xpos + 3 * w);
      const double cap = std::min(kReach, truth.min_clearance_m);
      if ((pr - pw).norm() - m_->geom_rbound[r] - m_->geom_rbound[w] > cap) continue;
      mjtNum fromto[6];
      const double dist = mj_geomDistance(m_, d, r, w, cap, fromto);
      if (dist < cap && dist < truth.min_clearance_m) {  // dist == cap: farther than the cap, no witness
        truth.min_clearance_m = dist;
        truth.robot_geom = mj_id2name(m_, mjOBJ_GEOM, r);
        truth.other_geom = mj_id2name(m_, mjOBJ_GEOM, w);
        truth.witness_robot = Eigen::Vector3d(fromto[0], fromto[1], fromto[2]);
        truth.witness_other = Eigen::Vector3d(fromto[3], fromto[4], fromto[5]);
      }
    }
  }
  for (int c = 0; c < d_->ncon; ++c) {
    const mjContact & con = d_->contact[c];
    const char * a = mj_id2name(m_, mjOBJ_GEOM, con.geom[0]);
    const char * b = mj_id2name(m_, mjOBJ_GEOM, con.geom[1]);
    const bool ar = starts_with(a, "robot/"), br = starts_with(b, "robot/");
    if (!ar && !br) continue;
    // a wheel on the ground is the base standing, not a collision
    const char * robot = ar ? a : b;
    const char * other = ar ? b : a;
    if (other && std::string(other) == "ground" && std::string(robot).find("_wheel_") != std::string::npos) continue;
    Contact contact;
    contact.robot_geom = ar ? a : b;
    contact.other_geom = ar ? (b ? b : "") : (a ? a : "");
    contact.depth = -con.dist;
    contact.pos = Eigen::Vector3d(con.pos[0], con.pos[1], con.pos[2]);
    truth.contacts.push_back(contact);
  }
  // the robot against itself, over the model's explicit self pairs (robot geoms touch only
  // through them)
  for (int p = 0; p < m_->npair; ++p) {
    const int a = m_->pair_geom1[p], b = m_->pair_geom2[p];
    const double cap = std::min(kReach, truth.min_self_clearance_m);
    const double dist = mj_geomDistance(m_, d, a, b, cap, nullptr);
    if (dist < cap) truth.min_self_clearance_m = dist;
  }
  return truth;
}

std::vector<std::pair<std::string, int>> Plant::mover_geoms() const
{
  std::vector<std::pair<std::string, int>> out;
  for (const Mover & mover : movers_) out.emplace_back(mover.motion.spec().name, mover.geom);
  return out;
}

std::vector<std::pair<std::string, Eigen::Vector2d>> Plant::mover_positions() const
{
  std::vector<std::pair<std::string, Eigen::Vector2d>> out;
  for (const Mover & mover : movers_) out.emplace_back(mover.motion.spec().name, mover.motion.position());
  return out;
}

void Plant::enable_lidar(const std::string & pattern_path)
{
  lidar_ = std::make_unique<Lidar>(profile_.lidar, pattern_path.empty() ? profile_.lidar_pattern_path : pattern_path,
                                   profile_.lidar.scan_mode == "instant" ? ScanMode::Instant : ScanMode::Sweep);
  if (m_) lidar_->attach(m_, d_, seed_, d_->time);  // mid-run: the first scan covers the next period
}

std::optional<PlantScan> Plant::scan() { return lidar_ ? lidar_->take_scan() : std::nullopt; }

std::vector<Plant::MoverStatus> Plant::mover_status() const
{
  std::vector<MoverStatus> out;
  for (const Mover & mover : movers_)
    out.push_back({mover.motion.spec().name, mover.motion.position(), mover.motion.walked(), mover.motion.blocked_s(),
                   mover.motion.trigger_time().has_value(), mover.motion.finished()});
  return out;
}

double Plant::mover_robot_distance(const std::string & name) const
{
  double best = std::numeric_limits<double>::infinity();
  auto * d = const_cast<mjData *>(d_);
  for (const Mover & mover : movers_) {
    if (mover.motion.spec().name != name) continue;
    for (int g : robot_geoms_) best = std::min(best, mj_geomDistance(m_, d, mover.geom, g, 10.0, nullptr));
  }
  return best;
}

std::vector<MoverClearance> Plant::mover_clearances() const
{
  std::vector<MoverClearance> out;
  auto * d = const_cast<mjData *>(d_);
  for (const Mover & mover : movers_) {
    MoverClearance c;
    c.name = mover.motion.spec().name;
    for (int g : robot_geoms_) {
      const double dist = mj_geomDistance(m_, d, mover.geom, g, 10.0, nullptr);
      c.robot_m = std::min(c.robot_m, dist);
      if (m_->geom_bodyid[g] == panel_body_) c.panel_m = std::min(c.panel_m, dist);
    }
    out.push_back(c);
  }
  return out;
}

void Plant::move_body(const std::string & name, const Eigen::Vector3d & center, double yaw)
{
  if (!m_) throw std::logic_error("plant: move_body before reset");
  const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str());
  if (body < 0 || m_->body_mocapid[body] < 0) throw std::invalid_argument("plant: no mocap body " + name);
  if (!starts_with(name.c_str(), "reserved/"))
    throw std::invalid_argument("plant: " + name + (starts_with(name.c_str(), "mover/") ? " moves by its scenario motion" : " is not a reserved body"));
  const int id = m_->body_mocapid[body];
  for (int i = 0; i < 3; ++i) d_->mocap_pos[3 * id + i] = center(i);
  d_->mocap_quat[4 * id] = std::cos(yaw / 2.0);
  d_->mocap_quat[4 * id + 1] = 0.0;
  d_->mocap_quat[4 * id + 2] = 0.0;
  d_->mocap_quat[4 * id + 3] = std::sin(yaw / 2.0);
  mj_fwdPosition(m_, d_);
  moved_[name] = {name, center.x(), center.y(), center.z(), yaw};
}

std::vector<Plant::BodyPose> Plant::reserved_positions() const
{
  std::vector<BodyPose> out;
  for (const auto & [name, pose] : moved_) out.push_back(pose);
  return out;
}
}  // namespace site_testbed
