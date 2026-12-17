#include "site_testbed/model_builder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <limits>
#include <memory>
#include <stdexcept>

#include <Eigen/Geometry>

namespace site_testbed
{
namespace
{
// Drops MuJoCo warnings containing one of `expected` while alive; others go to stderr as before.
class QuietWarnings
{
public:
  explicit QuietWarnings(std::vector<std::string> expected) : previous_(mju_user_warning)
  {
    expected_() = std::move(expected);
    mju_user_warning = &filter;
  }
  ~QuietWarnings() { mju_user_warning = previous_; }

private:
  static std::vector<std::string> & expected_()
  {
    static thread_local std::vector<std::string> e;
    return e;
  }
  static void filter(const char * message)
  {
    for (const auto & e : expected_())
      if (std::string(message).find(e) != std::string::npos) return;
    std::fprintf(stderr, "MuJoCo warning: %s\n", message);
  }
  void (*previous_)(const char *);
};

struct SpecDeleter
{
  void operator()(mjSpec * s) const { mj_deleteSpec(s); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

SpecPtr parse(const std::string & path)
{
  char error[1000] = "";
  mjSpec * s = mj_parseXML(path.c_str(), nullptr, error, sizeof(error));
  if (!s) throw std::runtime_error(path + ": " + error);
  return SpecPtr(s);
}

// The quaternion (w, x, y, z) of a box's axes. Upright (roll = pitch = 0): the yaw's, written as before roll and
// pitch existed; tilted: Rz(yaw) Ry(pitch) Rx(roll).
std::array<double, 4> box_quat(double yaw, double roll, double pitch)
{
  if (roll == 0.0 && pitch == 0.0) return {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
  const Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  return {q.w(), q.x(), q.y(), q.z()};
}

void set_box(mjsGeom * g, const Eigen::Vector3d & center, const Eigen::Vector3d & size, double yaw, double roll = 0.0,
             double pitch = 0.0)
{
  g->type = mjGEOM_BOX;
  for (int i = 0; i < 3; ++i) {
    g->pos[i] = center(i);
    g->size[i] = size(i) / 2.0;
  }
  const auto quat = box_quat(yaw, roll, pitch);
  for (int i = 0; i < 4; ++i) g->quat[i] = quat[i];
  g->contype = 1;
  g->conaffinity = 2;
}

// The site geom `name` equals the box (centre, half size, quaternion up to sign) within 1e-6.
bool same_box(const mjsGeom * g, const SceneBox & box)
{
  for (int i = 0; i < 3; ++i)
    if (std::abs(g->pos[i] - box.center(i)) > 1e-6 || std::abs(g->size[i] - box.size(i) / 2.0) > 1e-6) return false;
  const auto quat = box_quat(box.yaw, box.roll, box.pitch);
  const double dot = g->quat[0] * quat[0] + g->quat[1] * quat[1] + g->quat[2] * quat[2] + g->quat[3] * quat[3];
  const double norm = std::sqrt(g->quat[0] * g->quat[0] + g->quat[1] * g->quat[1] + g->quat[2] * g->quat[2] + g->quat[3] * g->quat[3]);
  return std::abs(std::abs(dot) / norm - 1.0) < 1e-9;
}
int id_of(const mjModel * m, mjtObj type, const std::string & name)
{
  const int id = mj_name2id(m, type, name.c_str());
  if (id < 0) throw std::runtime_error("build_model: the robot model has no " + name);
  return id;
}

// The profile is the one source of the gains and passive joint terms: robot.xml's values are overwritten, so a
// calibrated profile takes effect without regenerating the model.
void apply_profile(mjModel * m, const RobotProfile & p)
{
  for (int i = 0; i < 6; ++i) {
    const int a = id_of(m, mjOBJ_ACTUATOR, "servo/" + p.arm_joints[i]);
    m->actuator_gainprm[a * mjNGAIN] = p.kp(i);
    m->actuator_biasprm[a * mjNBIAS + 1] = -p.kp(i);
    m->actuator_biasprm[a * mjNBIAS + 2] = -p.kd(i);
    const int dof = m->jnt_dofadr[id_of(m, mjOBJ_JOINT, p.arm_joints[i])];
    m->dof_armature[dof] = p.armature(i);
    m->dof_damping[dof] = p.damping(i);
    m->dof_frictionloss[dof] = p.frictionloss(i);
  }
  const char * drives[3] = {"drive/base_x", "drive/base_y", "drive/base_yaw"};
  for (int i = 0; i < 3 && mj_name2id(m, mjOBJ_ACTUATOR, drives[i]) >= 0; ++i) {  // the planar model's drives
    const int a = id_of(m, mjOBJ_ACTUATOR, drives[i]);
    m->actuator_gainprm[a * mjNGAIN] = p.base_servo_kv(i);
    m->actuator_biasprm[a * mjNBIAS + 2] = -p.base_servo_kv(i);
    // the wheels' traction: x and y each up to the drive force (a box around the friction circle), yaw the torque
    const double limit = i < 2 ? p.drive_force_limit_n : p.drive_torque_limit_nm;
    m->actuator_forcelimited[a] = 1;
    m->actuator_forcerange[2 * a] = -limit;
    m->actuator_forcerange[2 * a + 1] = limit;
  }
  // the wheels model: the wheel motors' velocity loop, the ground's friction on the ground and the wheels (MuJoCo takes
  // a pair's larger coefficient), the elliptic cone
  bool wheels = false;
  for (int a = 0; a < m->nu; ++a) {
    const char * name = mj_id2name(m, mjOBJ_ACTUATOR, a);
    if (!name || std::string(name).rfind("wheel/", 0) != 0) continue;
    wheels = true;
    m->actuator_gainprm[a * mjNGAIN] = p.wheel_kv;
    m->actuator_biasprm[a * mjNBIAS + 2] = -p.wheel_kv;
  }
  if (wheels) {
    for (int g = 0; g < m->ngeom; ++g) {
      const char * name = mj_id2name(m, mjOBJ_GEOM, g);
      const std::string n = name ? name : "";
      if (n == "ground" || (n.rfind("robot/", 0) == 0 && n.find("_wheel_") != std::string::npos)) m->geom_friction[3 * g] = p.contact_mu;
    }
    m->opt.cone = mjCONE_ELLIPTIC;
    m->opt.impratio = p.contact_impratio;
  }
  // the armature enters the constant terms computed at qpos0 (inverse weights of the constraint solver)
  mjData * d = mj_makeData(m);
  mj_setConst(m, d);
  mj_deleteData(d);
}

// The composed spec: the site with the robot attached, the scenario's boxes and movers, the reserved bodies, the
// physics options.
SpecPtr compose(const RobotProfile & profile, const std::string & site_mjcf, const ScenarioSetup & scenario, bool wheels)
{
  SpecPtr site = parse(site_mjcf);
  SpecPtr robot = parse(wheels ? profile.model_wheels_path : profile.model_path);
  mjsBody * world = mjs_findBody(site.get(), "world");
  mjsBody * base = mjs_findBody(robot.get(), "base_footprint");
  if (!world || !base) throw std::runtime_error("build_model: no world body in the site or no base_footprint in the robot");
  mjsFrame * frame = mjs_addFrame(world, nullptr);  // a body attaches under a frame
  // the robot keeps its own names (they are unique beside the site's): MuJoCo warns about the empty prefix
  const QuietWarnings quiet({"empty prefix"});
  if (!mjs_attach(frame->element, base->element, "", ""))
    throw std::runtime_error(std::string("build_model: attaching the robot failed: ") + mjs_getError(site.get()));

  for (const SceneBox & box : scenario.boxes) {
    if (mjsElement * existing = mjs_findElement(site.get(), mjOBJ_GEOM, ("site/" + box.name).c_str())) {
      if (!same_box(mjs_asGeom(existing), box))
        throw std::runtime_error("build_model: scenario " + scenario.name + " box " + box.name + " differs from the site box");
      continue;
    }
    mjsGeom * g = mjs_addGeom(world, nullptr);
    mjs_setName(g->element, ("scenario/" + box.name).c_str());
    set_box(g, box.center, box.size, box.yaw, box.roll, box.pitch);
    g->group = 3;
    g->rgba[0] = 0.75f, g->rgba[1] = 0.55f, g->rgba[2] = 0.3f, g->rgba[3] = 1.0f;
  }
  for (const MoverSpec & mover : scenario.movers) {
    mjsBody * b = mjs_addBody(world, nullptr);
    mjs_setName(b->element, ("mover/" + mover.name).c_str());
    b->mocap = 1;
    b->pos[0] = mover.start.x();
    b->pos[1] = mover.start.y();
    b->pos[2] = mover.size.z() / 2.0;
    mjsGeom * g = mjs_addGeom(b, nullptr);
    mjs_setName(g->element, ("mover/" + mover.name).c_str());
    set_box(g, Eigen::Vector3d::Zero(), mover.size, 0.0);
    g->group = 4;
    g->rgba[0] = 0.9f, g->rgba[1] = 0.8f, g->rgba[2] = 0.1f, g->rgba[3] = 1.0f;
  }

  for (int i = 0; i < kReservedBodies; ++i) {
    const std::string name = "reserved/" + std::to_string(i);
    mjsBody * b = mjs_addBody(world, nullptr);
    mjs_setName(b->element, name.c_str());
    b->mocap = 1;
    const Eigen::Vector3d park = reserved_park(i);
    for (int k = 0; k < 3; ++k) b->pos[k] = park(k);
    mjsGeom * g = mjs_addGeom(b, nullptr);
    mjs_setName(g->element, name.c_str());
    set_box(g, Eigen::Vector3d::Zero(), kReservedSize, 0.0);
    g->group = 4;
    g->rgba[0] = 0.9f, g->rgba[1] = 0.2f, g->rgba[2] = 0.9f, g->rgba[3] = 1.0f;
  }

  site->option.timestep = kPhysicsStepS;
  site->option.integrator = mjINT_IMPLICITFAST;
  return site;
}
}  // namespace

mjModel * build_model(const RobotProfile & profile, const std::string & site_mjcf, const ScenarioSetup & scenario, bool wheels)
{
  SpecPtr site = compose(profile, site_mjcf, scenario, wheels);
  std::unique_ptr<mjModel, void (*)(mjModel *)> m(mj_compile(site.get(), nullptr), mj_deleteModel);
  if (!m) throw std::runtime_error(std::string("build_model: ") + mjs_getError(site.get()));
  apply_profile(m.get(), profile);
  return m.release();
}

std::string model_xml(RobotProfile profile, const std::string & site_mjcf, const ScenarioSetup & scenario, bool wheels,
                      const std::optional<StartState> & start)
{
  SpecPtr site = compose(profile, site_mjcf, scenario, wheels);
  std::unique_ptr<mjModel, void (*)(mjModel *)> m(mj_compile(site.get(), nullptr), mj_deleteModel);
  if (!m) throw std::runtime_error(std::string("model_xml: ") + mjs_getError(site.get()));
  apply_profile(m.get(), profile);
  resolve_arm_gains(m.get(), profile);  // as the plant does at reset
  if (!mj_copyBack(site.get(), m.get())) throw std::runtime_error(std::string("model_xml: ") + mjs_getError(site.get()));
  // the extent and centre a viewer frames and clips by (its near plane scales with the extent): the site, its
  // obstacles, the workers and the robot, not the reserved boxes parked a kilometre away
  {
    mjData * d = mj_makeData(m.get());
    mj_kinematics(m.get(), d);
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()), hi = -lo;
    for (int g = 0; g < m->ngeom; ++g) {
      const char * name = mj_id2name(m.get(), mjOBJ_GEOM, g);
      if (m->geom_type[g] == mjGEOM_PLANE || (name && std::string(name).rfind("reserved/", 0) == 0)) continue;
      const Eigen::Map<const Eigen::Vector3d> p(d->geom_xpos + 3 * g);
      lo = lo.cwiseMin(p - Eigen::Vector3d::Constant(m->geom_rbound[g]));
      hi = hi.cwiseMax(p + Eigen::Vector3d::Constant(m->geom_rbound[g]));
    }
    mj_deleteData(d);
    if (lo.allFinite() && hi.allFinite()) {
      const Eigen::Vector3d center = (lo + hi) / 2.0;
      for (int i = 0; i < 3; ++i) site->stat.center[i] = center(i);
      site->stat.extent = (hi - lo).norm() / 2.0;
    }
  }
  if (start) {  // the keyframe "start": the configuration the plant's reset gives (Plant::reset)
    std::vector<mjtNum> qpos(m->qpos0, m->qpos0 + m->nq);
    const auto adr = [&](const std::string & joint) {
      const int j = mj_name2id(m.get(), mjOBJ_JOINT, joint.c_str());
      if (j < 0) throw std::runtime_error("model_xml: the model has no joint " + joint);
      return m->jnt_qposadr[j];
    };
    if (wheels) {  // standing on the ground: base_footprint at z = 0
      mjtNum * q = qpos.data() + adr("base_free");
      q[0] = start->base.x;
      q[1] = start->base.y;
      q[2] = 0.0;
      q[3] = std::cos(start->base.yaw / 2.0);
      q[4] = q[5] = 0.0;
      q[6] = std::sin(start->base.yaw / 2.0);
    } else {
      qpos[adr("base_x")] = start->base.x;
      qpos[adr("base_y")] = start->base.y;
      qpos[adr("base_yaw")] = start->base.yaw;
    }
    for (int i = 0; i < 6; ++i) {
      const int j = mj_name2id(m.get(), mjOBJ_JOINT, profile.arm_joints[i].c_str());
      if (j < 0) throw std::runtime_error("model_xml: the model has no joint " + profile.arm_joints[i]);
      qpos[m->jnt_qposadr[j]] = std::clamp(start->q(i), m->jnt_range[2 * j], m->jnt_range[2 * j + 1]);
    }
    mjsKey * key = mjs_addKey(site.get());
    mjs_setName(key->element, "start");
    mjs_setDouble(key->qpos, qpos.data(), m->nq);
    // the mocap bodies (workers, reserved boxes) where the model places them
    std::vector<mjtNum> mpos(3 * m->nmocap), mquat(4 * m->nmocap);
    for (int b = 0; b < m->nbody; ++b)
      if (m->body_mocapid[b] >= 0) {
        std::copy(m->body_pos + 3 * b, m->body_pos + 3 * b + 3, mpos.begin() + 3 * m->body_mocapid[b]);
        std::copy(m->body_quat + 4 * b, m->body_quat + 4 * b + 4, mquat.begin() + 4 * m->body_mocapid[b]);
      }
    if (m->nmocap > 0) {
      mjs_setDouble(key->mpos, mpos.data(), 3 * m->nmocap);
      mjs_setDouble(key->mquat, mquat.data(), 4 * m->nmocap);
    }
  }
  // a new element and the statistic: MuJoCo writes a spec only as compiled (the profile's values are in it already)
  m.reset(mj_compile(site.get(), nullptr));
  if (!m) throw std::runtime_error(std::string("model_xml: ") + mjs_getError(site.get()));
  char error[1000] = "";
  std::string xml(1 << 20, '\0');
  int result = mj_saveXMLString(site.get(), xml.data(), static_cast<int>(xml.size()), error, sizeof(error));
  if (result > 0) {  // the buffer was too small: the size it needs
    xml.assign(static_cast<size_t>(result) + 1, '\0');
    result = mj_saveXMLString(site.get(), xml.data(), static_cast<int>(xml.size()), error, sizeof(error));
  }
  if (result != 0) throw std::runtime_error(std::string("model_xml: ") + error);
  xml.resize(std::strlen(xml.c_str()));
  return xml;
}

void resolve_arm_gains(mjModel * m, RobotProfile & p)
{
  if (!p.gain_rule.on) return;
  mjData * d = mj_makeData(m);
  const Vec6 & pose = p.poses.at(p.gain_rule.pose);
  int dof[6];
  for (int i = 0; i < 6; ++i) {
    const int j = id_of(m, mjOBJ_JOINT, p.arm_joints[i]);
    d->qpos[m->jnt_qposadr[j]] = pose(i);
    dof[i] = m->jnt_dofadr[j];
  }
  mj_fwdPosition(m, d);
  std::vector<mjtNum> M(static_cast<size_t>(m->nv) * m->nv);
  mj_fullM(m, d, M.data());
  mj_deleteData(d);
  const double w = 2.0 * M_PI * p.gain_rule.bandwidth_hz;
  for (int i = 0; i < 6; ++i) {
    const double inertia = M[static_cast<size_t>(dof[i]) * m->nv + dof[i]];
    p.kp(i) = inertia * w * w;
    p.kd(i) = 2.0 * p.gain_rule.zeta * inertia * w;
    const int a = id_of(m, mjOBJ_ACTUATOR, "servo/" + p.arm_joints[i]);
    m->actuator_gainprm[a * mjNGAIN] = p.kp(i);
    m->actuator_biasprm[a * mjNBIAS + 1] = -p.kp(i);
    m->actuator_biasprm[a * mjNBIAS + 2] = -p.kd(i);
  }
}
}  // namespace site_testbed
