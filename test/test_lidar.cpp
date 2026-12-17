// The Mid-360 lidar in the plant (scans through mujoco-livox-mid360's lidar): exact ranges, sweep distortion, class
// labels, the range rules, scan timing, batches with the robot's configuration, tilted boxes.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <vector>

#include "site_testbed/lidar.hpp"
#include "mid360/pattern.hpp"
#include "site_testbed/model_builder.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"

namespace tb = site_testbed;

namespace
{
tb::RobotProfile profile() { return tb::load_profile(PROFILE_YAML); }
// The scan pattern's directions, for the expected ranges.
const mid360::ScanPattern & pattern()
{
  static const mid360::ScanPattern p = mid360::load_pattern(tb::pattern_path());
  return p;
}

// The open yard with a wall 2 m ahead of the robot and a post to its left.
tb::ScenarioSetup fixture()
{
  tb::ScenarioSetup s;
  s.name = "lidar_fixture";
  s.boxes.push_back({"wall", Eigen::Vector3d(-3.0, -5.5, 1.0), Eigen::Vector3d(0.3, 4.0, 2.0), 0.3});
  s.boxes.push_back({"post", Eigen::Vector3d(-4.6, -4.2, 0.75), Eigen::Vector3d(0.2, 0.2, 1.5), 0.0});
  return s;
}

struct Model
{
  mjModel * m;
  mjData * d;
  explicit Model(const tb::RobotProfile & p, const tb::Vec6 & q, double x = -5.0, double y = -5.5, double yaw = 0.0,
                 const tb::ScenarioSetup & s = fixture())
  {
    m = tb::build_model(p, SITE_MODEL, s);
    d = mj_makeData(m);
    d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "base_x")]] = x;
    d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "base_y")]] = y;
    d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "base_yaw")]] = yaw;
    for (int i = 0; i < 6; ++i) d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, p.arm_joints[i].c_str())]] = q(i);
    mj_fwdPosition(m, d);
  }
  ~Model()
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
};

// The fixture plus two tilted boxes (roll, pitch beside yaw; R = Rz(yaw) Ry(pitch) Rx(roll)):
// a beam over the robot's front, turned about all three axes, and a beam pitched alone off to the side.
const Eigen::Vector3d kBeamCentre(-3.8, -5.5, 1.3), kBeamSize(0.2, 2.0, 0.2);
constexpr double kBeamYaw = 0.4, kBeamRoll = 0.25, kBeamPitch = 0.3;
const Eigen::Vector3d kPitchedCentre(-6.5, -7.5, 1.0), kPitchedSize(2.0, 0.2, 0.2);

tb::ScenarioSetup tilted_fixture()
{
  tb::ScenarioSetup s = fixture();
  s.name = "tilted_fixture";
  s.boxes.push_back({"beam", kBeamCentre, kBeamSize, kBeamYaw, kBeamRoll, kBeamPitch});
  s.boxes.push_back({"pitched", kPitchedCentre, kPitchedSize, 0.0, 0.0, 0.3});
  return s;
}

Eigen::Matrix3d rpy(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

tb::LidarParams params(double sigma = 0.0, bool bvh = true)
{
  tb::LidarParams l = profile().lidar;
  l.sigma_m = sigma;
  l.static_bvh = bvh;
  return l;
}

tb::PlantScan one_scan(tb::Lidar & lidar, const Model & model, double t0 = 0.0)
{
  for (int k = 1; k <= 50; ++k) lidar.advance(model.m, model.d, t0 + k * 0.002);
  auto scan = lidar.take_scan();
  EXPECT_TRUE(scan.has_value());
  return scan ? *scan : tb::PlantScan{};
}

// Exact ray against an oriented box (slab method in the box frame): the entry distance, or infinity.
double ray_box(const Eigen::Vector3d & o, const Eigen::Vector3d & dir, const Eigen::Vector3d & c, const Eigen::Matrix3d & R,
               const Eigen::Vector3d & half)
{
  const Eigen::Vector3d lo = R.transpose() * (o - c), ld = R.transpose() * dir;
  double t0 = -std::numeric_limits<double>::infinity(), t1 = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 3; ++i) {
    if (std::abs(ld(i)) < 1e-15) {
      if (std::abs(lo(i)) > half(i)) return std::numeric_limits<double>::infinity();
      continue;
    }
    double a = (-half(i) - lo(i)) / ld(i), b = (half(i) - lo(i)) / ld(i);
    if (a > b) std::swap(a, b);
    t0 = std::max(t0, a);
    t1 = std::min(t1, b);
  }
  return t0 <= t1 && t0 > 0.0 ? t0 : std::numeric_limits<double>::infinity();
}
}  // namespace

// Every ray of a scan against the exact nearest world hit (static boxes and the ground plane). A ray with a point:
// its range equals the exact one within 1e-6 m plus one float ulp of the stored point (MuJoCo's distance is double,
// PlantScan keeps float points), same geom; on the robot or panel, nothing in the world is nearer. A ray without a point:
// the exact world hit lies outside (0.1, 70) m, or the robot occludes it below the minimum range.
class ExactRanges : public ::testing::TestWithParam<bool>
{
};

TEST_P(ExactRanges, WithoutNoise)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"));
  tb::Lidar lidar(params(0.0, GetParam()), tb::pattern_path(), tb::ScanMode::Instant);
  lidar.attach(model.m, model.d, 1);
  const tb::PlantScan scan = one_scan(lidar, model);
  const int site = mj_name2id(model.m, mjOBJ_SITE, "livox_frame");
  const Eigen::Vector3d origin = Eigen::Map<const Eigen::Vector3d>(model.d->site_xpos + 3 * site);
  const Eigen::Matrix3d R = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(model.d->site_xmat + 9 * site);
  const int ground = mj_name2id(model.m, mjOBJ_GEOM, "ground");
  auto exact = [&](const Eigen::Vector3d & dir, int & geom) {
    double best = dir.z() < 0.0 ? -origin.z() / dir.z() : std::numeric_limits<double>::infinity();
    geom = ground;
    for (int g = 0; g < model.m->ngeom; ++g) {
      if (model.m->geom_type[g] != mjGEOM_BOX || model.m->geom_bodyid[g] != 0) continue;
      const double t = ray_box(origin, dir, Eigen::Map<const Eigen::Vector3d>(model.d->geom_xpos + 3 * g),
                               Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(model.d->geom_xmat + 9 * g),
                               Eigen::Map<const Eigen::Vector3d>(model.m->geom_size + 3 * g));
      if (t < best) best = t, geom = g;
    }
    return best;
  };
  std::map<int, size_t> point_of;
  for (size_t i = 0; i < scan.points.size(); ++i) point_of[scan.ray[i]] = i;
  ASSERT_EQ(scan.rays, 20000);
  int world = 0, robot = 0, empty = 0;
  double worst = 0.0;
  for (int r = 0; r < scan.rays; ++r) {
    const Eigen::Vector3d dir = R * pattern().directions[r];  // scan 0: the window starts at the pattern's start
    int best_geom = -1;
    const double best = exact(dir, best_geom);
    const auto it = point_of.find(r);
    if (it == point_of.end()) {
      ++empty;
      const bool outside = !(best > p.lidar.min_range_m && best < p.lidar.max_range_m);
      int robot_geom = -1;
      mjtNum o[3] = {origin.x(), origin.y(), origin.z()}, v[3] = {dir.x(), dir.y(), dir.z()};
      const double d = mj_ray(model.m, model.d, o, v, nullptr, 1, -1, &robot_geom, nullptr);
      const bool occluded = robot_geom >= 0 && model.m->geom_bodyid[robot_geom] != 0 && d <= p.lidar.min_range_m;
      EXPECT_TRUE(outside || occluded) << "ray " << r << ": exact world hit at " << best << " m but no point";
      continue;
    }
    const size_t i = it->second;
    const double range = scan.points[i].cast<double>().norm();
    if (scan.cls[i] == tb::HitClass::Robot || scan.cls[i] == tb::HitClass::Panel) {
      ++robot;
      EXPECT_GE(best, range - 1e-6) << r;  // the robot is in front of whatever the world has on that ray
      continue;
    }
    ++world;
    worst = std::max(worst, std::abs(range - best));
    EXPECT_NEAR(range, best, 1e-6 + 2.0 * std::numeric_limits<float>::epsilon() * best) << r;
    EXPECT_EQ(scan.geom[i], best_geom) << r;
  }
  std::cout << world << " world points within " << worst << " m of the exact ranges, " << robot << " self-hits, " << empty
            << " rays without a point (all outside the range or occluded)\n";
  EXPECT_GT(world, 5000);  // a carry-pose scan: about 11800 points, a fifth of them on the robot and panel
}

INSTANTIATE_TEST_SUITE_P(Lidar, ExactRanges, ::testing::Values(false, true),
                         [](const auto & info) { return info.param ? std::string("Bvh") : std::string("MujocoRays"); });

TEST(Lidar, SweepDistortsWhenMoving)
{
  const auto p = profile();
  Model model(p, p.poses.at("home"));
  tb::Lidar sweep(params(), tb::pattern_path(), tb::ScanMode::Sweep), instant(params(), tb::pattern_path(), tb::ScanMode::Instant);
  sweep.attach(model.m, model.d, 1);
  instant.attach(model.m, model.d, 1);
  const int x = model.m->jnt_qposadr[mj_name2id(model.m, mjOBJ_JOINT, "base_x")];
  for (int k = 1; k <= 50; ++k) {  // the base drives at 1 m/s during the scan
    model.d->qpos[x] += 0.002;
    mj_fwdPosition(model.m, model.d);
    sweep.advance(model.m, model.d, k * 0.002);
    instant.advance(model.m, model.d, k * 0.002);
  }
  const auto a = sweep.take_scan(), b = instant.take_scan();
  ASSERT_TRUE(a && b);
  // the first slice was cast 0.098 m behind the instant scan's pose: its wall points are that much farther
  std::map<int, double> instant_range;
  for (size_t i = 0; i < b->points.size(); ++i) instant_range[b->ray[i]] = b->points[i].norm();
  int compared = 0;
  for (size_t i = 0; i < a->points.size(); ++i) {
    if (a->ray[i] >= 400 || a->geom[i] != mj_name2id(model.m, mjOBJ_GEOM, "scenario/wall") || !instant_range.count(a->ray[i])) continue;
    EXPECT_GT(a->points[i].norm(), instant_range[a->ray[i]] + 0.05);
    ++compared;
  }
  EXPECT_GT(compared, 0);
}

TEST(Lidar, LabelsByClass)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"));
  tb::Lidar lidar(params(), tb::pattern_path(), tb::ScanMode::Instant);
  lidar.attach(model.m, model.d, 1);
  std::map<tb::HitClass, int> counts;
  for (int s = 0; s < 5; ++s)
    for (auto c : one_scan(lidar, model, 0.1 * s).cls) ++counts[c];
  EXPECT_GT(counts[tb::HitClass::Ground], 0);
  EXPECT_GT(counts[tb::HitClass::Scenario], 0);
  EXPECT_GT(counts[tb::HitClass::Panel] + counts[tb::HitClass::Robot], 0);  // the carried panel shadows the view
  EXPECT_EQ(counts[tb::HitClass::Other], 0);
}

TEST(Lidar, DropsBelowMinRange)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"));
  tb::Lidar lidar(params(0.02), tb::pattern_path(), tb::ScanMode::Instant);
  lidar.attach(model.m, model.d, 1);
  for (int s = 0; s < 3; ++s)
    for (const auto & pt : one_scan(lidar, model, 0.1 * s).points) {
      ASSERT_GT(pt.norm(), p.lidar.min_range_m - 1e-6);
      ASSERT_LT(pt.norm(), p.lidar.max_range_m + 1e-6);
    }
}

// A sensor inside a geom: MuJoCo's ray-box returns the exit face (some engines ignore a collider that contains the ray's
// origin and see the world beyond). The livox site sits 6.7 cm above the chassis, inside no robot geom, so
// this only matters for an obstacle placed over the sensor; the plant then reports the box's inner faces, never a zero
// range.
TEST(Lidar, RayFromInsideGeomSeesTheExitFace)
{
  const auto p = profile();
  tb::ScenarioSetup s;
  s.name = "boxed_in";
  // a 0.3 m box around the sensor (livox at base_link + (0.24, 0, 0.177), base_link 0.21 above the footprint)
  s.boxes.push_back({"cage", Eigen::Vector3d(-5.0 + 0.24, -5.5, 0.387), Eigen::Vector3d(0.3, 0.3, 0.3), 0.0});
  const Model model(p, p.poses.at("home"), -5.0, -5.5, 0.0, s);
  tb::Lidar lidar(params(), tb::pattern_path(), tb::ScanMode::Instant);
  lidar.attach(model.m, model.d, 1);
  const auto scan = one_scan(lidar, model);
  const int cage = mj_name2id(model.m, mjOBJ_GEOM, "scenario/cage");
  int on_cage = 0;
  for (size_t i = 0; i < scan.points.size(); ++i) {
    ASSERT_GT(scan.points[i].norm(), p.lidar.min_range_m);
    on_cage += scan.geom[i] == cage;
    if (scan.geom[i] == cage) ASSERT_LE(scan.points[i].norm(), 0.15 * std::sqrt(3.0) + 1e-6);  // within the cage
  }
  EXPECT_GT(on_cage, 0);
  EXPECT_EQ(scan.cls[0], tb::HitClass::Scenario);
}

TEST(Lidar, NoScanIsLostBetweenReads)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  plant.enable_lidar(tb::pattern_path());
  plant.reset(fixture(), {-5.0, -5.5, 0.0}, p.poses.at("carry"), 3);
  tb::PlantCommand c;
  c.arm.joint_velocity = tb::Vec6::Zero();
  plant.step(c, 0.5);  // five scans complete within one step
  std::vector<uint32_t> seen;
  while (auto s = plant.scan()) seen.push_back(s->scan);
  EXPECT_EQ(seen, (std::vector<uint32_t>{0, 1, 2, 3, 4}));
}

TEST(Lidar, EnabledMidRunStartsAFullScanThen)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  tb::PlantCommand c;
  c.arm.joint_velocity = tb::Vec6::Zero();
  plant.reset(fixture(), {-5.0, -5.5, 0.0}, p.poses.at("carry"), 3);
  plant.step(c, 1.0);
  plant.enable_lidar(tb::pattern_path());
  plant.step(c, 0.1);
  const auto s = plant.scan();
  ASSERT_TRUE(s.has_value());
  EXPECT_NEAR(s->t_start, 1.0, 1e-9);
  EXPECT_NEAR(s->t_end, 1.1, 1e-9);
  for (float dt : s->dt) ASSERT_LE(dt, 0.1f + 1e-6f);
}

TEST(Lidar, PlantScansAtTenHertzOnlyWhenEnabled)
{
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  tb::PlantCommand c;
  c.arm.joint_velocity = tb::Vec6::Zero();
  plant.reset(fixture(), {-5.0, -5.5, 0.0}, p.poses.at("carry"), 3);
  plant.step(c, 0.2);
  EXPECT_FALSE(plant.scan().has_value());  // off by default
  plant.enable_lidar(tb::pattern_path());
  plant.reset(fixture(), {-5.0, -5.5, 0.0}, p.poses.at("carry"), 3);
  int scans = 0;
  for (int k = 0; k < 50; ++k) {  // 1 s
    plant.step(c, 0.02);
    if (auto s = plant.scan()) {
      ++scans;
      EXPECT_EQ(s->rays, 20000);
    }
  }
  EXPECT_EQ(scans, 10);
}

TEST(Lidar, ScansCarryTheirCastTime)
{
  // a scan's wall time casting its rays (for profiling)
  const auto p = profile();
  tb::Plant plant(p, SITE_MODEL, tb::PlantMode::Ideal);
  tb::PlantCommand c;
  c.arm.joint_velocity = tb::Vec6::Zero();
  plant.enable_lidar(tb::pattern_path());
  plant.reset(fixture(), {-5.0, -5.5, 0.0}, p.poses.at("carry"), 3);
  for (int k = 0; k < 10; ++k) plant.step(c, 0.02);
  const auto s = plant.scan();
  ASSERT_TRUE(s.has_value());
  EXPECT_GT(s->cast_s, 0.0);
  EXPECT_LT(s->cast_s, 1.0);
  EXPECT_GT(plant.last_step_wall_s(), 0.0);  // the last step's wall time (physics, drive, servo, lidar)
}

TEST(Lidar, SweepBatchesRecordTheirTimeSensorPoseAndRobotConfiguration)
{
  // one batch per sweep step; the batches partition the points; each records its cast time, the lidar
  // site's world pose then and the configuration it was given (no per-point transforms)
  const auto p = profile();
  Model model(p, p.poses.at("carry"));
  tb::Lidar lidar(params(), tb::pattern_path(), tb::ScanMode::Sweep);
  lidar.attach(model.m, model.d, 1);
  const int yaw = model.m->jnt_qposadr[mj_name2id(model.m, mjOBJ_JOINT, "base_yaw")];
  const int pan = model.m->jnt_qposadr[mj_name2id(model.m, mjOBJ_JOINT, p.arm_joints[0].c_str())];
  const int site = mj_name2id(model.m, mjOBJ_SITE, p.lidar.site.c_str());
  std::vector<Eigen::Vector3d> sites;
  for (int k = 1; k <= 50; ++k) {  // the base turns at 2 rad/s and the arm pans during the scan
    model.d->qpos[yaw] += 0.004;
    model.d->qpos[pan] += 0.002;
    mj_fwdPosition(model.m, model.d);
    sites.push_back(Eigen::Map<const Eigen::Vector3d>(model.d->site_xpos + 3 * site));
    tb::AcquisitionState robot;
    robot.known = true;
    robot.yaw = model.d->qpos[yaw];
    robot.q(0) = model.d->qpos[pan];
    lidar.advance(model.m, model.d, k * 0.002, robot);
  }
  const auto scan = lidar.take_scan();
  ASSERT_TRUE(scan.has_value());
  ASSERT_EQ(scan->batches.size(), 50u);
  int next = 0;
  for (size_t k = 0; k < scan->batches.size(); ++k) {
    const auto & b = scan->batches[k];
    EXPECT_EQ(b.first_point, next);
    next += b.points;
    EXPECT_NEAR(b.t, (k + 1) * 0.002, 1e-12);
    EXPECT_EQ(b.first_ray, static_cast<int>(k) * 400);
    EXPECT_EQ(b.rays, 400);
    EXPECT_TRUE(b.robot.known);
    EXPECT_NEAR(b.robot.yaw, (k + 1) * 0.004, 1e-12);       // the configuration of its own step, not the last
    EXPECT_NEAR(b.robot.q(0), p.poses.at("carry")(0) + (k + 1) * 0.002, 1e-12);
    EXPECT_LT((b.sensor_position - sites[k]).norm(), 1e-12);  // the site where this batch was cast
    for (int i = b.first_point; i < b.first_point + b.points; ++i)
      ASSERT_EQ(scan->ray[i] / 400, static_cast<int>(k)) << "a return outside its batch";
  }
  EXPECT_EQ(next, static_cast<int>(scan->points.size()));
}

TEST(Lidar, ASecondCallAtTheSameTimeKeepsTheFirstConfiguration)
{
  // a caller may advance twice at one time (a paused loop): the second call casts nothing, so the batch cast by the
  // first keeps the first call's configuration. Mutant: the configuration of the latest call at that time
  const auto p = profile();
  Model model(p, p.poses.at("carry"));
  tb::Lidar lidar(params(), tb::pattern_path(), tb::ScanMode::Sweep);
  lidar.attach(model.m, model.d, 1);
  for (int k = 1; k <= 50; ++k) {
    tb::AcquisitionState first, second;
    first.known = second.known = true;
    first.x = k;
    second.x = k + 1000.0;
    lidar.advance(model.m, model.d, k * 0.002, first);
    lidar.advance(model.m, model.d, k * 0.002, second);
  }
  const auto scan = lidar.take_scan();
  ASSERT_TRUE(scan.has_value());
  ASSERT_EQ(scan->batches.size(), 50u);
  for (size_t k = 0; k < scan->batches.size(); ++k) EXPECT_EQ(scan->batches[k].robot.x, static_cast<double>(k + 1)) << k;
}

TEST(Lidar, BatchPosesPutReturnsOnTheSurfaceTheyHitWhileTheBaseTurns)
{
  // a wall return taken to the world through its own batch's sensor pose lies on the wall's face,
  // although the base turned during the sweep; through the scan's last pose it would not
  const auto p = profile();
  Model model(p, p.poses.at("home"));
  tb::Lidar lidar(params(), tb::pattern_path(), tb::ScanMode::Sweep);
  lidar.attach(model.m, model.d, 1);
  const int yaw = model.m->jnt_qposadr[mj_name2id(model.m, mjOBJ_JOINT, "base_yaw")];
  for (int k = 1; k <= 50; ++k) {
    model.d->qpos[yaw] += 0.004;
    mj_fwdPosition(model.m, model.d);
    lidar.advance(model.m, model.d, k * 0.002, tb::AcquisitionState{true, 0, 0, model.d->qpos[yaw], {}});
  }
  const auto scan = lidar.take_scan();
  ASSERT_TRUE(scan.has_value());
  const int wall = mj_name2id(model.m, mjOBJ_GEOM, "scenario/wall");
  const auto & box = fixture().boxes[0];
  const Eigen::Matrix3d R = Eigen::AngleAxisd(box.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto & last = scan->batches.back();
  int checked = 0, displaced = 0;
  for (const auto & b : scan->batches) {
    for (int i = b.first_point; i < b.first_point + b.points; ++i) {
      if (scan->geom[i] != wall) continue;
      const auto local = [&](const Eigen::Vector3d & pos, const Eigen::Quaterniond & rot) -> Eigen::Vector3d {
        return (R.transpose() * (pos + rot * scan->points[i].cast<double>() - box.center)).cwiseAbs();
      };
      const Eigen::Vector3d own = local(b.sensor_position, b.sensor_rotation);
      EXPECT_LT((own - box.size / 2).minCoeff(), 1e-3);  // on the box's surface (some face within a millimetre)
      EXPECT_TRUE(((own - box.size / 2).array() < 1e-3).all()) << (own - box.size / 2).transpose() << " batch t " << b.t;
      const Eigen::Vector3d other = local(last.sensor_position, last.sensor_rotation);
      displaced += ((other - box.size / 2).array() > 0.01).any();
      ++checked;
    }
  }
  EXPECT_GT(checked, 100);
  EXPECT_GT(displaced, checked / 4);  // the scan's last pose misplaces many earlier returns
}

// A scenario box with roll or pitch is a tilted geom; an upright one keeps the
// quaternion it had.
TEST(ScenarioBoxGeom, ATiltedScenarioBoxIsATiltedGeom)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"), -5.0, -5.5, 0.0, tilted_fixture());
  const int g = mj_name2id(model.m, mjOBJ_GEOM, "scenario/beam");
  ASSERT_GE(g, 0);
  const Eigen::Matrix3d expected = rpy(kBeamRoll, kBeamPitch, kBeamYaw);
  const Eigen::Quaterniond q(expected);
  const mjtNum * quat = model.m->geom_quat + 4 * g;
  EXPECT_NEAR(std::abs(quat[0] * q.w() + quat[1] * q.x() + quat[2] * q.y() + quat[3] * q.z()), 1.0, 1e-12);
  const Eigen::Matrix3d R = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(model.d->geom_xmat + 9 * g);
  EXPECT_LT((R - expected).norm(), 1e-12);
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(model.m->geom_pos[3 * g + i], kBeamCentre(i));
    EXPECT_DOUBLE_EQ(model.m->geom_size[3 * g + i], kBeamSize(i) / 2.0);
  }
}

TEST(ScenarioBoxGeom, AnUprightScenarioBoxKeepsItsQuaternion)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"), -5.0, -5.5, 0.0, tilted_fixture());
  const int g = mj_name2id(model.m, mjOBJ_GEOM, "scenario/wall");  // yaw 0.3
  ASSERT_GE(g, 0);
  const mjtNum * quat = model.m->geom_quat + 4 * g;
  // what set_box wrote before roll and pitch existed, through MuJoCo's compiler (which normalizes it)
  const double w = std::cos(0.3 / 2.0), z = std::sin(0.3 / 2.0), norm = std::sqrt(w * w + z * z);
  EXPECT_NEAR(quat[0], w / norm, 1e-15);
  EXPECT_EQ(quat[1], 0.0);
  EXPECT_EQ(quat[2], 0.0);
  EXPECT_NEAR(quat[3], z / norm, 1e-15);
}

// A vertical ray down onto the pitched beam, 0.5 m toward its low (+x) end, meets its tilted top face.
TEST(Lidar, ARayMeetsATiltedBoxOnItsTiltedFace)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"), -5.0, -5.5, 0.0, tilted_fixture());
  const mjtNum from[3] = {kPitchedCentre.x() + 0.5, kPitchedCentre.y(), 3.0}, down[3] = {0.0, 0.0, -1.0};
  int geom = -1;
  const double range = mj_ray(model.m, model.d, from, down, nullptr, 1, -1, &geom, nullptr);
  EXPECT_EQ(geom, mj_name2id(model.m, mjOBJ_GEOM, "scenario/pitched"));
  EXPECT_NEAR(3.0 - range, 1.0 - 0.5 * std::tan(0.3) + 0.1 / std::cos(0.3), 1e-6);
}

// The scan's points on the tilted beam lie on the exact tilted box, by MuJoCo's rays and by the static tree.
class TiltedBox : public ::testing::TestWithParam<bool>
{
};

TEST_P(TiltedBox, ScanPointsLieOnTheTiltedBox)
{
  const auto p = profile();
  const Model model(p, p.poses.at("carry"), -5.0, -5.5, 0.0, tilted_fixture());
  tb::Lidar lidar(params(0.0, GetParam()), tb::pattern_path(), tb::ScanMode::Instant);
  lidar.attach(model.m, model.d, 1);
  const tb::PlantScan scan = one_scan(lidar, model);
  const int site = mj_name2id(model.m, mjOBJ_SITE, "livox_frame");
  const Eigen::Vector3d origin = Eigen::Map<const Eigen::Vector3d>(model.d->site_xpos + 3 * site);
  const Eigen::Matrix3d R = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(model.d->site_xmat + 9 * site);
  const int beam = mj_name2id(model.m, mjOBJ_GEOM, "scenario/beam");
  const Eigen::Matrix3d tilt = rpy(kBeamRoll, kBeamPitch, kBeamYaw);
  int on_beam = 0, missed = 0;
  for (size_t i = 0; i < scan.points.size(); ++i) {
    const Eigen::Vector3d dir = R * pattern().directions[scan.ray[i]];
    const double exact = ray_box(origin, dir, kBeamCentre, tilt, kBeamSize / 2.0);
    const double range = scan.points[i].cast<double>().norm();
    if (scan.geom[i] != beam) {
      // nothing the scan saw lies behind the exact tilted beam
      missed += std::isfinite(exact) && exact < range - 1e-6;
      continue;
    }
    ++on_beam;
    EXPECT_NEAR(range, exact, 1e-6 + 2.0 * std::numeric_limits<float>::epsilon() * exact) << scan.ray[i];
  }
  EXPECT_GT(on_beam, 50);
  EXPECT_EQ(missed, 0);
}

INSTANTIATE_TEST_SUITE_P(Lidar, TiltedBox, ::testing::Values(false, true),
                         [](const auto & info) { return info.param ? std::string("Bvh") : std::string("MujocoRays"); });
