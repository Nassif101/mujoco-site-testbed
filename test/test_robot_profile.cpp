// The robot profile loader: file references relative to the profile, checked values naming their key, the generated
// robot models compile.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>

#include <unistd.h>

#include "site_testbed/paths.hpp"
#include "site_testbed/robot_profile.hpp"

namespace fs = std::filesystem;
namespace tb = site_testbed;

TEST(RobotProfile, LoadsAndResolvesReferences)
{
  const tb::RobotProfile p = tb::load_profile(PROFILE_YAML);
  EXPECT_EQ(p.robot, "mobile_manipulator");
  const std::array<std::string, 6> joints{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  EXPECT_EQ(p.arm_joints, joints);
  EXPECT_TRUE(std::isnan(p.torque_limits_nm(0)));
  EXPECT_DOUBLE_EQ(p.torque_limits_nm(1), 96.0);
  EXPECT_DOUBLE_EQ(p.payload_mass_kg, 3.0);
  EXPECT_TRUE(p.payload_size.isApprox(Eigen::Vector3d(1.2, 1.2, 0.04)));
  EXPECT_TRUE(p.payload_center.isApprox(Eigen::Vector3d(0.0, 0.0, 0.035)));
  ASSERT_EQ(p.poses.count("carry"), 1u);
  EXPECT_EQ(p.lidar.site, "livox_frame");
  EXPECT_EQ(p.lidar_pattern_path, tb::pattern_path());
  EXPECT_DOUBLE_EQ(p.lidar.rate_hz, 10.0);
  EXPECT_EQ(p.lidar.points_per_scan, 20000);
  EXPECT_DOUBLE_EQ(p.lidar.min_range_m, 0.1);
  EXPECT_DOUBLE_EQ(p.lidar.max_range_m, 70.0);
  EXPECT_DOUBLE_EQ(p.lidar.sigma_m, 0.02);
  EXPECT_DOUBLE_EQ(p.lidar.dropout, 0.0);
  EXPECT_DOUBLE_EQ(p.base_limits.v_max_fwd, 0.8);
  EXPECT_DOUBLE_EQ(p.base_limits.stale_s, 0.5);
  EXPECT_DOUBLE_EQ(p.breakaway_linear_mps, 0.0375);
  EXPECT_DOUBLE_EQ(p.breakaway_yaw_radps, 0.07);
  EXPECT_TRUE(p.gain_rule.on);  // the URDF-based default: gains by rule, the URDF's passive terms
  EXPECT_DOUBLE_EQ(p.damping(1), 2.2);
  EXPECT_DOUBLE_EQ(p.frictionloss(0), 0.3);
  EXPECT_DOUBLE_EQ(p.rest_linear_mps, 0.01);
  EXPECT_DOUBLE_EQ(p.rest_yaw_radps, 0.02);
  EXPECT_FALSE(p.ideal_breakaway);
  EXPECT_GE(p.base_command_delay_s, 0.0);  // calibrated values
  EXPECT_GE(p.arm_command_delay_s, 0.0);
  EXPECT_GE(p.base_state_delay_s, 0.0);
  EXPECT_GE(p.arm_state_delay_s, 0.0);
  EXPECT_DOUBLE_EQ(p.ff_accel_limit(1), 1.5);
  EXPECT_EQ(p.skid_share.size(), p.skid_v.size());
  EXPECT_EQ(p.skid_share.size(), p.skid_w.size());
  EXPECT_FALSE(p.skid_share.empty());
}

TEST(RobotProfile, GeneratedModelCompiles)
{
  const tb::RobotProfile p = tb::load_profile(PROFILE_YAML);
  char error[1000] = "";
  mjModel * m = mj_loadXML(p.model_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_NE(m, nullptr) << error;
  EXPECT_EQ(m->njnt, 9);  // base_x, base_y, base_yaw + 6 arm joints
  EXPECT_EQ(m->nu, 9);    // 6 arm servos + 3 base drives
  for (int k = 0; k < 6; ++k) EXPECT_GE(mj_name2id(m, mjOBJ_JOINT, p.arm_joints[k].c_str()), 0);
  EXPECT_GE(mj_name2id(m, mjOBJ_SITE, "livox_frame"), 0);
  EXPECT_GE(mj_name2id(m, mjOBJ_GEOM, "robot/panel"), 0);
  mj_deleteModel(m);
  m = mj_loadXML(p.model_wheels_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_NE(m, nullptr) << error;
  EXPECT_EQ(m->njnt, 11);  // base_free + 4 wheels + 6 arm joints
  EXPECT_EQ(m->nu, 10);    // 6 arm servos + 4 wheel motors
  mj_deleteModel(m);
}

namespace
{
// A copy of the robot's data for this process (tests may run in parallel): profile variants are written into it, so
// their relative references stay valid.
const fs::path & robot_copy()
{
  static const fs::path dir = [] {
    const fs::path d = fs::temp_directory_path() / ("site_testbed_profile_" + std::to_string(getpid()));
    fs::remove_all(d);
    fs::copy(fs::path(PROFILE_YAML).parent_path(), d, fs::copy_options::recursive);
    return d;
  }();
  return dir;
}

// The profile with one change, written into the copy; its path.
std::string write_variant(const std::function<void(YAML::Node &)> & change)
{
  YAML::Node root = YAML::LoadFile(PROFILE_YAML);
  change(root);
  const std::string path = (robot_copy() / "variant.yaml").string();
  std::ofstream(path) << root;
  return path;
}

// The loader's error for the changed profile ("" when it loads).
std::string load_error(const std::function<void(YAML::Node &)> & change)
{
  try {
    tb::load_profile(write_variant(change));
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}
}  // namespace

namespace
{
void without_rule(YAML::Node & r)
{
  r["arm"].remove("gain_rule");
  r["arm"]["kp"] = YAML::Load("[2000, 6000, 3500, 500, 650, 300]");
  r["arm"]["kd"] = YAML::Load("[240, 360, 180, 40, 35, 28]");
}
}  // namespace

TEST(RobotProfile, ParsesBaseModelContactAndGainRule)
{
  // the default model stands on its wheels
  const tb::RobotProfile p = tb::load_profile(PROFILE_YAML);
  EXPECT_EQ(p.base_model, tb::BaseModel::Wheels);
  EXPECT_TRUE(std::filesystem::exists(p.model_wheels_path));
  EXPECT_GT(p.wheel_kv, 0.0);
  EXPECT_DOUBLE_EQ(p.contact_mu, 0.6);
  EXPECT_DOUBLE_EQ(p.contact_impratio, 10.0);
  EXPECT_DOUBLE_EQ(p.gain_rule.bandwidth_hz, 10.0);
  EXPECT_DOUBLE_EQ(p.gain_rule.zeta, 1.0);
  EXPECT_EQ(p.gain_rule.pose, "carry");
}

TEST(RobotProfile, PlanarBaseWithExplicitGains)
{
  const tb::RobotProfile p = tb::load_profile(write_variant([](YAML::Node & r) {
    r["realistic"]["base_model"] = "planar";
    without_rule(r);
    r["arm"]["damping"] = YAML::Load("[0, 0, 0, 0, 0, 0]");
  }));
  EXPECT_EQ(p.base_model, tb::BaseModel::Planar);
  EXPECT_FALSE(p.gain_rule.on);
  EXPECT_DOUBLE_EQ(p.kp(0), 2000.0);
  EXPECT_EQ(p.damping, tb::Vec6::Zero());
}

TEST(RobotProfile, RejectsBadBaseModelContactAndRule)
{
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["base_model"] = "tracks"; }).find("realistic.base_model"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["contact"]["mu"] = 0.0; }).find("realistic.contact"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["contact"]["impratio"] = -1.0; }).find("realistic.contact"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["base"]["wheel_kv"] = 0.0; }).find("base.wheel_kv"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["arm"]["gain_rule"]["bandwidth_hz"] = 0.0; }).find("arm.gain_rule"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["arm"]["gain_rule"]["pose"] = "nowhere"; }).find("arm.gain_rule"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["model_wheels"] = "missing_wheels.xml"; }).find("missing_wheels.xml"), std::string::npos);
}

TEST(RobotProfile, NamesTheFileAndKeyOfABadEntry)
{
  // without a gain rule the gains are required
  EXPECT_NE(load_error([](YAML::Node & r) { r["arm"].remove("gain_rule"); }).find("arm.kp"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { without_rule(r); r["arm"]["kp"].push_back(1.0); }).find("arm.kp"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { without_rule(r); r["arm"]["kp"][2] = "stiff"; }).find("arm.kp"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["arm_joints"][0] = YAML::Node(YAML::NodeType::Map); }).find("arm_joints"),
            std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["lidar"].remove("sigma_m"); }).find("lidar.sigma_m"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["arm"].remove("damping"); }).find("arm.damping"), std::string::npos);
}

TEST(RobotProfile, RejectsOutOfRangeValues)
{
  EXPECT_NE(load_error([](YAML::Node & r) { without_rule(r); r["arm"]["kp"][0] = 0.0; }).find("arm.kp"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { without_rule(r); r["arm"]["kd"][0] = -1.0; }).find("arm.kd"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["lidar"]["dropout"] = 1.5; }).find("lidar.dropout"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["lidar"]["rate_hz"] = 0.0; }).find("lidar.rate_hz"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["lidar"]["min_range_m"] = 80.0; }).find("lidar.min_range_m"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["arm_command_delay_s"] = -0.01; }).find("realistic.arm_command_delay_s"),
            std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["model"] = "missing.xml"; }).find("missing.xml"), std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["base_skid"]["v"].push_back(1.0); }).find("realistic.base_skid"),
            std::string::npos);
  EXPECT_NE(load_error([](YAML::Node & r) {
              r["realistic"]["base_skid"]["share"] = YAML::Load("[0.5, 0.2]");
              r["realistic"]["base_skid"]["v"] = YAML::Load("[1, 1]");
              r["realistic"]["base_skid"]["w"] = YAML::Load("[1, 1]");
            }).find("realistic.base_skid"),
            std::string::npos);  // knots must ascend
  EXPECT_NE(load_error([](YAML::Node & r) {
              r["realistic"]["base_skid"]["share"] = YAML::Load("[0.0, 1.0]");
              r["realistic"]["base_skid"]["v"] = YAML::Load("[1, -0.5]");
              r["realistic"]["base_skid"]["w"] = YAML::Load("[1, 1]");
            }).find("realistic.base_skid"),
            std::string::npos);  // factors must be positive
  EXPECT_NE(load_error([](YAML::Node & r) { r["realistic"]["base_skid"]["w_in_place"] = 0.0; }).find("w_in_place"),
            std::string::npos);
  EXPECT_EQ(load_error([](YAML::Node &) {}), "");  // the profile itself loads
}

TEST(RobotProfile, RejectsMissingKeys)
{
  const fs::path path = robot_copy() / "almost_empty.yaml";
  std::ofstream(path) << "robot: mobile_manipulator\n";
  EXPECT_THROW(tb::load_profile(path.string()), std::runtime_error);
}

TEST(RobotProfile, RejectsGainsBesideAGainRule)
{
  // gains written beside a gain rule would be ignored silently (the rule sets them): an error instead
  const auto with_kp = [](YAML::Node & r) {
    YAML::Node kp;
    for (int i = 0; i < 6; ++i) kp.push_back(100.0);
    r["arm"]["kp"] = kp;
  };
  EXPECT_NE(load_error(with_kp).find("arm.kp"), std::string::npos);
}
