// The scenario catalog: its format and checks, the scenarios' obstacles and movers in the compiled model, the known
// map, the start, and a scenario's composed model written as MJCF.
#include <gtest/gtest.h>

#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <regex>
#include <string>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "site_testbed/model_builder.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/scenario.hpp"

namespace fs = std::filesystem;
namespace tb = site_testbed;

namespace
{
const tb::ScenarioCatalog & catalog()
{
  static const tb::ScenarioCatalog c;
  return c;
}

struct Compiled
{
  mjModel * m;
  explicit Compiled(const std::string & scenario)
  {
    const tb::Scenario s = catalog().get(scenario);
    m = tb::build_model(tb::load_profile(PROFILE_YAML), tb::site_model_path(s.site), tb::to_setup(s));
  }
  ~Compiled() { mj_deleteModel(m); }
  int geom(const std::string & name) const
  {
    const int g = mj_name2id(m, mjOBJ_GEOM, name.c_str());
    EXPECT_GE(g, 0) << name;
    return g;
  }
  double lo(const std::string & name, int axis) const { return m->geom_pos[3 * geom(name) + axis] - m->geom_size[3 * geom(name) + axis]; }
  double hi(const std::string & name, int axis) const { return m->geom_pos[3 * geom(name) + axis] + m->geom_size[3 * geom(name) + axis]; }
};

// The loader's error for a catalog file of `text` ("" when it loads).
std::string catalog_error(const std::string & text)
{
  const fs::path path = fs::temp_directory_path() / ("site_testbed_catalog_" + std::to_string(getpid()) + ".yaml");
  std::ofstream(path) << text;
  std::string error;
  try {
    tb::ScenarioCatalog c(path.string());
  } catch (const std::runtime_error & e) {
    error = e.what();
  }
  fs::remove(path);
  return error;
}

// A catalog file with one scenario whose text is `scenario` (YAML, indented under its name); the loader's error.
std::string load_error(const std::string & scenario, const std::string & top = "format: 1\nsite: construction_site_v2\n")
{
  return catalog_error(top + "scenarios:\n  probe:\n" + scenario);
}
const std::string kValid = "    description: A probe.\n    start: [0, 0, 0]\n    arm_pose: carry\n    goals: [[1, 0, 0]]\n";

// The scenario of a catalog file with one scenario whose text is `scenario`.
tb::Scenario probe(const std::string & scenario)
{
  const fs::path path = fs::temp_directory_path() / ("site_testbed_probe_" + std::to_string(getpid()) + ".yaml");
  std::ofstream(path) << "format: 1\nsite: construction_site_v2\nscenarios:\n  probe:\n" << scenario;
  const tb::Scenario out = tb::ScenarioCatalog(path.string()).get("probe");
  fs::remove(path);
  return out;
}
}  // namespace

TEST(Catalog, LoadsEveryScenario)
{
  const auto names = catalog().names();
  ASSERT_EQ(names.size(), 12u);
  const auto profile = tb::load_profile(PROFILE_YAML);
  for (const auto & name : names) {
    const tb::Scenario s = catalog().get(name);
    EXPECT_EQ(s.name, name);
    EXPECT_FALSE(s.description.empty()) << name;
    EXPECT_FALSE(s.goals.empty()) << name;
    EXPECT_NO_THROW(tb::start_joints(s, profile)) << name;
    mjModel * m = nullptr;
    EXPECT_NO_THROW(m = tb::build_model(profile, tb::site_model_path(s.site), tb::to_setup(s))) << name;
    mj_deleteModel(m);
  }
}

TEST(Catalog, DescriptionsAreForOutsideReaders)
{
  const std::regex internal(R"(\b(B[1-5]|F[1-3]|E[1-5]|baseline|Phase|user|spec|Task|expected|Expected|campaign)\b)");
  for (const auto & name : catalog().names())
    EXPECT_FALSE(std::regex_search(catalog().get(name).description, internal)) << name;
}

TEST(Catalog, ObstacleStandsOnTheGroundUnlessZIsGiven)
{
  // z is the bottom's height: a beam's underside, a box on the ground without it
  EXPECT_NEAR(Compiled("v2_low_beam_123_nav").lo("scenario/low_beam", 2), 1.23, 1e-9);
  const tb::Scenario pallet = catalog().get("v2_unknown_pallet_nav");
  ASSERT_EQ(pallet.obstacles.size(), 1u);
  EXPECT_NEAR(pallet.obstacles.front().box.center.z(), pallet.obstacles.front().box.size.z() / 2.0, 1e-12);
}

TEST(Catalog, UnknownObstaclesAreInTheWorldButNotTheMap)
{
  const tb::Scenario s = catalog().get("v2_unknown_pallet_nav");
  const auto setup = tb::to_setup(s);
  ASSERT_EQ(setup.boxes.size(), 1u);
  EXPECT_EQ(setup.boxes.front().name, "pallet");
  const auto site = tb::load_site_boxes(s.site);
  const auto map = tb::known_boxes(s);
  EXPECT_EQ(map.size(), site.size());  // the pallet is not on the map
  const tb::Scenario fixture = catalog().get("tilt_fixture_nav");  // two known boxes, an unknown crate between them
  EXPECT_EQ(tb::known_boxes(fixture).size(), site.size() + 2);
  EXPECT_EQ(tb::known_boxes(fixture).back().name, "yawed_pallet");
}

TEST(Catalog, StartJointsAreTheArmPose)
{
  const auto profile = tb::load_profile(PROFILE_YAML);
  EXPECT_EQ(tb::start_joints(catalog().get("v2_open_yard_nav"), profile), profile.poses.at("carry"));
  tb::Scenario s = catalog().get("v2_open_yard_nav");
  s.arm_pose = "nowhere";
  try {
    tb::start_joints(s, profile);
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("nowhere"), std::string::npos) << e.what();
  }
}

TEST(Catalog, RejectsAnUnknownKeyNamingIt)
{
  const std::string error = load_error(kValid + "    goal: [1, 0, 0]\n");
  EXPECT_NE(error.find("probe"), std::string::npos) << error;
  EXPECT_NE(error.find("goal"), std::string::npos) << error;
  const std::string obstacle = load_error(kValid + "    obstacles: [{name: b, x: 1, y: 1, size_x: 1, size_y: 1, height: 1, hieght: 2}]\n");
  EXPECT_NE(obstacle.find("hieght"), std::string::npos) << obstacle;
  EXPECT_NE(load_error(kValid, "format: 1\nsite: construction_site_v2\nsites: x\n").find("sites"), std::string::npos);
}

TEST(Catalog, RejectsAScenarioWithoutGoals)
{
  const std::string none = load_error("    description: A probe.\n    start: [0, 0, 0]\n    arm_pose: carry\n");
  EXPECT_NE(none.find("goals"), std::string::npos) << none;
  const std::string empty = load_error("    description: A probe.\n    start: [0, 0, 0]\n    arm_pose: carry\n    goals: []\n");
  EXPECT_NE(empty.find("goals"), std::string::npos) << empty;
}

TEST(Catalog, RejectsMalformedValuesNamingTheKey)
{
  EXPECT_NE(load_error("    description: A probe.\n    start: [0, 0]\n    arm_pose: carry\n    goals: [[1, 0, 0]]\n").find("start"),
            std::string::npos);
  EXPECT_NE(load_error(kValid + "    timeout_s: soon\n").find("timeout_s"), std::string::npos);
  EXPECT_NE(load_error(kValid + "    obstacles: [{name: b, x: 1, y: 1, size_x: -1, size_y: 1, height: 1}]\n").find("size_x"),
            std::string::npos);
  EXPECT_NE(load_error(kValid + "    obstacles: [{name: b, x: 1, y: 1, size_x: 1, size_y: 1, height: 1},"
                                " {name: b, x: 2, y: 1, size_x: 1, size_y: 1, height: 1}]\n").find("b twice"),
            std::string::npos);  // two obstacles named alike
  EXPECT_NE(load_error(kValid + "    movers: [{name: w, start: [0, 1], end: [0, -1], size_x: 0.5, size_y: 0.5, height: 1.8}]\n")
              .find("speed_mps"),
            std::string::npos);
  EXPECT_NE(load_error(kValid, "format: 2\nsite: construction_site_v2\n").find("format"), std::string::npos);
  EXPECT_EQ(load_error(kValid), "");  // the probe itself loads
}

TEST(Catalog, RejectsADuplicateKeyOrName)
{
  EXPECT_NE(load_error(kValid + "    goals: [[2, 0, 0]]\n").find("goals twice"), std::string::npos);
  EXPECT_NE(load_error(kValid + "    obstacles: [{name: b, x: 1, y: 1, size_x: 1, size_y: 1, height: 1, height: 2}]\n")
              .find("height twice"),
            std::string::npos);
  const std::string twice = catalog_error("format: 1\nsite: construction_site_v2\nscenarios:\n  probe:\n" + kValid +
                                          "  probe:\n" + kValid);
  EXPECT_NE(twice.find("probe twice"), std::string::npos) << twice;
}

TEST(Catalog, RejectsMoversThePlantCannotRun)
{
  const std::string head = kValid + "    movers: [{name: w, start: [0, 1], end: [0, -1], size_x: 0.5, size_y: 0.5, height: 1.8, ";
  const auto error = [&](const std::string & rest) { return load_error(head + rest + "}]\n"); };
  EXPECT_EQ(error("speed_mps: 0.8, trigger_distance_m: 2"), "");  // within the plant's ranges
  EXPECT_NE(error("speed_mps: 3, trigger_distance_m: 2").find("speed_mps"), std::string::npos);
  EXPECT_NE(error("speed_mps: 0.8, trigger_distance_m: 25").find("trigger_distance_m"), std::string::npos);
  EXPECT_NE(error("speed_mps: 0.8, trigger_distance_m: 2, crossings: 11").find("crossings"), std::string::npos);
  EXPECT_NE(error("speed_mps: 0.8, trigger_distance_m: 2, crossings: 1e10").find("crossings"), std::string::npos);
  EXPECT_NE(error("speed_mps: 0.8, trigger_distance_m: 2, dwell_s: 700").find("dwell_s"), std::string::npos);
  EXPECT_NE(load_error(kValid + "    movers: [{name: w, start: [0, 1], end: [0, 1], size_x: 0.5, size_y: 0.5, height: 1.8, "
                                "speed_mps: 0.8, trigger_distance_m: 2}]\n").find("end"),
            std::string::npos);  // a segment shorter than 0.1 m
}

TEST(Catalog, RejectsAnObstacleBelowTheGroundOrNamedLikeASiteBox)
{
  EXPECT_NE(load_error(kValid + "    obstacles: [{name: b, x: 1, y: 1, z: -0.5, size_x: 1, size_y: 1, height: 1}]\n").find("z"),
            std::string::npos);
  const std::string site_box = tb::load_site_boxes("construction_site_v2").front().name;
  const std::string error = load_error(kValid + "    obstacles: [{name: \"" + site_box + "\", x: 1, y: 1, size_x: 1, size_y: 1, height: 1}]\n");
  EXPECT_NE(error.find(site_box), std::string::npos) << error;
}

TEST(Catalog, FindsTheSiteBesideItsCatalog)
{
  // a user's own site and catalog: <dir>/sites/<site>/{boxes.yaml,site.xml} and <dir>/scenarios/catalog.yaml
  const fs::path dir = fs::temp_directory_path() / ("site_testbed_own_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir / "sites" / "yard");
  fs::create_directories(dir / "scenarios");
  fs::copy_file(TWO_BOXES_YAML, dir / "sites" / "yard" / "boxes.yaml");
  fs::copy_file(TWO_BOXES_SITE, dir / "sites" / "yard" / "site.xml");
  std::ofstream(dir / "scenarios" / "catalog.yaml") << "format: 1\nsite: yard\nscenarios:\n  probe:\n" << kValid
                                                    << "    obstacles: [{name: crate2, x: -2, y: 2, size_x: 1, size_y: 1, height: 1}]\n";
  const tb::ScenarioCatalog own((dir / "scenarios" / "catalog.yaml").string());
  const tb::Scenario s = own.get("probe");
  EXPECT_EQ(fs::path(s.site_dir), dir / "sites" / "yard");
  EXPECT_EQ(fs::path(tb::site_model_path(s)), dir / "sites" / "yard" / "site.xml");
  EXPECT_EQ(tb::known_boxes(s).size(), 3u);  // the two site boxes and the known obstacle
  mjModel * m = tb::build_model(tb::load_profile(PROFILE_YAML), tb::site_model_path(s), tb::to_setup(s));
  ASSERT_NE(m, nullptr);
  EXPECT_GE(mj_name2id(m, mjOBJ_GEOM, "site/wall"), 0);
  mj_deleteModel(m);
  fs::remove_all(dir);
}

TEST(Catalog, AScenarioBuiltInCodeUsesTheTestBedsSite)
{
  tb::Scenario s;  // no catalog: no site_dir
  s.name = "by_hand";
  s.site = "construction_site_v2";
  EXPECT_EQ(tb::site_model_path(s), tb::site_model_path("construction_site_v2"));
  EXPECT_EQ(tb::known_boxes(s).size(), tb::load_site_boxes("construction_site_v2").size());
}

TEST(Catalog, ADotInTheCatalogPathStillFindsTheSiteBesideIt)
{
  const fs::path dir = fs::temp_directory_path() / ("site_testbed_dot_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir / "sites" / "yard");
  fs::create_directories(dir / "scenarios");
  fs::copy_file(TWO_BOXES_YAML, dir / "sites" / "yard" / "boxes.yaml");
  fs::copy_file(TWO_BOXES_SITE, dir / "sites" / "yard" / "site.xml");
  std::ofstream(dir / "scenarios" / "catalog.yaml") << "format: 1\nsite: yard\nscenarios:\n  probe:\n" << kValid;
  const tb::ScenarioCatalog own((dir / "scenarios" / "." / "catalog.yaml").string());
  EXPECT_EQ(fs::path(own.get("probe").site_dir), dir / "sites" / "yard");
  fs::remove_all(dir);
}

TEST(Catalog, RejectsAnUnknownSite)
{
  const std::string error = load_error(kValid, "format: 1\nsite: the_moon\n");
  EXPECT_NE(error.find("the_moon"), std::string::npos) << error;
}

TEST(Catalog, UnknownScenarioNamesTheCatalogFile)
{
  try {
    catalog().get("no_such_scenario");
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    const std::string what = e.what();
    EXPECT_NE(what.find("no_such_scenario"), std::string::npos) << what;
    EXPECT_NE(what.find("catalog.yaml"), std::string::npos) << what;
  }
}

TEST(ScenarioFixtures, OnlyTheScenarioBoxesAreAdded)
{
  const Compiled c("gap_turn_nav");
  int scenario_geoms = 0;
  for (int g = 0; g < c.m->ngeom; ++g) scenario_geoms += std::string(mj_id2name(c.m, mjOBJ_GEOM, g) ? mj_id2name(c.m, mjOBJ_GEOM, g) : "").rfind("scenario/", 0) == 0;
  EXPECT_EQ(scenario_geoms, 2);  // the two braces
}

TEST(ScenarioFixtures, MoversBecomeMocapBodies)
{
  const Compiled c("v2_worker_crossing_nav");
  const int body = mj_name2id(c.m, mjOBJ_BODY, "mover/crossing_worker");
  ASSERT_GE(body, 0);
  EXPECT_GE(c.m->body_mocapid[body], 0);
  EXPECT_NEAR(c.m->body_pos[3 * body + 2], 0.9, 1e-12);
}

// The raised gap after a left turn: two braces 0.27 m from the route on either side, above the base.
TEST(ScenarioFixtures, TheRaisedGapIsCentredOnTheTurnedRoute)
{
  const Compiled gt("gap_turn_nav");
  // the route runs north along x = -1.5 after the turn
  EXPECT_NEAR(-1.5 - gt.hi("scenario/brace_left", 0), 0.27, 1e-9);
  EXPECT_NEAR(gt.lo("scenario/brace_right", 0) - (-1.5), 0.27, 1e-9);
  for (const char * brace : {"scenario/brace_left", "scenario/brace_right"}) {
    EXPECT_NEAR(gt.lo(brace, 2), 0.75, 1e-9) << "raised above the base";
    EXPECT_NEAR(gt.hi(brace, 2), 2.2, 1e-9);
  }
  EXPECT_NEAR(gt.hi("scenario/brace_left", 1) - gt.lo("scenario/brace_left", 1), 0.4, 1e-9);  // deep along the travel
}

// A worker who stands between crossings: the dwell reaches the plant; a mover without one stands 0 s.
TEST(ScenarioFixtures, DwellReachesThePlant)
{
  const std::string mover = "    movers: [{name: w, start: [0, 1], end: [0, -1], size_x: 0.5, size_y: 0.5, height: 1.8, "
                            "speed_mps: 0.8, trigger_distance_m: 2";
  const auto leaves = tb::to_setup(probe(kValid + mover + ", crossings: 2, dwell_s: 3}]\n"));
  ASSERT_EQ(leaves.movers.size(), 1u);
  EXPECT_EQ(leaves.movers.front().dwell_s, 3.0);
  EXPECT_EQ(leaves.movers.front().crossings, 2);
  const auto stays = tb::to_setup(probe(kValid + mover + "}]\n"));
  ASSERT_EQ(stays.movers.size(), 1u);
  EXPECT_EQ(stays.movers.front().dwell_s, 0.0);
}

// A box's roll and pitch reach the plant with its yaw, for a known box and for one the map does not have (the plant
// always has every box).
TEST(ScenarioFixtures, CopiesRollAndPitch)
{
  const tb::Scenario s = catalog().get("tilt_fixture_nav");
  const auto setup = tb::to_setup(s);
  ASSERT_EQ(setup.boxes.size(), s.obstacles.size());
  bool tilted_unknown = false;
  for (size_t i = 0; i < s.obstacles.size(); ++i) {
    EXPECT_EQ(setup.boxes[i].roll, s.obstacles[i].box.roll);
    EXPECT_EQ(setup.boxes[i].pitch, s.obstacles[i].box.pitch);
    EXPECT_EQ(setup.boxes[i].yaw, s.obstacles[i].box.yaw);
    tilted_unknown |= !s.obstacles[i].known && (s.obstacles[i].box.roll != 0.0 || s.obstacles[i].box.pitch != 0.0);
  }
  EXPECT_TRUE(tilted_unknown);  // the tilted crate
}

TEST(ScenarioFixtures, TheTiltFixturesBoxesAreTurnedGeoms)
{
  const Compiled c("tilt_fixture_nav");
  const auto quat_is = [&](const std::string & name, const Eigen::Quaterniond & q) {
    const mjtNum * g = c.m->geom_quat + 4 * c.geom(name);
    EXPECT_NEAR(std::abs(g[0] * q.w() + g[1] * q.x() + g[2] * q.y() + g[3] * q.z()), 1.0, 1e-12) << name;
  };
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX(), y = Eigen::Vector3d::UnitY(), z = Eigen::Vector3d::UnitZ();
  quat_is("scenario/tilted_beam", Eigen::Quaterniond(Eigen::AngleAxisd(0.15, x)));
  quat_is("scenario/tilted_crate", Eigen::Quaterniond(Eigen::AngleAxisd(0.3, y) * Eigen::AngleAxisd(0.2, x)));
  quat_is("scenario/yawed_pallet", Eigen::Quaterniond(Eigen::AngleAxisd(0.6, z)));
  EXPECT_NEAR(c.m->geom_pos[3 * c.geom("scenario/tilted_beam") + 2], 1.6, 1e-12);  // it turns about its centre
}

TEST(ModelBuilder, TheExportHasTheScenariosStartAsAKeyframe)
{
  const tb::Scenario s = catalog().get("showcase_nav");
  auto profile = tb::load_profile(PROFILE_YAML);
  const tb::Vec6 q0 = tb::start_joints(s, profile);
  const std::string xml = tb::model_xml(profile, tb::site_model_path(s.site), tb::to_setup(s), true,
                                        tb::StartState{s.start, q0});
  const fs::path path = fs::temp_directory_path() / ("site_testbed_key_" + std::to_string(getpid()) + ".xml");
  std::ofstream(path) << xml;
  char error[1000] = "";
  mjModel * m = mj_loadXML(path.string().c_str(), nullptr, error, sizeof(error));
  fs::remove(path);
  ASSERT_NE(m, nullptr) << error;
  const int key = mj_name2id(m, mjOBJ_KEY, "start");
  ASSERT_GE(key, 0);
  mjData * d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, key);
  mj_forward(m, d);
  const int base = mj_name2id(m, mjOBJ_BODY, "base_footprint");
  EXPECT_NEAR(d->xpos[3 * base], s.start.x, 1e-9);
  EXPECT_NEAR(d->xpos[3 * base + 1], s.start.y, 1e-9);
  EXPECT_NEAR(std::atan2(d->xmat[9 * base + 3], d->xmat[9 * base]), s.start.yaw, 1e-9);
  for (int i = 0; i < 6; ++i)
    EXPECT_NEAR(d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, profile.arm_joints[i].c_str())]], q0(i), 1e-9) << i;
  // the extent a viewer frames and clips by (its near plane scales with it) covers the site, not the parked boxes
  EXPECT_LT(m->stat.extent, 60.0);
  EXPECT_GT(m->stat.extent, 20.0);
  EXPECT_LT(std::abs(m->stat.center[0]), 10.0);
  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST(ModelBuilder, ExportedModelLoadsLikeTheComposedOne)
{
  // the default profile: the base on its wheels, the arm's gains by its rule; the export carries what the plant runs
  const tb::Scenario s = catalog().get("showcase_nav");
  auto profile = tb::load_profile(PROFILE_YAML);
  const bool wheels = profile.base_model == tb::BaseModel::Wheels;
  ASSERT_TRUE(wheels);
  const std::string xml = tb::model_xml(profile, tb::site_model_path(s.site), tb::to_setup(s), wheels);
  const fs::path path = fs::temp_directory_path() / ("site_testbed_export_" + std::to_string(getpid()) + ".xml");
  std::ofstream(path) << xml;
  char error[1000] = "";
  mjModel * exported = mj_loadXML(path.string().c_str(), nullptr, error, sizeof(error));
  fs::remove(path);
  ASSERT_NE(exported, nullptr) << error;
  mjModel * composed = tb::build_model(profile, tb::site_model_path(s.site), tb::to_setup(s), wheels);
  tb::resolve_arm_gains(composed, profile);  // as the plant does at reset
  ASSERT_EQ(exported->nbody, composed->nbody);
  ASSERT_EQ(exported->ngeom, composed->ngeom);
  ASSERT_EQ(exported->nu, composed->nu);
  ASSERT_EQ(exported->nv, composed->nv);
  EXPECT_EQ(exported->nq, composed->nq);
  EXPECT_EQ(exported->nmocap, composed->nmocap);
  EXPECT_EQ(exported->opt.timestep, composed->opt.timestep);
  EXPECT_EQ(exported->opt.integrator, composed->opt.integrator);
  EXPECT_EQ(exported->opt.cone, composed->opt.cone);
  EXPECT_EQ(exported->opt.impratio, composed->opt.impratio);
  // MuJoCo's XML writer keeps 6 significant digits
  const auto near = [](double a, double b) { return std::abs(a - b) <= 1e-5 * std::abs(b) + 1e-12; };
  for (int a = 0; a < composed->nu; ++a) {
    EXPECT_TRUE(near(exported->actuator_gainprm[a * mjNGAIN], composed->actuator_gainprm[a * mjNGAIN])) << a;
    for (int k = 0; k < 3; ++k)
      EXPECT_TRUE(near(exported->actuator_biasprm[a * mjNBIAS + k], composed->actuator_biasprm[a * mjNBIAS + k])) << a;
    EXPECT_EQ(exported->actuator_forcelimited[a], composed->actuator_forcelimited[a]) << a;
    EXPECT_TRUE(near(exported->actuator_forcerange[2 * a + 1], composed->actuator_forcerange[2 * a + 1])) << a;
  }
  for (int v = 0; v < composed->nv; ++v) {
    EXPECT_TRUE(near(exported->dof_armature[v], composed->dof_armature[v])) << v;
    EXPECT_TRUE(near(exported->dof_damping[v], composed->dof_damping[v])) << v;
    EXPECT_TRUE(near(exported->dof_frictionloss[v], composed->dof_frictionloss[v])) << v;
  }
  for (int g = 0; g < composed->ngeom; ++g) EXPECT_TRUE(near(exported->geom_friction[3 * g], composed->geom_friction[3 * g])) << g;
  mj_deleteModel(exported);
  mj_deleteModel(composed);
}

TEST(Scenario, AKnownMapFileHoldsTheSiteAndTheKnownObstaclesOnly)
{
  const fs::path path = fs::temp_directory_path() / ("site_testbed_known_" + std::to_string(getpid()) + ".yaml");
  const tb::Scenario s = catalog().get("showcase_nav");
  const auto known = tb::known_boxes(s);
  tb::write_boxes(known, path.string());
  const YAML::Node root = YAML::LoadFile(path.string());
  fs::remove(path);
  EXPECT_EQ(root["frame_id"].as<std::string>(), "map");
  const YAML::Node boxes = root["boxes"];
  ASSERT_EQ(boxes.size(), known.size());
  int tilted = 0;
  for (std::size_t i = 0; i < known.size(); ++i) {
    const tb::SceneBox & b = known[i];
    EXPECT_EQ(boxes[i]["name"].as<std::string>(), b.name);
    for (int k = 0; k < 3; ++k) {  // to the last bit: a planner that reads the file plans on the same map
      EXPECT_EQ(boxes[i]["center"][k].as<double>(), b.center[k]) << b.name;
      EXPECT_EQ(boxes[i]["size"][k].as<double>(), b.size[k]) << b.name;
    }
    EXPECT_EQ(boxes[i]["yaw"].as<double>(), b.yaw) << b.name;
    const bool leans = b.roll != 0.0 || b.pitch != 0.0;
    tilted += leans;
    EXPECT_EQ(boxes[i]["roll"].IsDefined(), leans) << b.name;
    EXPECT_EQ(boxes[i]["pitch"].IsDefined(), leans) << b.name;
    if (leans) {
      EXPECT_EQ(boxes[i]["roll"].as<double>(), b.roll) << b.name;
      EXPECT_EQ(boxes[i]["pitch"].as<double>(), b.pitch) << b.name;
    }
  }
  EXPECT_GT(tilted, 0) << "the tour has tilted passages";
  int unknown = 0;
  for (const tb::Obstacle & o : s.obstacles) {  // what the robot has to find with its lidar is not in the file
    if (o.known) continue;
    ++unknown;
    for (const auto & box : boxes) EXPECT_NE(box["name"].as<std::string>(), o.box.name);
  }
  EXPECT_EQ(unknown, 2);
}

TEST(Scenario, ABoxesFileKeepsAnyName)
{
  const fs::path path = fs::temp_directory_path() / ("site_testbed_names_" + std::to_string(getpid()) + ".yaml");
  tb::SceneBox box;
  box.name = "a \"quoted\": name, #1";
  box.size = {0.1, 1.0 / 3.0, 1e-7};
  tb::write_boxes({box}, path.string());
  const YAML::Node root = YAML::LoadFile(path.string());
  EXPECT_EQ(root["boxes"][0]["name"].as<std::string>(), box.name);
  EXPECT_EQ(root["boxes"][0]["size"][1].as<double>(), 1.0 / 3.0);
  EXPECT_EQ(root["boxes"][0]["size"][2].as<double>(), 1e-7);
  EXPECT_EQ(root["boxes"][0]["size"][2].Scalar(), "0.0000001") << "without an exponent, which PyYAML reads as text";
  tb::write_boxes({}, path.string());
  EXPECT_EQ(YAML::LoadFile(path.string())["boxes"].size(), 0u);
  fs::remove(path);
}

TEST(Scenario, AWrittenMapIsASiteAgain)
{
  // the boxes of a scenario with leaning obstacles, written and read back as a site's own
  const fs::path dir = fs::temp_directory_path() / ("site_testbed_again_" + std::to_string(getpid()));
  fs::create_directories(dir);
  const auto known = tb::known_boxes(catalog().get("tilt_gap_nav"));
  tb::write_boxes(known, (dir / "boxes.yaml").string());
  tb::Scenario s;
  s.site_dir = dir.string();
  const auto again = tb::load_site_boxes(s);
  fs::remove_all(dir);
  ASSERT_EQ(again.size(), known.size());
  int leaning = 0;
  for (std::size_t i = 0; i < known.size(); ++i) {
    EXPECT_EQ(again[i].yaw, known[i].yaw);
    EXPECT_EQ(again[i].roll, known[i].roll) << known[i].name;
    EXPECT_EQ(again[i].pitch, known[i].pitch) << known[i].name;
    leaning += known[i].roll != 0.0 || known[i].pitch != 0.0;
  }
  EXPECT_GT(leaning, 0);
}

TEST(Scenario, ABoxThatIsNotFiniteIsNotWritten)
{
  const fs::path path = fs::temp_directory_path() / ("site_testbed_nan_" + std::to_string(getpid()) + ".yaml");
  tb::SceneBox box;
  box.name = "lost";
  box.size = {1, 1, 1};
  box.center.y() = NAN;
  try {
    tb::write_boxes({box}, path.string());
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("lost"), std::string::npos) << e.what();
  }
  EXPECT_FALSE(fs::exists(path));
}

TEST(Scenario, ABoxesFileThatCannotBeWrittenIsNamed)
{
  try {
    tb::write_boxes({}, "/no_such_directory/known.yaml");
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("/no_such_directory/known.yaml"), std::string::npos) << e.what();
  }
}
