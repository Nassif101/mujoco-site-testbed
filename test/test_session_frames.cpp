// What the run log and a live session write: the session's header, the state and the scans.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include "site_testbed/frames.hpp"
#include "site_testbed/paths.hpp"
#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

#include "session_frames.hpp"

namespace tb = site_testbed;
using nlohmann::json;

namespace
{
struct Decoded
{
  explicit Decoded(const std::string & bytes)
  {
    size_t consumed = 0;
    if (!tb::decode(bytes, type, header, blocks, consumed) || consumed != bytes.size())
      throw std::runtime_error("not one whole frame");
  }
  tb::FrameType type{};
  json header;
  std::vector<std::vector<float>> blocks;
};

// A scenario's plant at its start.
struct World
{
  explicit World(const std::string & name, tb::PlantMode mode = tb::PlantMode::Ideal, double base_state_delay_s = 0.0)
  : scenario(tb::ScenarioCatalog().get(name)), profile([&] {
      tb::RobotProfile p = tb::load_profile(tb::data_dir() + "/robot/profile.yaml");
      p.base_state_delay_s = base_state_delay_s;
      return p;
    }()),
    plant(profile, tb::site_model_path(scenario), mode)
  {
    plant.reset(tb::to_setup(scenario), scenario.start, tb::start_joints(scenario, profile), 1);
  }
  tb::Scenario scenario;
  tb::RobotProfile profile;
  tb::Plant plant;
};

std::set<std::string> keys(const json & object)
{
  std::set<std::string> out;
  for (const auto & [k, v] : object.items()) out.insert(k);
  return out;
}
}  // namespace

TEST(SessionFrames, TheConnectHelloListsTheScenarios)
{
  const Decoded f(tb::connect_hello(tb::PlantMode::Realistic, tb::ScenarioCatalog()));
  EXPECT_EQ(f.type, tb::FrameType::Hello);
  EXPECT_EQ(f.header.at("schema"), tb::kSchemaVersion);
  EXPECT_EQ(f.header.at("server"), "mujoco-site-testbed");
  EXPECT_EQ(f.header.at("mode"), "realistic");
  EXPECT_EQ(f.header.at("scenarios").get<std::vector<std::string>>(), tb::ScenarioCatalog().names());
  EXPECT_FALSE(f.header.contains("scenario")) << "what tells it from a session's header";
}

TEST(SessionFrames, ARunsHeaderKeepsItsKeys)
{
  const World w("v2_open_yard_nav");
  const json header = tb::run_header(w.scenario, w.plant, w.scenario.start, {{"seed", 1}}, "a name");
  EXPECT_EQ(keys(header), (std::set<std::string>{"schema", "scenario", "site", "site_checksum", "controller", "start",
                                                 "goals", "boxes", "movers", "layout", "seed"}));
  EXPECT_EQ(header.at("controller"), "a name");
}

TEST(SessionFrames, AHelloListsEverySiteBoxWithItsTilt)
{
  const World w("tilt_beam_nav");
  const json h = tb::session_header(w.scenario, w.plant, w.scenario.start, {{"seed", 4}}, {{"name", "driver"}});
  EXPECT_EQ(h.at("scenario"), "tilt_beam_nav");
  EXPECT_EQ(h.at("site"), "construction_site_v2");
  EXPECT_EQ(h.at("site_checksum").get<std::string>().rfind("sha256:", 0), 0u);
  EXPECT_EQ(h.at("seed"), 4);
  EXPECT_EQ(h.at("controller").at("name"), "driver");
  // every static box of the model that belongs to the site, the ground apart, where the model has it
  std::size_t in_model = 0;
  const mjModel * m = w.plant.model();
  for (int g = 0; g < m->ngeom; ++g) {
    const char * name = mj_id2name(m, mjOBJ_GEOM, g);
    if (name && std::string(name).rfind("site/", 0) == 0) ++in_model;
  }
  ASSERT_EQ(h.at("site_boxes").size(), in_model);
  ASSERT_GT(in_model, 600u);
  const auto as_in_the_model = [&](const json & b, const std::string & geom) {
    const int g = mj_name2id(m, mjOBJ_GEOM, geom.c_str());
    ASSERT_GE(g, 0) << b;
    for (int i = 0; i < 3; ++i) {
      ASSERT_NEAR(b.at("center").at(i).get<double>(), m->geom_pos[3 * g + i], 1e-6) << b;
      ASSERT_NEAR(b.at("size").at(i).get<double>(), 2.0 * m->geom_size[3 * g + i], 1e-6) << b;
    }
    const auto axis = [](double angle, const Eigen::Vector3d & a) { return Eigen::AngleAxisd(angle, a); };
    const Eigen::Quaterniond r = axis(b.at("rpy").at(2), Eigen::Vector3d::UnitZ()) *
                                 axis(b.at("rpy").at(1), Eigen::Vector3d::UnitY()) *
                                 axis(b.at("rpy").at(0), Eigen::Vector3d::UnitX());
    const double * q = m->geom_quat + 4 * g;
    ASSERT_LT(r.angularDistance(Eigen::Quaterniond(q[0], q[1], q[2], q[3])), 1e-5) << b;
  };
  for (const json & b : h.at("site_boxes")) as_in_the_model(b, "site/" + b.at("name").get<std::string>());
  // the scenario's own boxes: the beam leans
  const auto & boxes = h.at("boxes");
  EXPECT_EQ(boxes.size(), w.scenario.obstacles.size());
  for (const json & b : boxes) as_in_the_model(b, "scenario/" + b.at("name").get<std::string>());
  EXPECT_TRUE(std::any_of(boxes.begin(), boxes.end(), [](const json & b) {
    return std::abs(b.at("rpy").at(0).get<double>()) + std::abs(b.at("rpy").at(1).get<double>()) > 0.1;
  }));
  ASSERT_EQ(h.at("reserved").size(), 4u);
  EXPECT_EQ(h.at("reserved").at(0).at("name"), "reserved/0");
  EXPECT_EQ(h.at("reserved").at(0).at("size").size(), 3u);
}

TEST(SessionFrames, ABoxTheMapLacksIsMarked)
{
  const World w("v2_unknown_pallet_nav");
  const json h = tb::session_header(w.scenario, w.plant, w.scenario.start, json::object(), json::object());
  ASSERT_EQ(h.at("boxes").size(), 1u);
  EXPECT_EQ(h.at("boxes").at(0).at("name"), "pallet");
  EXPECT_EQ(h.at("boxes").at(0).at("known"), false);
  const World tilt("tilt_beam_nav");
  EXPECT_EQ(tb::session_header(tilt.scenario, tilt.plant, tilt.scenario.start, json::object(), json::object())
              .at("boxes").at(0).at("known"), true);
}

TEST(SessionFrames, AStateHasTheTruePoseTheMeasuredAndTheTwist)
{
  World w("v2_worker_crossing_nav", tb::PlantMode::Realistic, 0.1);
  tb::PlantCommand c;
  c.v = 0.4;
  c.omega = 0.3;
  for (int i = 0; i < 50; ++i) {
    c.stamp = w.plant.state().t;
    w.plant.step(c, 0.02);
  }
  const Decoded f(tb::state_frame(w.plant, w.plant.ground_truth(), {{"controller", {{"status", "ok"}}}}));
  EXPECT_EQ(f.type, tb::FrameType::State);
  EXPECT_DOUBLE_EQ(f.header.at("t"), 1.0);
  EXPECT_EQ(f.header.at("contacts"), 0);
  EXPECT_EQ(f.header.at("controller").at("status"), "ok");
  ASSERT_EQ(f.header.at("movers").size(), w.scenario.movers.size());
  const auto mover = w.plant.mover_positions().at(0);
  EXPECT_EQ(f.header.at("movers").at(0), (json{mover.first, mover.second.x(), mover.second.y()}));
  EXPECT_NE(mover.second.x(), mover.second.y());
  ASSERT_EQ(f.blocks.size(), 3u);
  ASSERT_EQ(f.blocks[0].size(), 9u);
  ASSERT_EQ(f.blocks[1].size(), 9u);
  ASSERT_EQ(f.blocks[2].size(), 8u);
  const tb::PlantState & truth = w.plant.true_state();
  const tb::PlantState & seen = w.plant.state();
  EXPECT_FLOAT_EQ(f.blocks[0][0], static_cast<float>(truth.base.x));
  EXPECT_FLOAT_EQ(f.blocks[0][8], static_cast<float>(truth.q(5)));
  EXPECT_FLOAT_EQ(f.blocks[1][0], static_cast<float>(seen.base.x));
  EXPECT_GT(f.blocks[0][0] - f.blocks[1][0], 0.02f) << "the measured state is 0.1 s behind the true one";
  EXPECT_FLOAT_EQ(f.blocks[2][0], static_cast<float>(seen.v));
  EXPECT_FLOAT_EQ(f.blocks[2][1], static_cast<float>(seen.omega));
  EXPECT_NE(seen.omega, truth.omega);
}

TEST(SessionFrames, AStateHasTheContactsAndTheClearance)
{
  World w("v2_open_yard_nav");
  tb::GroundTruth truth;
  EXPECT_TRUE(Decoded(tb::state_frame(w.plant, truth, json::object())).header.at("min_clearance_m").is_null())
    << "nothing near";
  truth.min_clearance_m = 0.25;
  truth.contacts.resize(2);
  const Decoded f(tb::state_frame(w.plant, truth, json::object()));
  EXPECT_EQ(f.header.at("min_clearance_m"), 0.25);
  EXPECT_EQ(f.header.at("contacts"), 2);
}

TEST(SessionFrames, AStateNamesTheBodiesThatWereMoved)
{
  World w("v2_open_yard_nav");
  EXPECT_FALSE(Decoded(tb::state_frame(w.plant, w.plant.ground_truth(), json::object())).header.contains("bodies"));
  w.plant.move_body("reserved/0", {1.0, -2.0, 0.9}, 0.5);
  const Decoded f(tb::state_frame(w.plant, w.plant.ground_truth(), json::object()));
  ASSERT_EQ(f.header.at("bodies").size(), 1u);
  EXPECT_EQ(f.header.at("bodies").at(0), (json{"reserved/0", 1.0, -2.0, 0.9, 0.5}));
}

TEST(SessionFrames, AScanHasItsPointsInTheMapFrame)
{
  World w("v2_open_yard_nav");
  w.plant.enable_lidar();
  tb::PlantCommand c;
  c.arm.joint_velocity = tb::Vec6::Zero();
  c.v = 0.5;
  c.omega = 0.8;  // turning: each cast of a scan has a pose of its own
  std::optional<tb::PlantScan> scan;
  for (int i = 0; i < 50 && !scan; ++i) {
    c.stamp = w.plant.state().t;
    w.plant.step(c, 0.02);
    scan = w.plant.scan();
  }
  ASSERT_TRUE(scan);
  const Decoded f(tb::scan_frame(*scan));
  EXPECT_EQ(f.type, tb::FrameType::Scan);
  EXPECT_DOUBLE_EQ(f.header.at("t"), scan->t_end);
  EXPECT_DOUBLE_EQ(f.header.at("t_start"), scan->t_start);
  EXPECT_EQ(f.header.at("rays"), scan->rays);
  ASSERT_EQ(f.blocks.size(), 3u);
  const std::size_t n = scan->points.size();
  ASSERT_GT(n, 1000u);
  ASSERT_EQ(f.blocks[0].size(), 3 * n);
  ASSERT_EQ(f.blocks[1].size(), n);
  ASSERT_EQ(f.blocks[2].size(), n);
  std::size_t ground = 0, site = 0, on_surface = 0;
  const mjModel * m = w.plant.model();
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d p(f.blocks[0][3 * i], f.blocks[0][3 * i + 1], f.blocks[0][3 * i + 2]);
    if (scan->cls[i] == tb::HitClass::Ground) {
      ++ground;
      ASSERT_LT(std::abs(p.z()), 0.15) << "a ground point lies on the ground (the noise apart)";
    } else if (scan->cls[i] == tb::HitClass::Site) {
      ++site;  // within the noise of the surface of the box it hit
      const int g = scan->geom[i];
      Eigen::Quaterniond r(m->geom_quat[4 * g], m->geom_quat[4 * g + 1], m->geom_quat[4 * g + 2], m->geom_quat[4 * g + 3]);
      const Eigen::Vector3d q = (r.conjugate() * (p - Eigen::Map<const Eigen::Vector3d>(m->geom_pos + 3 * g))).cwiseAbs() -
                                Eigen::Map<const Eigen::Vector3d>(m->geom_size + 3 * g);
      const double distance = q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
      if (std::abs(distance) < 0.08) ++on_surface;
    }
    ASSERT_EQ(f.blocks[1][i], static_cast<float>(scan->cls[i]));
    ASSERT_EQ(f.blocks[2][i], scan->dt[i]);
  }
  EXPECT_GT(scan->dt.back(), 0.05f) << "times that tell the casts apart";
  EXPECT_GT(ground, 100u);
  EXPECT_GT(site, 100u);
  EXPECT_GE(on_surface, site * 99 / 100);
}
