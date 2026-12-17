// The replay: recorded commands replayed open loop through the realistic plant.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include <unistd.h>

#include "site_testbed/replay.hpp"

namespace tb = site_testbed;
namespace fs = std::filesystem;
using nlohmann::json;

namespace
{
// The planar test profile with its calibrated base and delays neutralized: these tests check the replay's mechanics.
tb::RobotProfile profile()
{
  auto p = tb::load_profile(PLANAR_PROFILE_YAML);
  p.skid_share = {0.0};
  p.skid_v = {1.0};
  p.skid_w = {1.0};
  p.skid_w_in_place = 1.0;
  p.base_lag_s.setZero();
  p.base_command_delay_s = 0.0;
  p.arm_command_delay_s = 0.0;
  p.base_state_delay_s = 0.0;
  p.arm_state_delay_s = 0.0;
  p.base_slip.setOnes();
  p.kp << 2000.0, 6000.0, 3500.0, 500.0, 650.0, 300.0;  // fixed drives
  p.kd << 240.0, 360.0, 180.0, 40.0, 35.0, 28.0;
  return p;
}
std::string site() { return SITE_MODEL; }

json input(const tb::RobotProfile & p)
{
  json in;
  std::vector<double> q(p.poses.at("carry").data(), p.poses.at("carry").data() + 6);
  in["start"] = {{"base", {-5.0, -5.5, 0.0}}, {"q", q}};
  in["duration_s"] = 3.0;
  in["sample_period_s"] = 0.02;
  in["base_commands"] = json::array();
  for (int k = 0; k <= 150; ++k) in["base_commands"].push_back({0.02 * k, 0.3, 0.0});
  std::vector<double> q1 = q;
  q1[0] += 0.4;
  in["arm_streams"] = json::array({{{"t", 0.5}, {"start", 0.5},
                                    {"points", {{{"t", 0.0}, {"q", q}, {"v", std::vector<double>(6, 0.0)}},
                                                {{"t", 1.0}, {"q", q1}, {"v", std::vector<double>(6, 0.0)}}}}}});
  return in;
}
}  // namespace

TEST(Replay, ReplaysBaseAndArmCommands)
{
  const auto p = profile();
  const json out = tb::replay(input(p), p, site());
  ASSERT_EQ(out.at("t").size(), 151u);  // 0 .. 3 s every 0.02 s
  EXPECT_NEAR(out.at("twist").back().at(0).get<double>(), 0.3, 0.01);
  EXPECT_NEAR(out.at("q").back().at(0).get<double>(), p.poses.at("carry")(0) + 0.4, 3e-3);
  EXPECT_NEAR(out.at("base").back().at(0).get<double>(), -5.0 + 0.3 * 3.0 - 0.5 * 0.3 * 0.6, 0.03);  // the 0.6 s ramp
}

TEST(Replay, ParamsOverrideTheProfile)
{
  const auto p = profile();
  json in = input(p);
  in["params"] = {{"base_command_delay_s", 0.1}, {"kp.0", 1000.0}, {"base_slip", {0.9, 1.0}}};
  const json out = tb::replay(in, p, site());
  EXPECT_DOUBLE_EQ(out.at("params").at("base_command_delay_s").get<double>(), 0.1);
  EXPECT_DOUBLE_EQ(out.at("params").at("kp").at(0).get<double>(), 1000.0);
  EXPECT_NEAR(out.at("twist").back().at(0).get<double>(), 0.27, 0.01);
  // with the delay the base starts later: at 0.1 s it has not moved
  EXPECT_DOUBLE_EQ(out.at("base").at(5).at(0).get<double>(), -5.0);
}

TEST(Replay, RejectsUnknownOrInvalidParams)
{
  auto p = profile();
  EXPECT_THROW(tb::apply_overrides(p, json{{"kq", 1.0}}), std::invalid_argument);
  EXPECT_THROW(tb::apply_overrides(p, json{{"kp.2abc", 1.0}}), std::invalid_argument);
  EXPECT_THROW(tb::apply_overrides(p, json{{"gravity_ff.1", true}}), std::invalid_argument);
  EXPECT_THROW(tb::apply_overrides(p, json{{"kp.0", 0.0}}), std::invalid_argument);  // the servo divides by kp
  EXPECT_THROW(tb::apply_overrides(p, json{{"arm_command_delay_s", -0.01}}), std::invalid_argument);
}

TEST(Replay, AGapInTheCommandsLetsTheWatchdogStop)
{
  // the watchdog: no base command for more than 0.5 s brakes the base, as a transport stall in a recording would
  const auto p = profile();
  json in = input(p);
  in["base_commands"] = json::array({{0.0, 0.3, 0.0}});  // one command, then nothing
  const json out = tb::replay(in, p, site());
  EXPECT_NEAR(out.at("twist").back().at(0).get<double>(), 0.0, 0.01);
}

TEST(Replay, UnstampedStreamsStartOnReceiptAfterTheArmDelay)
{
  // a stream without "start" (an unstamped trajectory) starts when it arrives; the JTC's output reaches the drives
  // after the arm delay, which shifts the whole motion once
  double moved_at[2];
  for (const double delay : {0.0, 0.1}) {
    const auto p = profile();
    json in = input(p);
    in["arm_streams"][0].erase("start");
    in["params"] = {{"arm_command_delay_s", delay}};
    in["sample_period_s"] = 0.002;
    const json out = tb::replay(in, p, site());
    const double q0 = out.at("q").at(0).at(0).get<double>();
    moved_at[delay > 0.0] = -1.0;
    for (size_t k = 0; k < out.at("t").size(); ++k)
      if (out.at("q").at(k).at(0).get<double>() > q0 + 0.01) {
        moved_at[delay > 0.0] = out.at("t").at(k).get<double>();
        break;
      }
  }
  EXPECT_NEAR(moved_at[1] - moved_at[0], 0.1, 0.006);
}

TEST(Replay, TheGroundWorldHasNoSiteBoxes)
{
  // driving into the site's ColumnE (centre x 18.8, 0.4 m wide): the site stops the base, the ground world does not
  const auto p = profile();
  double reached[2];
  for (const std::string world : {"site", "ground"}) {
    json in = input(p);
    in["start"]["base"] = {17.6, 11.25, 0.0};
    in["duration_s"] = 6.0;
    in["world"] = world;
    in["base_commands"] = json::array();
    for (int k = 0; k <= 300; ++k) in["base_commands"].push_back({0.02 * k, 0.3, 0.0});
    const json out = tb::replay(in, p, site());
    reached[world == "ground"] = out.at("base").back().at(0).get<double>();
    ASSERT_EQ(out.at("q_ref").back().size(), 6u);
  }
  EXPECT_LT(reached[0], 18.8 - 0.2 - 0.4);  // the wheels (x + 0.44) at the column's face
  EXPECT_GT(reached[1], 18.8);
}

TEST(Replay, TakesASkidMap)
{
  const auto p = profile();
  json in = input(p);
  in["params"] = {{"base_skid", {{"share", {0.0, 1.0}}, {"v", {0.5, 0.5}}, {"w", {1.0, 1.0}}, {"w_in_place", 1.0}}}};
  const json out = tb::replay(in, p, site());
  EXPECT_NEAR(out.at("twist").back().at(0).get<double>(), 0.15, 0.01);  // straight at half the commanded 0.3 m/s
  EXPECT_EQ(out.at("params").at("base_skid").at("v").at(0).get<double>(), 0.5);
  json bad = in;
  bad["params"]["base_skid"]["share"] = {1.0, 0.0};
  EXPECT_THROW(tb::replay(bad, p, site()), std::invalid_argument);
  json negative = in;
  negative["params"]["base_skid"]["v"] = {0.5, -0.5};
  EXPECT_THROW(tb::replay(negative, p, site()), std::invalid_argument);
  json malformed = in;
  malformed["params"]["base_skid"] = {{"share", "x"}};
  EXPECT_THROW(tb::replay(malformed, p, site()), std::invalid_argument);
}

TEST(Replay, OverridesTheWheelsBaseAndReportsResolvedGains)
{
  // the default profile: its wheels base and gain rule take overrides for commissioning
  const auto p = tb::load_profile(PROFILE_YAML);
  json in = input(p);
  in["world"] = "ground";
  in["duration_s"] = 0.2;
  in["params"] = {{"effective_track_m", 2.0}, {"wheel_speed_max", 10.0}, {"wheel_kv", 500.0}, {"contact_mu", 0.5},
                  {"contact_impratio", 5.0}, {"gain_bandwidth_hz", 8.0}};
  const json out = tb::replay(in, p, site());
  const json & params = out.at("params");
  EXPECT_DOUBLE_EQ(params.at("effective_track_m").get<double>(), 2.0);
  EXPECT_DOUBLE_EQ(params.at("wheel_speed_max").get<double>(), 10.0);
  EXPECT_DOUBLE_EQ(params.at("wheel_kv").get<double>(), 500.0);
  EXPECT_DOUBLE_EQ(params.at("contact_mu").get<double>(), 0.5);
  EXPECT_DOUBLE_EQ(params.at("contact_impratio").get<double>(), 5.0);
  EXPECT_DOUBLE_EQ(params.at("gain_bandwidth_hz").get<double>(), 8.0);
  EXPECT_EQ(params.at("base_model").get<std::string>(), "wheels");
  EXPECT_GT(params.at("kp").at(1).get<double>(), 100.0);  // resolved by the rule, not the unit placeholders
}

TEST(Replay, RejectsExplicitGainsUnderAGainRule)
{
  const auto p = tb::load_profile(PROFILE_YAML);
  json in = input(p);
  in["params"] = {{"kp.0", 3000.0}};
  EXPECT_THROW(tb::replay(in, p, site()), std::invalid_argument);
  in["params"] = {{"wheel_kv", 0.0}};
  EXPECT_THROW(tb::replay(in, p, site()), std::invalid_argument);
}

TEST(Replay, RejectsWheelOverridesOnAPlanarBase)
{
  // the planar profile has no wheels: wheel_kv, contact_mu and contact_impratio would change nothing there
  auto p = profile();  // the planar test profile
  ASSERT_EQ(p.base_model, tb::BaseModel::Planar);
  for (const char * key : {"wheel_kv", "contact_mu", "contact_impratio"})
    EXPECT_THROW(tb::apply_overrides(p, json{{key, 1.0}}), std::invalid_argument) << key;
}

namespace
{
// The message of the replay's std::invalid_argument for `in` ("" when it runs).
std::string replay_error(const json & in, const tb::RobotProfile & p)
{
  try {
    tb::replay(in, p, site());
  } catch (const std::invalid_argument & e) {
    return e.what();
  }
  return "";
}
}  // namespace

TEST(Replay, RejectsNonIncreasingTimes)
{
  const auto p = profile();
  json in = input(p);
  in["base_commands"] = json::array({{0.0, 0.5, 0.0}, {2.0, 0.0, 0.0}, {1.0, 0.8, 0.0}});
  const std::string error = replay_error(in, p);
  EXPECT_NE(error.find("base_commands[2]"), std::string::npos) << error;
  in["base_commands"] = json::array({{0.0, 0.5, 0.0}, {0.0, 0.3, 0.0}});
  EXPECT_NE(replay_error(in, p).find("base_commands[1]"), std::string::npos);
}

TEST(Replay, RejectsNonFiniteValues)
{
  const auto p = profile();
  json in = input(p);
  in["base_commands"][3][1] = std::nan("");
  EXPECT_NE(replay_error(in, p).find("base_commands[3]"), std::string::npos);
  in = input(p);
  in["start"]["q"][2] = std::numeric_limits<double>::infinity();
  EXPECT_NE(replay_error(in, p).find("start.q"), std::string::npos);
  in = input(p);
  in["arm_streams"][0]["points"][1]["v"][0] = std::nan("");
  EXPECT_NE(replay_error(in, p).find("arm_streams[0].points[1]"), std::string::npos);
}

TEST(Replay, NamesAMalformedEntry)
{
  const auto p = profile();
  json in = input(p);
  in["base_commands"][4] = {0.1, 0.3};  // two numbers
  EXPECT_NE(replay_error(in, p).find("base_commands[4]"), std::string::npos);
  in = input(p);
  in["start"].erase("q");
  EXPECT_NE(replay_error(in, p).find("start"), std::string::npos);
  in = input(p);
  in["duration_s"] = -1.0;
  EXPECT_NE(replay_error(in, p).find("duration_s"), std::string::npos);
}

TEST(Replay, RejectsAnUnknownEntry)
{
  const auto p = profile();
  json in = input(p);
  in["wrold"] = "ground";  // a misspelling must not run on the default world
  EXPECT_NE(replay_error(in, p).find("wrold"), std::string::npos);
}

TEST(Replay, RejectsAnUnknownScenario)
{
  const auto p = profile();
  json in = input(p);
  in["scenario"] = "no_such_scenario";
  EXPECT_NE(replay_error(in, p).find("no_such_scenario"), std::string::npos);
  in["scenario"] = "v2_open_yard_nav";
  in["world"] = "ground";  // a scenario brings its own site
  EXPECT_NE(replay_error(in, p).find("world"), std::string::npos);
}

TEST(Replay, StartsAtTheScenarioStart)
{
  const auto p = tb::load_profile(PROFILE_YAML);
  json in;
  in["scenario"] = "v2_open_yard_nav";
  in["duration_s"] = 0.1;
  const json out = tb::replay(in, p, site());
  const json & base = out.at("base").front();
  EXPECT_NEAR(base.at(0).get<double>(), -6.0, 1e-6);
  EXPECT_NEAR(base.at(1).get<double>(), -3.5, 1e-6);
  EXPECT_NEAR(base.at(2).get<double>(), -0.523599, 1e-6);
  for (int j = 0; j < 6; ++j) EXPECT_NEAR(out.at("q").front().at(j).get<double>(), p.poses.at("carry")(j), 1e-9) << j;
}

TEST(Replay, ReportsContactsAndMovers)
{
  // a worker on walkway W1 crosses the spine ahead; a drive into a site column touches it, one into the empty yard not
  const auto p = tb::load_profile(PROFILE_YAML);
  json in;
  in["scenario"] = "v2_worker_crossing_nav";
  in["duration_s"] = 6.0;
  in["base_commands"] = json::array();
  for (int k = 0; k <= 300; ++k) in["base_commands"].push_back({0.02 * k, 0.5, 0.0});
  const json out = tb::replay(in, p, site());
  ASSERT_EQ(out.at("movers").size(), 1u);
  EXPECT_EQ(out.at("movers").front().at("name"), "crossing_worker");
  EXPECT_TRUE(out.at("movers").front().at("triggered").get<bool>());
  json column;
  column["start"] = {{"base", {17.6, 11.25, 0.0}}, {"q", std::vector<double>(p.poses.at("carry").data(), p.poses.at("carry").data() + 6)}};
  column["duration_s"] = 6.0;
  column["base_commands"] = json::array();
  for (int k = 0; k <= 300; ++k) column["base_commands"].push_back({0.02 * k, 0.3, 0.0});
  EXPECT_GT(tb::replay(column, p, site()).at("contacts").get<long>(), 0);
  json open;  // 1.5 m into the empty yard: nothing touched
  open["scenario"] = "v2_open_yard_nav";
  open["duration_s"] = 3.0;
  open["base_commands"] = json::array();
  for (int k = 0; k <= 150; ++k) open["base_commands"].push_back({0.02 * k, 0.5, 0.0});
  EXPECT_EQ(tb::replay(open, p, site()).at("contacts").get<long>(), 0);
}

TEST(Replay, TheOpenYardExampleEndsNearTheGoal)
{
  // examples/drive_open_yard.json: straight at 0.5 m/s from the scenario's start toward its goal, open loop
  std::ifstream file(std::string(EXAMPLES_DIR) + "/drive_open_yard.json");
  ASSERT_TRUE(file.good());
  const json out = tb::replay(json::parse(file), tb::load_profile(PROFILE_YAML), site());
  const json & end = out.at("base").back();
  EXPECT_LT(std::hypot(end.at(0).get<double>() - 3.0, end.at(1).get<double>() + 8.5), 1.0);  // the goal (3.0, -8.5)
  EXPECT_EQ(out.at("contacts").get<long>(), 0);
}

TEST(Replay, RejectsNonIncreasingPointTimes)
{
  const auto p = profile();
  json in = input(p);
  in["arm_streams"][0]["points"][1]["t"] = -0.5;  // before the first point
  const std::string error = replay_error(in, p);
  EXPECT_NE(error.find("arm_streams[0].points[1]"), std::string::npos) << error;
}

TEST(Replay, RejectsUnknownNestedEntries)
{
  const auto p = profile();
  json in = input(p);
  in["arm_streams"][0]["strat"] = 0.05;  // a misspelled "start" must not start the stream on receipt
  EXPECT_NE(replay_error(in, p).find("strat"), std::string::npos);
  in = input(p);
  in["start"]["yaw"] = 0.3;
  EXPECT_NE(replay_error(in, p).find("yaw"), std::string::npos);
  in = input(p);
  in["arm_streams"][0]["points"][0]["a"] = std::vector<double>(6, 0.0);
  EXPECT_NE(replay_error(in, p).find("points[0]"), std::string::npos);
}

TEST(Replay, NamesAMistypedOverride)
{
  const auto p = profile();
  json in = input(p);
  in["params"] = {{"arm_command_delay_s", "soon"}};
  EXPECT_NE(replay_error(in, p).find("arm_command_delay_s"), std::string::npos);
  in["params"] = {{"gravity_ff", 1}};
  EXPECT_NE(replay_error(in, p).find("gravity_ff"), std::string::npos);
}

TEST(Replay, TakesAnyUnsignedSeed)
{
  const auto p = profile();
  json in = input(p);
  in["duration_s"] = 0.1;
  in["seed"] = std::numeric_limits<uint64_t>::max();
  EXPECT_EQ(replay_error(in, p), "");
  in["seed"] = -1;
  EXPECT_NE(replay_error(in, p).find("seed"), std::string::npos);
}

TEST(Replay, RunsAScenarioOfAnotherCatalog)
{
  // "catalog": a user's catalog, its site beside it
  const fs::path dir = fs::temp_directory_path() / ("site_testbed_replay_own_" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir / "sites" / "yard");
  fs::create_directories(dir / "scenarios");
  fs::copy_file(TWO_BOXES_YAML, dir / "sites" / "yard" / "boxes.yaml");
  fs::copy_file(TWO_BOXES_SITE, dir / "sites" / "yard" / "site.xml");
  std::ofstream(dir / "scenarios" / "catalog.yaml")
    << "format: 1\nsite: yard\nscenarios:\n  to_the_wall:\n    description: Toward the wall.\n"
       "    start: [0, 0, 0]\n    arm_pose: carry\n    goals: [[2, 0, 0]]\n";
  const auto p = tb::load_profile(PROFILE_YAML);
  json in;
  in["catalog"] = (dir / "scenarios" / "catalog.yaml").string();
  in["scenario"] = "to_the_wall";
  in["duration_s"] = 8.0;
  in["base_commands"] = json::array();
  for (int k = 0; k <= 400; ++k) in["base_commands"].push_back({0.02 * k, 0.4, 0.0});
  const json out = tb::replay(in, p, site());
  EXPECT_LT(out.at("base").back().at(0).get<double>(), 2.8);  // stopped by the wall at x 2.85 (its face), not driven 3.2 m
  EXPECT_GT(out.at("contacts").get<long>(), 0);
  fs::remove_all(dir);
}

TEST(Replay, RejectsANegativeCommandTime)
{
  const auto p = profile();
  json in = input(p);
  in["base_commands"][0][0] = -0.1;
  EXPECT_NE(replay_error(in, p).find("base_commands[0]"), std::string::npos);
}

TEST(Replay, NamesTheCatalogWhenItCannotBeRead)
{
  const auto p = profile();
  json in;
  in["scenario"] = "v2_open_yard_nav";
  in["catalog"] = "/nonexistent/scenarios/catalog.yaml";
  in["duration_s"] = 0.1;
  const std::string error = replay_error(in, p);
  EXPECT_EQ(error.rfind("replay: catalog:", 0), 0u) << error;
}

TEST(Replay, RejectsANegativeStreamTime)
{
  const auto p = profile();
  json in = input(p);
  in["arm_streams"][0]["t"] = -0.5;
  EXPECT_NE(replay_error(in, p).find("arm_streams[0].t"), std::string::npos);
}
