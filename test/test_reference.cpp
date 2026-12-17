// Open-loop replays against a reference recorded with an earlier implementation of this plant on MuJoCo 3.17.0 (the
// same robot, site and profile): driving and turning on the ground, an arm motion of every joint, driving on the site
// with and without the arm moving, and driving into a column of the site (contacts with a box). On MuJoCo 4.2.0 the
// states agree to about 1e-10 (rounding); the guards below leave room for other compilers and CPUs, not for a change of
// behavior.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "site_testbed/replay.hpp"

namespace fs = std::filesystem;
namespace tb = site_testbed;
using nlohmann::json;

namespace
{
// m, rad, and per second for the twist and the joint velocities
constexpr double kPositionGuard = 1e-4, kYawGuard = 1e-4, kJointGuard = 1e-4, kRateGuard = 1e-4;

json read(const fs::path & path)
{
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  return json::parse(in);
}

// The largest difference and the time it occurs at.
struct Gap
{
  double value = 0.0, t = 0.0;
  void see(double v, double at)
  {
    if (v > value) value = v, t = at;
  }
};
std::ostream & operator<<(std::ostream & os, const Gap & g) { return os << g.value << " at t = " << g.t << " s"; }
}  // namespace

TEST(Reference, ReplaysMatchTheMuJoCo3Plant)
{
  const fs::path dir(REFERENCE_DIR);
  const tb::RobotProfile profile = tb::load_profile(PROFILE_YAML);
  int cases = 0;
  for (const auto & entry : fs::directory_iterator(dir / "inputs")) {
    if (entry.path().extension() != ".json") continue;
    const std::string name = entry.path().filename().string();
    const json out = tb::replay(read(entry.path()), profile, SITE_MODEL);
    const json expected = read(dir / "expected" / name);
    const json & t = out.at("t");
    ASSERT_EQ(t.size(), expected.at("t").size()) << name << ": a different number of samples";
    Gap position, yaw, joints, rates;
    for (size_t k = 0; k < t.size(); ++k) {
      const double at = t.at(k).get<double>();
      ASSERT_EQ(at, expected.at("t").at(k).get<double>()) << name << ": sample " << k << " at another time";
      const json & a = out.at("base").at(k), & b = expected.at("base").at(k);
      position.see(std::hypot(a.at(0).get<double>() - b.at(0).get<double>(), a.at(1).get<double>() - b.at(1).get<double>()), at);
      yaw.see(std::abs(std::remainder(a.at(2).get<double>() - b.at(2).get<double>(), 2.0 * M_PI)), at);
      for (int j = 0; j < 6; ++j) {
        joints.see(std::abs(out.at("q").at(k).at(j).get<double>() - expected.at("q").at(k).at(j).get<double>()), at);
        rates.see(std::abs(out.at("qd").at(k).at(j).get<double>() - expected.at("qd").at(k).at(j).get<double>()), at);
      }
      for (int i = 0; i < 2; ++i)
        rates.see(std::abs(out.at("twist").at(k).at(i).get<double>() - expected.at("twist").at(k).at(i).get<double>()), at);
    }
    std::cout << name << ": base " << position << ", yaw " << yaw << ", joints " << joints << ", rates " << rates << "\n";
    EXPECT_LE(position.value, kPositionGuard) << name << ": base position " << position;
    EXPECT_LE(yaw.value, kYawGuard) << name << ": yaw " << yaw;
    EXPECT_LE(joints.value, kJointGuard) << name << ": joints " << joints;
    EXPECT_LE(rates.value, kRateGuard) << name << ": twist or joint velocities " << rates;
    ++cases;
  }
  EXPECT_EQ(cases, 5);
}
