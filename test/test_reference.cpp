// Open-loop replays against a reference recorded with an earlier implementation of this plant on MuJoCo 3.17.0 (the
// same robot, site and profile): driving and turning on the ground, an arm motion, and driving on the site with and
// without the arm moving. On MuJoCo 4.2.0 the states agree to about 1e-10 (rounding); the guards below leave room for
// other compilers and CPUs, not for a change of behavior.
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
constexpr double kPositionGuardM = 1e-4, kYawGuardRad = 1e-4, kJointGuardRad = 1e-4;

json read(const fs::path & path)
{
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  return json::parse(in);
}
}  // namespace

TEST(Reference, ReplaysMatchTheMuJoCo3Plant)
{
  const fs::path dir(REFERENCE_DIR);
  const tb::RobotProfile profile = tb::load_profile(PROFILE_YAML);
  int cases = 0;
  for (const auto & entry : fs::directory_iterator(dir / "inputs")) {
    const std::string name = entry.path().filename().string();
    const json out = tb::replay(read(entry.path()), profile, SITE_MODEL);
    const json expected = read(dir / "expected" / name);
    ASSERT_EQ(out.at("t"), expected.at("t")) << name;
    double position = 0.0, yaw = 0.0, joints = 0.0;
    for (size_t k = 0; k < out.at("t").size(); ++k) {
      const json & a = out.at("base").at(k), & b = expected.at("base").at(k);
      position = std::max(position, std::hypot(a.at(0).get<double>() - b.at(0).get<double>(),
                                               a.at(1).get<double>() - b.at(1).get<double>()));
      yaw = std::max(yaw, std::abs(std::remainder(a.at(2).get<double>() - b.at(2).get<double>(), 2.0 * M_PI)));
      for (int j = 0; j < 6; ++j)
        joints = std::max(joints, std::abs(out.at("q").at(k).at(j).get<double>() - expected.at("q").at(k).at(j).get<double>()));
    }
    std::cout << name << ": base " << position << " m, yaw " << yaw << " rad, joints " << joints << " rad\n";
    EXPECT_LE(position, kPositionGuardM) << name;
    EXPECT_LE(yaw, kYawGuardRad) << name;
    EXPECT_LE(joints, kJointGuardRad) << name;
    ++cases;
  }
  EXPECT_EQ(cases, 4);
}
