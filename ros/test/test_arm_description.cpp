// The arm's description for its ros2_control hardware: the robot's URDF plus a ros2_control block for the six arm
// joints on the MuJoCo arm system, their limits from the URDF.
#include <gtest/gtest.h>
#include <tinyxml2.h>

#include <array>
#include <fstream>
#include <iterator>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "site_testbed_ros/arm_description.hpp"

namespace str = site_testbed_ros;

namespace
{
const std::array<std::string, 6> kJoints{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                         "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

std::string urdf()
{
  std::ifstream f(URDF_PATH);
  return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

std::vector<std::string> names(const tinyxml2::XMLElement * parent, const char * tag)
{
  std::vector<std::string> out;
  for (auto * e = parent->FirstChildElement(tag); e; e = e->NextSiblingElement(tag)) out.push_back(e->Attribute("name"));
  return out;
}
}  // namespace

TEST(ArmDescription, AddsTheRos2ControlBlock)
{
  const std::string text = urdf();
  tinyxml2::XMLDocument in, out;
  ASSERT_EQ(in.Parse(text.c_str()), tinyxml2::XML_SUCCESS);
  ASSERT_EQ(out.Parse(str::arm_description(text, kJoints).c_str()), tinyxml2::XML_SUCCESS);
  // the robot itself unchanged
  EXPECT_EQ(names(out.RootElement(), "link"), names(in.RootElement(), "link"));
  EXPECT_EQ(names(out.RootElement(), "joint"), names(in.RootElement(), "joint"));
  const auto * system = out.RootElement()->FirstChildElement("ros2_control");
  ASSERT_NE(system, nullptr);
  EXPECT_STREQ(system->Attribute("type"), "system");
  EXPECT_STREQ(system->FirstChildElement("hardware")->FirstChildElement("plugin")->GetText(),
               "site_testbed_ros/MujocoArmSystem");
  const auto controlled = names(system, "joint");
  ASSERT_EQ(controlled, std::vector<std::string>(kJoints.begin(), kJoints.end()));
  for (const auto * joint = system->FirstChildElement("joint"); joint; joint = joint->NextSiblingElement("joint")) {
    EXPECT_EQ(names(joint, "command_interface"), (std::vector<std::string>{"position", "velocity", "acceleration"}));
    EXPECT_EQ(names(joint, "state_interface"), (std::vector<std::string>{"position", "velocity"}));
    // the joint's limits, as the URDF gives them
    const tinyxml2::XMLElement * limit = nullptr;
    for (auto * j = in.RootElement()->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
      if (std::string(j->Attribute("name")) == joint->Attribute("name")) limit = j->FirstChildElement("limit");
    ASSERT_NE(limit, nullptr);
    std::set<std::string> params;
    for (auto * p = joint->FirstChildElement("param"); p; p = p->NextSiblingElement("param")) {
      params.insert(p->Attribute("name"));
      EXPECT_DOUBLE_EQ(std::stod(p->GetText()), limit->DoubleAttribute(p->Attribute("name"))) << joint->Attribute("name");
    }
    EXPECT_EQ(params, (std::set<std::string>{"lower", "upper", "velocity"}));
  }
}

TEST(ArmDescription, RejectsAJointTheUrdfDoesNotHave)
{
  auto joints = kJoints;
  joints[3] = "wrist_9_joint";
  try {
    str::arm_description(urdf(), joints);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & e) {
    EXPECT_NE(std::string(e.what()).find("wrist_9_joint"), std::string::npos) << e.what();
  }
  EXPECT_THROW(str::arm_description("<robot", kJoints), std::invalid_argument);
}
