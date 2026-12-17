#include "site_testbed_ros/arm_description.hpp"

#include <tinyxml2.h>

#include <stdexcept>
#include <string>

namespace site_testbed_ros
{
namespace
{
tinyxml2::XMLElement * add(tinyxml2::XMLElement * parent, const char * tag, const char * name = nullptr)
{
  tinyxml2::XMLElement * e = parent->InsertNewChildElement(tag);
  if (name) e->SetAttribute("name", name);
  return e;
}
void param(tinyxml2::XMLElement * parent, const char * name, const std::string & value)
{
  add(parent, "param", name)->SetText(value.c_str());
}
}  // namespace

std::string arm_description(const std::string & urdf_xml, const std::array<std::string, 6> & joints)
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(urdf_xml.c_str()) != tinyxml2::XML_SUCCESS || !doc.RootElement())
    throw std::invalid_argument(std::string("arm_description: the URDF does not parse: ") + doc.ErrorStr());
  tinyxml2::XMLElement * robot = doc.RootElement();
  tinyxml2::XMLElement * system = add(robot, "ros2_control", "MujocoArm");
  system->SetAttribute("type", "system");
  add(add(system, "hardware"), "plugin")->SetText("site_testbed_ros/MujocoArmSystem");
  for (const std::string & name : joints) {
    const tinyxml2::XMLElement * limit = nullptr;
    for (auto * j = robot->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
      if (j->Attribute("name") && name == j->Attribute("name")) limit = j->FirstChildElement("limit");
    if (!limit || !limit->Attribute("lower") || !limit->Attribute("upper") || !limit->Attribute("velocity"))
      throw std::invalid_argument("arm_description: the URDF has no joint " + name + " with lower, upper and velocity limits");
    const std::string lower = limit->Attribute("lower"), upper = limit->Attribute("upper"),
                      velocity = limit->Attribute("velocity");
    tinyxml2::XMLElement * joint = add(system, "joint", name.c_str());
    param(joint, "lower", lower);
    param(joint, "upper", upper);
    param(joint, "velocity", velocity);
    tinyxml2::XMLElement * position = add(joint, "command_interface", "position");
    param(position, "min", lower);
    param(position, "max", upper);
    tinyxml2::XMLElement * speed = add(joint, "command_interface", "velocity");
    param(speed, "min", "-" + velocity);
    param(speed, "max", velocity);
    add(joint, "command_interface", "acceleration");  // the controller's acceleration feeds the servo's feedforward
    add(joint, "state_interface", "position");
    add(joint, "state_interface", "velocity");
  }
  tinyxml2::XMLPrinter printer;
  doc.Print(&printer);
  return printer.CStr();
}
}  // namespace site_testbed_ros
